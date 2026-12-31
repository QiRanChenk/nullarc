// PhxFB: the 780M's display as an IOFramebuffer that PhxAccel (NMXAccel) composites for WindowServer.
// Like NullMoth's NMIntelFB (phase 1), it takes over the mode the firmware (GOP) already lit, at boot in place of the
// firmware framebuffer (IONDRV), with the existing scaler and optional WJ test path: the scan-out surface is the boot console's
// (IOPlatformExpert::getConsoleInfo), the accelerator's display pipe copies each finished frame into a write-combined CPU
// mapping of it, and a timer at the panel's refresh (measured on the display engine, measureRefresh) stands in for the VBL
// interrupt WindowServer paces an accelerated display on.
#include <IOKit/IOLib.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/graphics/IOFramebuffer.h>
#include <IOKit/graphics/IODisplay.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <pexpert/pexpert.h>
#include <kern/thread_call.h>
#include "phxscale_tables.h"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IORangeAllocator.h>
#include <IOKit/IOSubMemoryDescriptor.h>
#include <libkern/OSAtomic.h>
#include <sys/sysctl.h>
#include "nvrm_vram_abi.h"
#include "nvrm_gpuva_abi.h"
#include "wj_panel.h"
#if defined(WJ_RATES)
#include "wj_rate.h"
#endif
#include "wj_scan.h"
#include "wj_layout.h"
#include "wj_cadence.h"
#include "wj_boot.h"
extern SInt64 wjSubmitted();     // nvrm-accel.cpp: frames of head 0 handed over so far
bool gWJBurst=false, gWJPace=false;
static SInt64 gWJMissed=0;
SInt64 gWJBatch=0;
extern SInt64 gWJEarly;     // nvrm-accel.cpp
SYSCTL_QUAD(_debug, OID_AUTO, phx_lab_batch, CTLFLAG_RD | CTLFLAG_LOCKED, &gWJBatch, "SSE copies in one span");
SInt64 gWJChanged=0;
SYSCTL_QUAD(_debug, OID_AUTO, phx_lab_changed, CTLFLAG_RD | CTLFLAG_LOCKED, &gWJChanged, "successive source sample differences, not visible frames");
SInt64 gWJSamples=0;
SYSCTL_QUAD(_debug, OID_AUTO, phx_lab_samples, CTLFLAG_RD | CTLFLAG_LOCKED, &gWJSamples, "actual panel copy passes sampled");
SInt64 gWJTimeout=0;
SYSCTL_QUAD(_debug, OID_AUTO, phx_lab_timeout, CTLFLAG_RD | CTLFLAG_LOCKED, &gWJTimeout, "incomplete surfaces kept off the panel");
SInt64 gWJOver=0;
SYSCTL_QUAD(_debug, OID_AUTO, phx_lab_over, CTLFLAG_RD | CTLFLAG_LOCKED, &gWJOver, "panel copies exceeding the VBL budget");
SInt64 gWJCopyUs=0;
SYSCTL_QUAD(_debug, OID_AUTO, phx_lab_copy_us, CTLFLAG_RD | CTLFLAG_LOCKED, &gWJCopyUs, "time spent copying the panel, us");

SYSCTL_QUAD(_debug, OID_AUTO, phx_lab_missed, CTLFLAG_RD | CTLFLAG_LOCKED, &gWJMissed, "elapsed VBL deadlines skipped by full-rate timer");
static int sysctl_phx_flip SYSCTL_HANDLER_ARGS;
static int sysctl_phx_scan SYSCTL_HANDLER_ARGS;
static int sysctl_phx_cadence SYSCTL_HANDLER_ARGS;
SYSCTL_PROC(_debug, OID_AUTO, phx_cadence, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0, sysctl_phx_cadence, "I",
            "desktop frame ticks per second, the panel keeps scanning at 120: write 120, 60 or 0 (automatic)");
SYSCTL_PROC(_debug, OID_AUTO, phx_flip, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0, sysctl_phx_flip, "I",
            "when armed: 1 = frames go to a surface that is not scanned and are flipped to, for 120 s unless repeated; 0 = the stock single surface; 2 = flip test without WindowServer");
SYSCTL_PROC(_debug, OID_AUTO, phx_scan, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0, sysctl_phx_scan, "I",
            "N = record the output checksum of every scanned frame for N seconds (at most 20), 0 = stop");
SYSCTL_PROC(_debug, OID_AUTO, phx_scan_data, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 1, sysctl_phx_scan, "S,wj_scan", "the last recording");
SYSCTL_PROC(_debug, OID_AUTO, phx_present, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 2, sysctl_phx_scan, "S,wj_stats", "scan, tick, submission and latch counters in one read");
#if defined(WJ_RATES)
static int sysctl_phx_rates SYSCTL_HANDLER_ARGS;
SYSCTL_PROC(_debug, OID_AUTO, phx_rates, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_ANYBODY, 0, 0, sysctl_phx_rates, "I",
            "60 Hz on the panel: 11 = the session has begun, 120 = the panel back to 120 now, 4 = do not offer it any more, 5 = offer it again from the next boot");
#endif

void phxAgdcInstall();   // phxagdc.cpp: the AppleGraphicsDeviceControl that reports this panel (debug.phxagdc)
void phxAgdcRemove();
void phxHoldInit(IOService *fb, unsigned bootHoldSec);   // phxagdc.cpp: debug.phxfb_hold keeps this framebuffer (and so the GPU) busy

#define PFBLOG(fmt, ...) IOLog("PhxFB: " fmt "\n", ##__VA_ARGS__)

static int gAlias = 1;
static bool gAliasSysctl;
SYSCTL_INT(_debug, OID_AUTO, phxfb_alias, CTLFLAG_RW | CTLFLAG_LOCKED, &gAlias, 0,
           "1 = frames are copied into the scan-out through its system-RAM address (the carve-out), 0 = through the GPU's BAR");

// The VBL tick. XNU's timer coalescing moves a kernel deadline by up to an eighth of its delay, at most 1 ms, so a
// 120 Hz tick could land anywhere in the first millisecond after the vblank it stands for. The system-critical urgency
// that is never moved is not exported to kexts (thread_call_enter_delayed_with_leeway), so the tick is armed 1.5 ms
// early and re-armed for its deadline from there, each stage with an eighth of the previous slop, until less than
// 50 us remain (debug.phxfb_vbl_staged, 0 = one plain deadline). The lateness of each tick is summed for the
// measurements, and nvrm-accel.cpp times its presents against the last tick (gPhxVblLastAbs, gPhxFrameAbs).
static int gVblStaged = 1;
static SInt64 gVblN, gVblLateUsSum, gVblLateUsMax;
// Per head (IOFBDependentIndex; the accelerator has room for five): the panel is head 0, the HDMI port head 1, the
// USB-C port (DisplayPort) head 2 when phxfb3=1 asks for it.
enum { kPhxHeads = 5 };
uint64_t gPhxVblLastAbs[kPhxHeads], gPhxFrameAbs[kPhxHeads];
volatile uint64_t gPhxVblSeq[kPhxHeads];   // ticks so far, counted before the handlers run: the display pipe completes on the next one
SYSCTL_INT(_debug, OID_AUTO, phxfb_vbl_staged, CTLFLAG_RW | CTLFLAG_LOCKED, &gVblStaged, 0,
           "1 = the VBL tick is armed early and re-armed until its deadline (little coalescing slop), 0 = one plain deadline");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_vbl_n, CTLFLAG_RD | CTLFLAG_LOCKED, &gVblN, "VBL ticks fired");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_vbl_late_us_sum, CTLFLAG_RW | CTLFLAG_LOCKED, &gVblLateUsSum, "microseconds the VBL ticks fired past their deadlines, summed");
SYSCTL_QUAD(_debug, OID_AUTO, phxfb_vbl_late_us_max, CTLFLAG_RW | CTLFLAG_LOCKED, &gVblLateUsMax, "the latest VBL tick, microseconds past its deadline (writable: 0 restarts it)");
static struct sysctl_oid *const kFbOids[] = {
    &sysctl__debug_phx_cadence, &sysctl__debug_phx_flip, &sysctl__debug_phx_scan, &sysctl__debug_phx_scan_data, &sysctl__debug_phx_present,
    &sysctl__debug_phx_lab_batch, &sysctl__debug_phx_lab_changed, &sysctl__debug_phx_lab_samples, &sysctl__debug_phx_lab_timeout, &sysctl__debug_phx_lab_over, &sysctl__debug_phx_lab_copy_us,
#if defined(WJ_RATES)
                                              &sysctl__debug_phx_rates,
#endif
                                              &sysctl__debug_phx_lab_missed, &sysctl__debug_phxfb_alias, &sysctl__debug_phxfb_vbl_staged, &sysctl__debug_phxfb_vbl_n,
                                              &sysctl__debug_phxfb_vbl_late_us_sum, &sysctl__debug_phxfb_vbl_late_us_max };

// The panel's backlight is the display block's PWM (DCN 3.1.4 PWRSEQ0, segment 2 base 0x34c0): ACPI's _BCM only asks the
// GPU driver through ATIF (AFN7), and the firmware leaves the PWM on at full duty (period 4000, 12 bits). It is set as
// Linux's panel_cntl does without DMUB: lock the group, write the active count, unlock, wait for the pending update.
// tools/phxctl/phxbl does the same from user space. -phxbloff leaves the panel without a brightness control.
enum : uint32_t { kBlCntl = 0x34c0 + 0x2f19, kBlPeriod = 0x34c0 + 0x2f1b, kBlLock = 0x34c0 + 0x2f1c };
// The firmware runs both PWM generators, PWRSEQ0 and PWRSEQ1 (+0x6c), at full duty, and PWRSEQ0 alone left the panel's
// brightness as it was (2026-10-25: eDP DPCD 0x721 says the panel follows its PWM pin): both get the level.
static constexpr uint32_t kBlSeqs[] = { 0, 0x2f85 - 0x2f19 };
static constexpr uint32_t kBlMax = 1024;   // the brightness parameter's range
class PhxAMDFB;
static int takeLabArming();
static int ratesRead(char *out, unsigned size);
static bool ratesWrite(const char *word);
static bool gFbSelfHead2();
static IOService *phxBacklightCreate(PhxAMDFB *fb);
static PhxAMDFB *gPhxPanel;   // head 0
static volatile bool gWsAsleep;      // WindowServer has the displays asleep (kIOWindowServerActiveAttribute 4)
static thread_call_t gPanelCall;     // the panel's return to the desktop, put off until the displays are awake

// The second head (boot-arg phxfb2=1): the HDMI port, display pipe 1 of the DCN. The kext writes no display register
// for it either: a user-space tool lights the port (DMUB firmware, pixel clock, OTG1, DIG1, HUBP1 scanning this head's
// buffer) and then tells the framebuffer the mode and the monitor's EDID through debug.phxfb1_config; the framebuffer
// reports the connection to IOGraphics (connect interrupt), and WindowServer's frames are copied into the buffer as on
// the panel. Its scan-out is a fixed part of the GPU's VRAM that nothing else uses on this machine (the panel's frame
// sits at 0, the firmware and bring-up areas end below 0x5000000).
// A third head (boot-arg phxfb3=1 beside phxfb2): the same for display pipe 2, so that the HDMI port and the USB-C port
// can each hold a monitor; its buffer follows head 1's, and it is told through debug.phxfb2_config. Without it the
// two ports share head 1 (one monitor at a time).
static constexpr uint64_t kHead1VramOff = 0x6000000, kHead1VramBytes = 64ull << 20;
enum { kPhxExtHeads = 2 };          // heads 1 and 2
static constexpr uint64_t headVramOff(unsigned head) { return kHead1VramOff + (head - 1) * kHead1VramBytes; }
struct PhxFB1Config {
    uint32_t version;          // 1
    uint32_t online;           // 1 = a monitor is lit with the mode below, 0 = nothing connected
    uint32_t width, height, pitchPixels, refreshMilliHz;
    uint32_t pixelClockKHz, hTotal, hSyncStart, hSyncEnd, vTotal, vSyncStart, vSyncEnd;
    uint32_t syncFlags;        // bit 0 = positive hsync, bit 1 = positive vsync
    uint32_t edidLen;          // 0, or a multiple of 128
    uint8_t  edid[1024];
};

// The class name carries "AMD": CoreDisplay tells the GPU vendor from the framebuffer's class name (Intel, AMD, NVDA,
// AppleParavirt), and for any other name it turns IOPresentment off, which left the panel on the software compositor
// with the Metal compositor up for the accelerator (GetGPUVendorForFramebufferService -> 1, 2026-10-20).
class PhxAMDFB : public IOFramebuffer {
    OSDeclareDefaultStructors(PhxAMDFB)
    IOPCIDevice *fPCI = nullptr;
    IOMemoryMap *fSurfMap = nullptr;   // write-combined CPU view of the scan-out surface through the BAR
    // The same surface through its system-RAM address: the 780M's VRAM is a carve-out of system memory, and amdgpu maps
    // it there on APUs rather than through the BAR. Through the BAR a 2560x1600 frame took ~110 ms to copy (~7 fps, the
    // whole desktop lagged, 2026-10-20). This view comes out write-back although it asks for write-combined (frames
    // copied with plain stores stayed in the CPU cache: stripes), so the display pipe writes it with non-temporal stores.
    IOMemoryMap *fAliasMap = nullptr;
    IOMemoryMap *fMmio = nullptr;      // BAR5, for the backlight PWM
    IOService *fBacklight = nullptr;   // the brightness parameter handler, named "backlight"
    unsigned fAliasTries = 0;
    volatile UInt32 fAliasBusy = 0;
    struct Irq { IOFBInterruptProc proc = nullptr; OSObject *target = nullptr; void *ref = nullptr; };
    Irq fVbl[4], fConnect;   // IOFramebuffer itself and, when it asks, IOAccelDisplayPipe each register a VBL handler
    bool fHiRes = false;               // advertise kDisplayModeValidForHiResFlag (panel, unless -phxhidpioff)
    unsigned fHead = 0;                // 0 = the panel, 1 = the HDMI port, 2 = the USB-C port (phxfb3)
    PhxAMDFB *fExt[kPhxExtHeads] = {}; // head 0 keeps the heads it created
    bool extOnline() const { for (PhxAMDFB *e : fExt) if (e && e->fOnline) return true; return false; }
    volatile bool fOnline = true, fVblRun = false;
    IODisplayModeID fModeID = 1;       // a new one for every mode head 1 is given
    PhxFB1Config fCfg = {};
    uint32_t fConnPower = 1;
    thread_call_t fVblTimer = nullptr;
    uint64_t fVblNext = 0;
    volatile bool fStopping = false;
    bool fBeside = false;   // another framebuffer (the firmware's IONDRV one) already drives this GPU: not the console
    IOPhysicalAddress fBase = 0;
    uint32_t fWidth = 0, fHeight = 0, fRowBytes = 0;
    static constexpr uint64_t kFrameNs = 16666667ull;   // 60 Hz, when the refresh cannot be measured
    uint64_t fFrameNs = kFrameNs;
    uint32_t fRefreshMilliHz = 60000, fHTotal = 0, fVTotal = 0;
    static constexpr unsigned kBootHoldSec = 120;   // the boot daemon releases it sooner (debug.phxfb_hold=0)
    // The accelerator is NullMoth's, written against an NVIDIA RM: it backs each IOAccel surface with "VRAM" from the
    // framebuffer (nvAllocVram) and a GPU address from the RM (nvGpuVaAlloc/Map). On the 780M nothing on the GPU reads
    // those surfaces -- the display pipe copies finished frames by CPU, and RADV keeps its own GPU addresses in
    // PhxBringup -- so VRAM here is physically contiguous system memory (the 780M has no other kind) and a GPU address
    // is a number from a private range that never enters a page table. Without them every surface_flush WindowServer
    // makes failed ("failed to alloc GART space"), 30 times a second, and no frame reached the panel (2026-10-20).
    static constexpr uint64_t kVaBase = 0x100000000000ull, kVaSize = 1ull << 40, kVramCap = 1024ull << 20;
    IORangeAllocator *fVa = nullptr;
    volatile SInt64 fVramBytes = 0;
    volatile SInt32 fHandles = 0;
    unsigned fRmLogged = 0;
    // VRAM comes from one physically contiguous pool taken at start, while memory is still unfragmented: allocated one
    // by one, a 16 MB surface found no contiguous run hours into a session, and when WindowServer re-allocated its frame
    // on display wake the panel kept the frame from before the display slept (2026-10-21). An allocation is a
    // sub-descriptor of the pool (its handle); past the pool each one is contiguous memory of its own, as before.
    static constexpr uint64_t kPoolTry[3] = { 512ull << 20, 256ull << 20, 128ull << 20 };
    IOBufferMemoryDescriptor *fPool = nullptr;
    IORangeAllocator *fPoolRange = nullptr;
    uint8_t *fPoolKva = nullptr;
    uint64_t fPoolPhys = 0, fPoolBytes = 0;

    void poolInit() {
        for (uint64_t bytes : kPoolTry) {
            IOBufferMemoryDescriptor *b = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
                kIODirectionInOut | kIOMemoryPhysicallyContiguous, bytes, 0x0000FFFFFFFFF000ull);
            if (b && b->prepare() != kIOReturnSuccess) OSSafeReleaseNULL(b);
            if (!b) continue;
            fPoolRange = IORangeAllocator::withRange(bytes, PAGE_SIZE, 0, IORangeAllocator::kLocking);
            if (!fPoolRange) { b->complete(); b->release(); return; }
            fPool = b; fPoolKva = (uint8_t *)b->getBytesNoCopy(); fPoolBytes = bytes;
            fPoolPhys = b->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
            PFBLOG("VRAM pool: %llu MB at phys 0x%llx", bytes >> 20, fPoolPhys);
            return;
        }
        PFBLOG("VRAM pool: no contiguous run of %llu MB or less, every allocation on its own", kPoolTry[2] >> 20);
    }
    void poolFree() {
        OSSafeReleaseNULL(fPoolRange);
        if (fPool) { fPool->complete(); OSSafeReleaseNULL(fPool); }
        fPoolKva = nullptr; fPoolPhys = fPoolBytes = 0;
    }
    bool poolAlloc(NVRMVramRequest *r, uint64_t bytes) {
        IORangeScalar off = 0;
        if (!fPoolRange || !fPoolRange->allocate(bytes, &off, PAGE_SIZE)) return false;
        IOSubMemoryDescriptor *s = IOSubMemoryDescriptor::withSubRange(fPool, off, bytes, kIODirectionInOut);
        if (!s) { fPoolRange->deallocate(off, bytes); return false; }
        bzero(fPoolKva + off, bytes);
        r->handle = s; r->kva = fPoolKva + off; r->actualSize = bytes; r->allocationCookie = 0;
        r->phys = fPoolPhys + off;
        return true;
    }

    IOReturn vramAlloc(NVRMVramRequest *r) {
        if (!r || r->version != NVRM_VRAM_ABI_VERSION || !r->size) return kIOReturnBadArgument;
        const uint64_t bytes = round_page_64(r->size);
        if ((uint64_t)OSAddAtomic64((SInt64)bytes, &fVramBytes) + bytes > kVramCap) {
            OSAddAtomic64(-(SInt64)bytes, &fVramBytes);
            if (fRmLogged++ < 16) PFBLOG("VRAM: %llu bytes refused, %lld already out (cap %llu)", bytes, fVramBytes, kVramCap);
            return kIOReturnNoMemory;
        }
        if (poolAlloc(r, bytes)) {
            r->mappedTotal = (uint64_t)fVramBytes;
            if (fRmLogged++ < 16) PFBLOG("VRAM: %llu bytes at phys 0x%llx from the pool (%lld out)", bytes, r->phys, fVramBytes);
            return kIOReturnSuccess;
        }
        IOBufferMemoryDescriptor *b = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
            kIODirectionInOut | kIOMemoryPhysicallyContiguous, bytes, 0x0000FFFFFFFFF000ull);
        if (b && b->prepare() != kIOReturnSuccess) OSSafeReleaseNULL(b);
        if (!b) {
            OSAddAtomic64(-(SInt64)bytes, &fVramBytes);
            if (fRmLogged++ < 16) PFBLOG("VRAM: no contiguous %llu bytes", bytes);
            return kIOReturnNoMemory;
        }
        bzero(b->getBytesNoCopy(), bytes);
        r->handle = b; r->kva = b->getBytesNoCopy(); r->actualSize = bytes; r->allocationCookie = 0;
        r->phys = b->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
        r->mappedTotal = (uint64_t)fVramBytes;
        if (fRmLogged++ < 16) PFBLOG("VRAM: %llu bytes at phys 0x%llx (%lld out)", bytes, r->phys, fVramBytes);
        return kIOReturnSuccess;
    }
    IOReturn vramFree(NVRMVramRequest *r) {
        if (!r || r->version != NVRM_VRAM_ABI_VERSION) return kIOReturnBadArgument;
        if (IOSubMemoryDescriptor *s = OSDynamicCast(IOSubMemoryDescriptor, (OSObject *)r->handle)) {
            const uint64_t off = (uint64_t)((uint8_t *)r->kva - fPoolKva), len = s->getLength();
            if (!fPoolRange || (uint8_t *)r->kva < fPoolKva || off + len > fPoolBytes) return kIOReturnBadArgument;
            OSAddAtomic64(-(SInt64)len, &fVramBytes);
            fPoolRange->deallocate(off, len);
            s->release();
            return kIOReturnSuccess;
        }
        IOBufferMemoryDescriptor *b = OSDynamicCast(IOBufferMemoryDescriptor, (OSObject *)r->handle);
        if (!b) return kIOReturnBadArgument;
        OSAddAtomic64(-(SInt64)b->getLength(), &fVramBytes);
        b->complete(); b->release();
        return kIOReturnSuccess;
    }
    IOReturn rmCall(const OSSymbol *fn, void *p1) {
        if (fn->isEqualTo(NVRM_GPUVA_FN_HANDLES)) {
            NVRMRmHandles *h = (NVRMRmHandles *)p1;
            if (!h || h->version != NVRM_GPUVA_ABI_VERSION) return kIOReturnBadArgument;
            h->kapiDevice = this; h->hClient = 0x50480001; h->hDevice = 0x50480002; h->hSubDevice = 0x50480003;
            return kIOReturnSuccess;
        }
        NVRMGpuVaRequest *g = (NVRMGpuVaRequest *)p1;
        if (!g || g->version != NVRM_GPUVA_ABI_VERSION) return kIOReturnBadArgument;
        if (fn->isEqualTo(NVRM_GPUVA_FN_ALLOC)) {
            const uint64_t len = round_page_64(g->size);
            uint64_t align = g->align > PAGE_SIZE ? g->align : PAGE_SIZE;
            if (align & (align - 1)) align = PAGE_SIZE;
            IORangeScalar off = 0;
            if (!fVa || !len || !fVa->allocate(len, &off, align)) { g->status = 1; return kIOReturnNoSpace; }
            g->gpuva = kVaBase + off; g->hVirt = (unsigned)OSIncrementAtomic(&fHandles) + 1; g->status = 0;
            return kIOReturnSuccess;
        }
        if (fn->isEqualTo(NVRM_GPUVA_FN_MAP)) {   // nothing to map: no GPU work reaches these surfaces
            g->hMemory = (unsigned)OSIncrementAtomic(&fHandles) + 1; g->status = 0;
            return kIOReturnSuccess;
        }
        if (fn->isEqualTo(NVRM_GPUVA_FN_FREE)) {
            if (!(g->flags & NVRM_GPUVA_FLAG_UNMAP_ONLY) && fVa && g->gpuva >= kVaBase && g->gpuva - kVaBase < kVaSize)
                fVa->deallocate(g->gpuva - kVaBase, round_page_64(g->size));
            g->status = 0;
            return kIOReturnSuccess;
        }
        return kIOReturnUnsupported;
    }

    static void vblFire(thread_call_param_t p0, thread_call_param_t) {
        PhxAMDFB *me = (PhxAMDFB *)p0;
        if (me->fStopping || !me->fVblRun) return;
        const unsigned hd = me->fHead;
        const uint64_t at = mach_absolute_time(), due = me->fVblNext;
        uint64_t near; nanoseconds_to_absolutetime(50000, &near);
        if (gVblStaged && due > at + near) { thread_call_enter_delayed(me->fVblTimer, due); return; }   // an early stage
        if (!hd && due && at > due) {
            uint64_t ns; absolutetime_to_nanoseconds(at - due, &ns);
            const SInt64 us = (SInt64)(ns / 1000);
            OSAddAtomic64(us, &gVblLateUsSum);
            if (us > gVblLateUsMax) gVblLateUsMax = us;
        }
        if (!hd) OSAddAtomic64(1, &gVblN);
        if (!hd && me->fXCur >= 0 && (++me->fXTick & 15) == 0) me->scaleCheck();   // ~8 times a second at 120 Hz
        gPhxVblLastAbs[hd] = due ? due : at;   // the vblank this tick stands for
        __atomic_add_fetch(&gPhxVblSeq[hd], 1, __ATOMIC_RELEASE);
        for (const Irq &q : me->fVbl) {
            const IOFBInterruptProc proc = __atomic_load_n(&q.proc, __ATOMIC_ACQUIRE);
            if (proc) proc(q.target, q.ref);
        }
        uint64_t period; nanoseconds_to_absolutetime(__atomic_load_n(&me->fFrameNs,__ATOMIC_ACQUIRE), &period);
        const uint64_t now = mach_absolute_time();
        if(!hd && me->fPace) {
            uint64_t missed=0;
            const int want=__atomic_exchange_n(&me->fCadWant,-1,__ATOMIC_ACQ_REL);
            if(want>=0){ if(want) me->fCad.manual(120u/uint32_t(want)); else me->fCad.start(); me->cadenceApply(); }
            uint64_t nowNs; absolutetime_to_nanoseconds(at,&nowNs);
            me->cadenceTick(nowNs,wjSubmitted());
            nanoseconds_to_absolutetime(__atomic_load_n(&me->fFrameNs,__ATOMIC_ACQUIRE),&period);
            const uint64_t lockNs=me->tickFromScan(missed);
            if(lockNs){ uint64_t d; nanoseconds_to_absolutetime(lockNs,&d); me->fVblNext=now+d; }
            else me->fVblNext=wj::nextTick(due,now,period,missed);
            if(!me->fVblNext) me->fVblNext=now+period;
            if(missed) OSAddAtomic64((SInt64)missed,&gWJMissed);
        }else me->fVblNext = (me->fVblNext && me->fVblNext + period > now) ? me->fVblNext + period : now + period;
        uint64_t lead; nanoseconds_to_absolutetime(1500000, &lead);
        thread_call_enter_delayed(me->fVblTimer, gVblStaged ? me->fVblNext - lead : me->fVblNext);
    }

    void vblStart() {
        if (!fVblTimer) return;
        nanoseconds_to_absolutetime(fFrameNs, &gPhxFrameAbs[fHead]);
        uint64_t d; clock_interval_to_deadline((uint32_t)(fFrameNs / 1000), kMicrosecondScale, &d);
        fVblNext = d; fVblRun = true;
        thread_call_enter_delayed(fVblTimer, d);
    }
    void vblStop() {
        fVblRun = false;
        if (fVblTimer) thread_call_cancel(fVblTimer);
        gPhxFrameAbs[fHead] = 0;   // the display pipe then completes its transactions at once
    }
    void publishMode() {
        setProperty("PhxFBWidth", fWidth, 32); setProperty("PhxFBHeight", fHeight, 32);   // the AGDC's timing reads these
        setProperty("PhxFBRefreshMilliHz", fRefreshMilliHz, 32);
        if (fHTotal) { setProperty("PhxFBHTotal", fHTotal, 32); setProperty("PhxFBVTotal", fVTotal, 32); }
        if (fHead) {
            setProperty("PhxFBVramOffset", headVramOff(fHead), 64); setProperty("PhxFBPitchPixels", fRowBytes / 4, 32);
            setProperty("PhxFBOnline", fOnline ? kOSBooleanTrue : kOSBooleanFalse);
        }
    }
    bool startSecond(IOService *provider);

    // The firmware lit the panel at its native refresh, which the VBL timer and the mode must report: they said 60 Hz while
    // the panel scanned at 120 (OTG frame counter: 392 frames in 3.28 s), and WindowServer composited at 60 fps (2026-10-20).
    // Read-only: OTG0's H/V totals (DCN 3.1.4: segment 2 base 0x34c0 + 0x1b2a / 0x1b2f) and its frame counter (+0x1b4c)
    // between two of its changes ~200 ms apart (wj::rateByEdges says why), snapped to a standard rate when within 2 %.
    void measureRefresh() {
        IOMemoryMap *mm = fPCI ? fPCI->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress5) : nullptr;
        if (!mm || mm->getLength() < 0x5100u * 4) { OSSafeReleaseNULL(mm); PFBLOG("refresh: no MMIO view, 60 Hz assumed"); return; }
        volatile uint32_t *r = (volatile uint32_t *)mm->getVirtualAddress();
        const uint32_t ctl = r[0x34c0 + 0x1b41], ht = r[0x34c0 + 0x1b2a] + 1, vt = r[0x34c0 + 0x1b2f] + 1;
        uint32_t frames = 0; WJBus io{r};
        uint32_t mhz = (ctl & 1) ? wj::rateByEdges(io, frames) : 0;
        mm->release();
        if (!mhz || frames < 4 || ht < 100 || vt < 100) { PFBLOG("refresh: OTG0 not running (ctl 0x%x, %u frames), 60 Hz assumed", ctl, frames); return; }
        static const uint32_t kStd[] = { 48000, 50000, 60000, 75000, 90000, 100000, 120000, 144000, 165000, 240000 };
        for (uint32_t k : kStd) if (mhz > k * 49 / 50 && mhz < k * 51 / 50) { mhz = k; break; }
        if (mhz < 24000 || mhz > 360000) { PFBLOG("refresh: %u mHz measured, out of range - 60 Hz assumed", mhz); return; }
        fRefreshMilliHz = mhz; fHTotal = ht; fVTotal = vt;
        fFrameNs = 1000000000000ull / mhz;
        PFBLOG("refresh: OTG0 %ux%u totals, %u frames, edge to edge -> %u.%03u Hz", ht, vt, frames, mhz / 1000, mhz % 1000);
        // boot-arg phxvbldiv=N (2..4): the panel keeps scanning at its rate, but the VBL timer ticks every Nth refresh
        // and the mode reports rate / N, so WindowServer and the apps render 1/N as many frames (every frame is a
        // full-screen CPU copy here: 120 of them a second at 3840x2400 while a video plays cost a quarter of a core
        // in the display pipe alone, 2026-11-25).
        uint32_t div = 1;
        if (PE_parse_boot_argn("phxvbldiv", &div, sizeof div) && div >= 2 && div <= 4 && mhz / div >= 24000) {
            fRefreshMilliHz = mhz / div;
            fFrameNs = 1000000000000ull / fRefreshMilliHz;
            PFBLOG("refresh: phxvbldiv=%u -> reporting %u.%03u Hz", div, fRefreshMilliHz / 1000, fRefreshMilliHz % 1000);
        }
    }

public:
    void setHead(unsigned h, IOPhysicalAddress base) { fHead = h; fBase = base; }
    unsigned head() const { return fHead; }
    const PhxFB1Config &config() const { return fCfg; }
    uint32_t connPower() const { return fConnPower; }
    // What the external ports' hardware says, read straight from the display block (no GPU wake):
    //   bit 0  a monitor holds the HDMI port's hot-plug line (HPD at 0x53dc)     bit 1  the HDMI encoder back end is on (DIG1)
    //   bit 2  the DAL build of the DMUB firmware runs (the firmware's own, GOP, build lights neither port)
    //   bit 3  OTG1 runs
    //   bit 4  a DisplayPort sink on the USB-C port (DP alt mode; HPD at 0x53e4)  bit 5  its encoder back end is on (DIG2)
    //   bit 6  OTG2 runs       bit 7  there is a head 2 (phxfb3=1): each port has a head of its own
    int hwState() const {
        if (!fMmio) return -1;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        return (int)(((r[0x53dc] >> 4) & 1) | (r[0x5672] & 1) << 1 | (r[0x36a3] == 3 ? 4u : 0u) | (r[0x5081] & 1) << 3 |
                     ((r[0x53e4] >> 4) & 1) << 4 | (r[0x5772] & 1) << 5 | (r[0x5101] & 1) << 6 | (gFbSelfHead2() ? 0x80u : 0u));
    }
    // debug.phxfb1_config: the mode and EDID of the monitor the tool has lit on the HDMI port, or "nothing connected"
    IOReturn applyConfig(const PhxFB1Config &c) {
        if (!fHead || !fSurfMap) return kIOReturnNotReady;
        if (c.version != 1 || c.edidLen > sizeof c.edid || (c.edidLen & 127)) return kIOReturnBadArgument;
        const uint32_t pitch = c.pitchPixels ? c.pitchPixels : c.width;
        if (c.online && (c.width < 640 || c.height < 400 || c.width > 8192 || c.height > 8192 || pitch < c.width ||
                         (uint64_t)pitch * 4 * c.height > kHead1VramBytes || c.refreshMilliHz < 20000 || c.refreshMilliHz > 360000 ||
                         c.hTotal <= c.width || c.vTotal <= c.height || !c.pixelClockKHz))
            return kIOReturnBadArgument;
        if (fOnline) { fOnline = false; vblStop(); }
        if (c.online) {
            fCfg = c; fCfg.pitchPixels = pitch;
            fWidth = c.width; fHeight = c.height; fRowBytes = pitch * 4;
            fRefreshMilliHz = c.refreshMilliHz; fHTotal = c.hTotal; fVTotal = c.vTotal;
            fFrameNs = 1000000000000ull / c.refreshMilliHz;
            fModeID++;
            // black until WindowServer's first frame (and not all zero: aliasMap wants to see pixels)
            volatile uint32_t *px = (volatile uint32_t *)fSurfMap->getVirtualAddress();
            for (uint64_t i = 0, n = (uint64_t)pitch * c.height; i < n; i++) px[i] = 0xff000000u;
            fOnline = true;
            vblStart();
        } else fCfg.online = 0;
        publishMode();
        PFBLOG("head 1: %s (%ux%u pitch %u, %u mHz, mode id %d, EDID %u bytes)", fOnline ? "online" : "offline", fWidth, fHeight,
               fRowBytes / 4, fRefreshMilliHz, (int)fModeID, fCfg.edidLen);
        if (fConnect.proc) fConnect.proc(fConnect.target, fConnect.ref);
        if (gPhxPanel) gPhxPanel->panelOnline();   // a closed lid: the panel follows the monitor
        return kIOReturnSuccess;
    }
    bool hasDDCConnect(IOIndex) override { return fHead && fOnline && fCfg.edidLen >= 128; }
    IOReturn getDDCBlock(IOIndex, UInt32 blockNumber, IOSelect blockType, IOOptionBits, UInt8 *data, IOByteCount *length) override {
        if (!fHead || !fOnline || blockType != kIODDCBlockTypeEDID || !data || !length || blockNumber < 1 ||
            blockNumber * 128u > fCfg.edidLen) return kIOReturnUnsupported;
        const IOByteCount n = *length < 128 ? *length : 128;
        memcpy(data, fCfg.edid + (blockNumber - 1) * 128u, n); *length = n;
        return kIOReturnSuccess;
    }
    // the backlight as 0..kBlMax of full duty; false without a running PWM
    bool backlightRead(uint32_t *level) {
        if (!fMmio || !level) return false;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        const uint32_t pc = r[kBlPeriod], period = pc & 0xffff, bits = (pc >> 16) & 0xf, cntl = r[kBlCntl];
        const uint64_t full = bits ? ((uint64_t)0x10000 * period) >> bits : 0;
        if (!full || !(cntl >> 31)) return false;
        const uint64_t l = (uint64_t)(cntl & 0xffff) * kBlMax / full;
        *level = l > kBlMax ? kBlMax : (uint32_t)l;
        return true;
    }
    // level 0 is dark, as on a MacBook: AppleBacklightDisplay puts the panel to sleep with brightness 0
    bool backlightWrite(uint32_t level) {
        if (!fMmio) return false;
#if defined(WJ_RATES)
        if (fRateBusy) { fBlPend = (int)level; return true; }      // the panel is dark for a rate switch: afterwards
#endif
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        if (level > kBlMax) level = kBlMax;
        uint64_t frac = (uint64_t)level * 0x10000 / kBlMax;   // 16.16
        if (level && frac < 0x10000 / 100) frac = 0x10000 / 100;   // above dark, at least 1 % of full duty
        bool any = false;
        for (uint32_t q : kBlSeqs) {
            const uint32_t pc = r[kBlPeriod + q], period = pc & 0xffff, bits = (pc >> 16) & 0xf;
            if (!period || !bits || !(r[kBlCntl + q] >> 31)) continue;
            const uint64_t duty = frac * period;
            uint32_t cnt = (uint32_t)((duty >> bits) & 0xffff) + (uint32_t)((duty >> (bits - 1)) & 1);
            if (cnt > 0xffff) cnt = 0xffff;
            r[kBlLock + q] = r[kBlLock + q] | 0x80000000u | 1u;                 // IGNORE_MASTER_LOCK_EN, REG_LOCK
            r[kBlCntl + q] = (r[kBlCntl + q] & ~0xffffu) | cnt;                 // BL_ACTIVE_INT_FRAC_CNT
            r[kBlLock + q] = (r[kBlLock + q] | 0x80000000u) & ~1u;
            for (int i = 0; i < 100 && (r[kBlLock + q] & 0x100); i++) IODelay(100);   // REG_UPDATE_PENDING
            any = true;
        }
        return any;
    }
    // Display sleep left the backlight lit over a black or torn frame (2026-10-25). Besides brightness 0, a connection
    // powered down goes dark and gets its level back on power-up; a brightness set while dark waits.
    bool fBlDark = false;
    uint32_t fBlSaved = kBlMax;
    // The lid beside an external monitor (clamshell, the Mac stays awake): CoreBrightness sets the panel's level to 0
    // when the lid closes and does not bring it back when it opens; the panel stayed dark until the brightness keys
    // were used (2026-11-15). The last level above 0 comes back when the lid opens, and a 0 that arrives in the
    // half minute after that is dropped.
    uint32_t fBlLastOn = 0, fLidEvents = 0;
    bool fLidClosed = false;
    uint64_t fLidGraceEnd = 0;
    // The level the user chose (the last one above 0 that macOS set), kept in NVRAM as phx-backlight. The firmware
    // starts the PWM at full duty at every boot and after a wake from hibernation, and the parameter published from
    // the hardware then told CoreBrightness "full" ("Linear brightness after wake: 1.000000"): the panel came back at
    // full brightness now and then (2026-11-15). The panel is set to this level when the framebuffer starts and after
    // a wake, and it is what the brightness parameter reports.
    uint32_t fBlUser = 0;
    thread_call_t fBlSaveCall = nullptr;
    static void blSave(thread_call_param_t me, thread_call_param_t) {
        PhxAMDFB *fb = static_cast<PhxAMDFB *>(me);
        IORegistryEntry *opts = IORegistryEntry::fromPath("/options", gIODTPlane);
        if (!opts) return;
        const uint32_t v = fb->fBlUser;
        if (v) if (OSData *d = OSData::withBytes(&v, sizeof v)) { opts->setProperty("phx-backlight", d); d->release(); }
        opts->release();
    }
    static uint32_t blLoad() {
        uint32_t v = 0;
        IORegistryEntry *opts = IORegistryEntry::fromPath("/options", gIODTPlane);
        if (!opts) return 0;
        OSObject *o = opts->copyProperty("phx-backlight");     // NVRAM: copyProperty, getProperty does not reach the variables
        if (OSData *d = OSDynamicCast(OSData, o)) if (d->getLength() == sizeof v) memcpy(&v, d->getBytesNoCopy(), sizeof v);
        OSSafeReleaseNULL(o);
        opts->release();
        return v >= kBlMax / 64 && v <= kBlMax ? v : 0;
    }
    void blRemember(uint32_t level) {
        if (!level || level == fBlUser) return;
        fBlUser = level > kBlMax ? kBlMax : level;
        if (!fBlSaveCall) fBlSaveCall = thread_call_allocate(blSave, this);
        uint64_t d; clock_interval_to_deadline(5, kSecondScale, &d);    // once the slider has settled
        if (fBlSaveCall) thread_call_enter_delayed(fBlSaveCall, d);
    }
    // after a wake: the firmware's full duty back to the user's level
    void blReapply() {
        uint32_t now = 0;
        if (fHead || !fBacklight || !fBlUser || fBlDark || !fOnline) return;
        if (backlightRead(&now) && now && (now > fBlUser + kBlMax / 100 || now + kBlMax / 100 < fBlUser)) {
            backlightWrite(fBlUser); PFBLOG("backlight: back to the user's level %u (was %u)", fBlUser, now);
        }
    }
    bool backlightSet(uint32_t level) {
        if (level) fBlLastOn = level > kBlMax ? kBlMax : level;
        blRemember(level);
        if (fBlDark) { if (level) fBlSaved = fBlLastOn; return true; }
        if (!level && !fLidClosed && mach_absolute_time() < fLidGraceEnd) return true;
        return backlightWrite(level);
    }
    void lidChanged(bool closed) {
        fLidClosed = closed;
#if defined(WJ_RATES)
        if(closed) labReturn(); else if(fMenu && fLabCall && !fStopping) labSchedule();
#endif
        setProperty("PhxLid", ++fLidEvents << 1 | (closed ? 1u : 0u), 32);
        trace("lid", 0x20202020, closed);
        panelOnline();
    }
    // As on a MacBook, the panel leaves the desktop while the lid is closed beside an external monitor and comes
    // back when the lid opens (or the monitor goes): reported to IOGraphics as a connection change. Left online and
    // only darkened, the panel kept windows nobody could see, and corebrightnessd lost track of its level over the
    // lid ("ClamshellUpdate ... result=0": the slider showed full brightness on a dimmer panel, 2026-11-15).
    void panelOnline() {
        if (fHead || !fBacklight) return;
        const bool want = !(fLidClosed && extOnline());
        if (want == fOnline) return;
        // Coming back while the displays sleep (lid closed after the screens went dark, then opened) left the panel
        // without its desktop picture (2026-11-15): it returns once WindowServer has woken the displays.
        if (want && gWsAsleep) { trace("panel", 0x77616974, 1); return; }
        fOnline = want;
        uint32_t now = 0;
        if (!want) backlightWrite(0);
        else {
            uint64_t grace; nanoseconds_to_absolutetime(30000000000ull, &grace);
            fLidGraceEnd = mach_absolute_time() + grace;
            if (fBlDark) { if (!fBlSaved) fBlSaved = fBlLastOn; }
            else if (backlightRead(&now) && !now && (fBlUser || fBlLastOn)) backlightWrite(fBlUser ? fBlUser : fBlLastOn);
            else blReapply();
        }
        trace("panel", 0x20202020, want);
        PFBLOG("panel %s (lid %s)", want ? "online" : "offline", fLidClosed ? "closed" : "open");
        if (fConnect.proc) fConnect.proc(fConnect.target, fConnect.ref);
    }
    static IOReturn fbEvent(OSObject *self, void *, IOFramebuffer *, IOIndex event, void *info) {
        if (event == kIOFBNotifyClamshellChange) static_cast<PhxAMDFB *>(self)->lidChanged(info == kOSBooleanTrue);
        return kIOReturnSuccess;
    }
    void displayPower(bool on) {
        if (!fBacklight || on != fBlDark) return;
#if defined(WJ_RATES)
        if(!on) labReturn();
#endif
        if(!on) flipHome(wj::PAsked);
        if (!on && !(backlightRead(&fBlSaved) && backlightWrite(0))) return;
        if (!fBlSaved) fBlSaved = fBlUser ? fBlUser : fBlLastOn;   // already dark (the lid): the level to come back to is the last one above 0
        if (on && fBlUser) fBlSaved = fBlUser;   // not what the firmware left in the PWM over a hibernation
        fBlDark = !on;
        if (on) { scaleCheck(); backlightWrite(fBlSaved); }
#if defined(WJ_RATES)
        if(on && fMenu && fLabCall && !fStopping) labSchedule();
#endif
        fBacklight->setProperty("PhxDark", fBlDark);
        PFBLOG("backlight: display power %s, level %u", on ? "on" : "off", fBlSaved);
    }
    bool backlightDark() const { return fBlDark; }
    // the level the panel has or will come back to: what a display that attaches while the panel is dark is told
    uint32_t backlightLevel() {
        uint32_t now = 0;
        if (fBlDark) return fBlSaved ? fBlSaved : fBlUser ? fBlUser : fBlLastOn;
        if (fBlUser) return fBlUser;
        return backlightRead(&now) && now ? now : fBlLastOn;
    }
    // which calls reach the panel, newest first, as the registry property PhxTrace (the brightness slider moved and no
    // brightness parameter arrived, 2026-10-25); the log does not reach the unified log
    char fTrace[40][56] = {}; unsigned fTraceN = 0;
    static bool strstr_brightness(const char *b) { return !strncmp(b, "linear-brightness", 17) || !strncmp(b, "brightness", 10); }
    void trace(const char *what, uint32_t a, uint64_t v) {
        enum { kN = sizeof fTrace / sizeof fTrace[0] };
        char body[44]; snprintf(body, sizeof body, "%s %c%c%c%c=0x%llx", what, (char)(a >> 24), (char)(a >> 16), (char)(a >> 8), (char)a,
                                (unsigned long long)v);
        if (!strncmp(body, "flush", 5) || !strncmp(body, "conn flus", 9) || strchr(body, '*')) return;   // one per brightness step is enough
        if (fTraceN) {   // a run of one call keeps its last value
            const char *last = strchr(fTrace[(fTraceN - 1) % kN], ' ') + 1; const char *eq = strchr(body, '=');
            if (eq && strstr_brightness(body) && !strncmp(body, last, (size_t)(eq - body + 1))) fTraceN--;
        }
        uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        snprintf(fTrace[fTraceN++ % kN], sizeof fTrace[0], "%llu.%llu %s", ns / 1000000000ull, ns / 100000000ull % 10, body);   // uptime, seconds
        char all[kN * 58 + 16] = ""; for (unsigned i = 0; i < kN && i < fTraceN; i++) { strlcat(all, fTrace[(fTraceN - 1 - i) % kN], sizeof all); strlcat(all, "; ", sizeof all); }
        setProperty("PhxTrace", all);
    }
    // the built-in panel is a TFT: AppleBacklightDisplay then drives it (brightness, dimming), as on a MacBook
    IOReturn getAppleSense(IOIndex idx, UInt32 *senseType, UInt32 *primary, UInt32 *extended, UInt32 *displayType) override {
        if (idx != 0 || !fBacklight) return kIOReturnUnsupported;
        if (senseType) *senseType = 0;
        if (primary) *primary = 0;
        if (extended) *extended = 0;
        if (displayType) *displayType = 2;   // kPanelTFTConnect (IOMacOSVideo.h, the NDRV headers)
        return kIOReturnSuccess;
    }
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    IOReturn enableController() override { return kIOReturnSuccess; }
    bool isConsoleDevice() override { return !fBeside; }
    IODeviceMemory *getApertureRange(IOPixelAperture aperture) override {
        if (aperture != kIOFBSystemAperture) return nullptr;
        if (fXCur >= 0) return IODeviceMemory::withRange(fXPhys, (IOPhysicalLength)curRow() * curH());
        return IODeviceMemory::withRange(fBase, (IOPhysicalLength)fRowBytes * fHeight);
    }
    IODeviceMemory *getVRAMRange() override { return getApertureRange(kIOFBSystemAperture); }
    const char *getPixelFormats() override { return IO32BitDirectPixels "\0"; }
    // Scaled modes: the panel also offers rasters larger than its own (2880x1800, 3840x2400), which macOS halves into
    // the HiDPI looks 1440x900 and 1920x1200. (3360x2100 / 1680x1050 is gone: HUBP wants the pitch in 64-pixel steps,
    // 3360 is not one, and the owner did not want the mode.) WindowServer's frames are copied into a buffer of
    // that size in an unused part of the carve-out (kXOff), and the display pipe's scaler (DPP0 DSCL, 4-tap filter)
    // shrinks it to the panel: HUBP0 scans the buffer with a viewport of the raster, DSCL0 takes it to 2560x1600. The
    // register values are Linux amdgpu's for the same plane scaling on this machine (phxscale_tables.h). The firmware
    // runs HUBP0 with TTU off, so none of Linux's DLG/TTU/watermark values apply; only the scaler and the surface change.
    // -phxscaleoff: native only.
    static constexpr uint32_t kXW[2] = { 2880, 3840 }, kXH[2] = { 1800, 2400 };
    static_assert(kXW[0] % 64 == 0 && kXW[1] % 64 == 0, "HUBP0 pitch is taken as the width: it must be a multiple of 64 pixels");
    // VRAM 256 MiB..+36 MiB: past the BAR (the firmware areas, the external heads and the GOP's DMUB windows all sit
    // below 0x0e000000) and far below the DMUB mailbox at the top of the 512 MiB carve-out (0x1fe00000).
    static constexpr uint64_t kXOff = 0x10000000ull, kXBytes = 0x2400000ull;
    bool fXModes = false;
    int fXCur = -1;                    // the scaled mode on the panel (index into kXW), -1 = native
    unsigned fXTick = 0;
    IOMemoryMap *fXMap = nullptr;      // the scaled buffer through its system-RAM address (write-back, see fAliasMap)
    uint64_t fXPhys = 0, fXMc = 0;     // its system physical address and its GPU (MC) address
    IOLock *fXLock = nullptr;
    // native values of everything a scaled mode writes, read before the first switch away from native
    enum { kXSaveMax = 40 };
    PhxRegVal fXSave[kXSaveMax] = {}; unsigned fXSaveN = 0;
    // mode IDs 2 (2880x1800) and 4 (3840x2400), as before 3 was dropped, so a saved 1920x1200 choice still finds its mode
    int xmode(IODisplayModeID m) const { return !fXModes ? -1 : m == 2 ? 0 : m == 4 ? 1 : -1; }
    static IODisplayModeID xModeID(int x) { return x == 0 ? 2 : 4; }
    uint32_t curW() const { return fXCur >= 0 ? kXW[fXCur] : fWidth; }
    uint32_t curH() const { return fXCur >= 0 ? kXH[fXCur] : fHeight; }
    uint32_t curRow() const { return fXCur >= 0 ? kXW[fXCur] * 4 : fRowBytes; }
    static const PhxRegVal *xTable(int x, unsigned *n) {
        switch (x) {
        case 0: *n = sizeof kScale2880 / sizeof kScale2880[0]; return kScale2880;
        default: *n = sizeof kScale3840 / sizeof kScale3840[0]; return kScale3840;
        }
    }
    // the carve-out's system physical and MC addresses, published by PhxBringup (0 until it has run)
    bool carveOut(uint64_t *phys, uint64_t *mc, uint64_t *size) {
        *phys = *mc = *size = 0;
        if (OSIterator *it = fPCI->getChildIterator(gIOServicePlane)) {
            while (OSObject *o = it->getNextObject()) {
                IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
                OSNumber *p = e ? OSDynamicCast(OSNumber, e->getProperty("phx-fb-phys")) : nullptr;
                OSNumber *m = e ? OSDynamicCast(OSNumber, e->getProperty("phx-fb-mc-base")) : nullptr;
                OSNumber *z = e ? OSDynamicCast(OSNumber, e->getProperty("phx-fb-size")) : nullptr;
                if (p && m && z) { *phys = p->unsigned64BitValue(); *mc = m->unsigned64BitValue(); *size = z->unsigned64BitValue(); break; }
            }
            it->release();
        }
        return *phys && *mc && *size >= kXOff + kXBytes;
    }
    enum : uint32_t { kOtg0Lock = 0x504a, kSclMode = 0x41bb, kPitch = 0x3ac7, kAddr = 0x3aca, kAddrHi = 0x3acb };
    void xSave(volatile uint32_t *r) {
        unsigned n; const PhxRegVal *t = xTable(0, &n);
        fXSaveN = 0;
        for (unsigned i = 0; i < n && fXSaveN < kXSaveMax; i++) fXSave[fXSaveN++] = { t[i].reg, r[t[i].reg] };
        static const uint16_t kMore[] = { kSclMode, kPitch, kAddrHi, kAddr };
        for (uint16_t g : kMore) if (fXSaveN < kXSaveMax) fXSave[fXSaveN++] = { g, r[g] };
    }
    // program pipe 0 for scaled mode x (or the saved native state for x < 0), all inside one OTG0 master lock
    void xProgram(int x) {
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        r[kOtg0Lock] = 1;
        if (x < 0) {
            for (unsigned i = 0; i < fXSaveN; i++) r[fXSave[i].reg] = fXSave[i].val;
        } else {
            // Coefficients go to the RAM the scaler is not using (SCL_COEF_RAM_SELECT_CURRENT, bit 12); selecting it
            // (SCL_COEF_RAM_SELECT, bit 8) swaps at the update, as Linux's dpp1_dscl_set_scl_filter does.
            const uint32_t cur = (r[kSclMode] >> 12) & 1;
            r[kSclMode] = 1u | cur << 8;
            unsigned n; const PhxRegVal *t = xTable(x, &n);
            for (unsigned i = 0; i < n; i++) r[t[i].reg] = t[i].val;
            const PhxRegVal *c = x == 1 ? kCoef149 : kCoef116;
            const unsigned cn = x == 1 ? sizeof kCoef149 / sizeof kCoef149[0] : sizeof kCoef116 / sizeof kCoef116[0];
            for (unsigned i = 0; i < cn; i++) r[c[i].reg] = c[i].val;
            r[kSclMode] = 1u | (cur ^ 1u) << 8;
            r[kPitch] = kXW[x] - 1;
            r[kAddrHi] = (uint32_t)(fXMc >> 32);
            r[kAddr] = (uint32_t)fXMc;
        }
        r[kOtg0Lock] = 0;
    }
    // opaque black over the raster of mode x, with non-temporal stores like the frame copies
    void xClear(int x) {
        uint64_t *px = (uint64_t *)fXMap->getVirtualAddress();
        for (uint64_t i = 0, n = (uint64_t)kXW[x] * kXH[x] / 2; i < n; i++) __builtin_nontemporal_store(0xff000000ff000000ull, &px[i]);
        __asm__ __volatile__("sfence" ::: "memory");
    }
    // Something put the firmware's native scan-out back under a scaled mode (a hibernation, the firmware on a wake):
    // the panel would freeze on the old frame at VRAM 0. Called from the VBL timer every 16 ticks, and before the
    // backlight comes back on (a wake: the firmware's native scan-out showed for about a second, 2026-11-25).
    void scaleCheck() {
        if (fXCur < 0 || !fMmio || !fXLock || !IOLockTryLock(fXLock)) return;
        volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
        if (fXCur >= 0 && !fPipeTest && (r[kAddr] != (uint32_t)(fPresent.direct()>=0 ? fPresent.buf[fPresent.direct()] : fXMc) || r[0x3aaa] != (kXH[fXCur] << 16 | kXW[fXCur]))) {
            PFBLOG("scale: pipe 0 lost the %ux%u setup (address 0x%x, viewport 0x%x): programming it again",
                   kXW[fXCur], kXH[fXCur], r[kAddr], r[0x3aaa]);
            // After a hibernation the carve-out holds whatever the firmware left there, not our last frame (the panel
            // showed garbage until WindowServer drew again, 2026-11-25): black until then.
            if (fXMap) xClear(fXCur);
            xProgram(fXCur);
            fPresent.forget(wj::PLost); fFlipGen++;
        }
        IOLockUnlock(fXLock);
    }
#include "wj_fb.inc"
#include "wj_lab.inc"
    IOReturn setScaled(int x) {
        if (!fMmio || fHead || !fXLock) return kIOReturnUnsupported;
        IOLockLock(fXLock);
        const IOReturn rc = setScaledLocked(x);
        IOLockUnlock(fXLock);
        return rc;
    }
    IOReturn setScaledLocked(int x, bool prepareOnly=false) {
        if(x < -1 || x>1) return kIOReturnBadArgument;
        IOReturn ret = kIOReturnSuccess;
        if (x >= 0 && !fXMap) {
            uint64_t phys, mc, size;
            if (!carveOut(&phys, &mc, &size)) {
                PFBLOG("scale: the carve-out is not known yet (phys 0x%llx mc 0x%llx size 0x%llx): %ux%u refused", phys, mc, size, kXW[x], kXH[x]);
                ret = kIOReturnNotReady;
            } else if (IODeviceMemory *dm = IODeviceMemory::withRange(phys + kXOff, kXBytes)) {
                fXMap = dm->map(kIOMapWriteCombineCache); dm->release();
                if (fXMap) {
                    fXPhys = phys + kXOff; fXMc = mc + kXOff;
                    const volatile uint32_t *p = (const volatile uint32_t *)fXMap->getVirtualAddress();
                    unsigned nz = 0; for (uint64_t w = 0; w < kXBytes / 4; w += 4096) nz += p[w] != 0;
                    PFBLOG("scale: buffer at VRAM 0x%llx = system 0x%llx, MC 0x%llx (%u of %llu samples were non-zero)",
                           kXOff, fXPhys, fXMc, nz, kXBytes / 4 / 4096);
                }
            }
            if (!fXMap && ret == kIOReturnSuccess) { PFBLOG("scale: the buffer would not map"); ret = kIOReturnNoMemory; }
        }
        if(prepareOnly) return ret;
        if (ret == kIOReturnSuccess && x != fXCur) {
            volatile uint32_t *r = (volatile uint32_t *)fMmio->getVirtualAddress();
            if (x >= 0) {
                if (fXCur < 0) { xSave(r); flipFixSave(); }
                xClear(x);   // black until WindowServer's first frame of the new size
            }
            const int was = fXCur;
            fXCur = x;
            xProgram(x);
            fPresent.forget(wj::PAsked); fFlipGen++; fFlipSkip = 10;
            PFBLOG("scale: %ux%u -> %ux%u on the panel", was >= 0 ? kXW[was] : fWidth, was >= 0 ? kXH[was] : fHeight,
                   x >= 0 ? kXW[x] : fWidth, x >= 0 ? kXH[x] : fHeight);
            setProperty("PhxFBScaledMode", x >= 0 ? kXW[x] : 0, 32);
        }
        return ret;
    }
    // IOFramebuffer sizes its array by the count and then asks for the list; the menu may be switched in between.
    IOItemCount fListed = 0;
    IOItemCount getDisplayModeCount() override { return fListed = (fXModes ? 3 : 1)*(fMenu ? 2 : 1); }
    IOReturn getDisplayModes(IODisplayModeID *modes) override {
        if(!modes) return kIOReturnBadArgument;
        modes[0] = fModeID; if (fXModes) for (int i = 0; i < 2; i++) modes[1 + i] = xModeID(i);
        const int n=fXModes?3:1;
        if(int(fListed)>n){ for(int i=0;i<n;++i) modes[n+i]=modes[i]|int(wj::Alt); }
        return kIOReturnSuccess; }
    IOReturn getInformationForDisplayMode(IODisplayModeID mode, IODisplayModeInformation *info) override {
        if (!info) return kIOReturnBadArgument;
        wj::Mode m{};
        if(labMode(mode,m)){            // both rates of a raster like build 49's one: same flags, no detailed timing, the real rate
            const uint32_t hz=m.hz==60?wj::Real60:wj::Real120;
            const IOReturn rc=getInformationForDisplayModeStock(mode&~int(wj::Alt),info);
            if(rc==kIOReturnSuccess) info->refreshRate=(IOFixed1616)(((uint64_t)hz<<16)/1000);
            return rc;
        }
        return getInformationForDisplayModeStock(mode,info);
    }
    IOReturn getInformationForDisplayModeStock(IODisplayModeID mode, IODisplayModeInformation *info) {
        if (const int x = xmode(mode); x >= 0) {
            bzero(info, sizeof(*info));
            info->nominalWidth = kXW[x]; info->nominalHeight = kXH[x];
            info->refreshRate = (IOFixed1616)(((uint64_t)fRefreshMilliHz << 16) / 1000);
            info->flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeValidForHiResFlag;
            return kIOReturnSuccess;
        }
        if (mode != fModeID) return kIOReturnBadArgument;
        bzero(info, sizeof(*info));
        info->maxDepthIndex = 0; info->nominalWidth = fWidth; info->nominalHeight = fHeight;
        info->refreshRate = (IOFixed1616)(((uint64_t)fRefreshMilliHz << 16) / 1000);
        info->flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeDefaultFlag;
        // Let CoreDisplay offer a 2x (HiDPI) logical mode backed by this same raster; no new timing or buffer size.
        // Panel only (head 0); -phxhidpioff turns it off. (After dandingdjianjiao's thinkbook-hidpi-fb branch.)
        if (fHiRes) info->flags |= kDisplayModeValidForHiResFlag;
        return kIOReturnSuccess;
    }
    UInt64 getPixelFormatsForDisplayMode(IODisplayModeID, IOIndex) override { return 0; }
    IOReturn getPixelInformation(IODisplayModeID mode, IOIndex depth, IOPixelAperture aperture, IOPixelInformation *pi) override {
        wj::Mode m{};
        if(labMode(mode,m)) mode &= ~int(wj::Alt);
        const int x = xmode(mode);
        if ((mode != fModeID && x < 0) || depth != 0 || aperture != kIOFBSystemAperture || !pi) return kIOReturnUnsupportedMode;
        bzero(pi, sizeof(*pi));
        pi->bytesPerRow = x >= 0 ? kXW[x] * 4 : fRowBytes; pi->bitsPerPixel = 32; pi->pixelType = kIORGBDirectPixels;
        pi->componentCount = 3; pi->bitsPerComponent = 8;
        pi->componentMasks[0] = 0x00FF0000; pi->componentMasks[1] = 0x0000FF00; pi->componentMasks[2] = 0x000000FF;
        strlcpy(pi->pixelFormat, IO32BitDirectPixels, sizeof(pi->pixelFormat));
        pi->activeWidth = x >= 0 ? kXW[x] : fWidth; pi->activeHeight = x >= 0 ? kXH[x] : fHeight;
        return kIOReturnSuccess;
    }
    IOReturn getCurrentDisplayMode(IODisplayModeID *mode, IOIndex *depth) override {
        if(!mode||!depth) return kIOReturnBadArgument;
        *mode = (fXCur >= 0 ? xModeID(fXCur) : fModeID) | int(labLowBit()); *depth = 0; return kIOReturnSuccess; }
    IOReturn getStartupDisplayMode(IODisplayModeID *mode, IOIndex *depth) override { if(!mode||!depth) return kIOReturnBadArgument; *mode = fModeID; *depth = 0; return kIOReturnSuccess; }
#if defined(WJ_RATES)
    // Every request macOS makes while 60 Hz is allowed in this boot, with the mode before and after it.
    IOReturn setDisplayMode(IODisplayModeID mode, IOIndex depth) override {
        const unsigned was = modeNow();
        const IOReturn rc = setDisplayModeNow(mode, depth);
        if (fRateGate) labEvent(rc == kIOReturnSuccess ? EvAsked : EvRefused, WNone, was, rc == kIOReturnSuccess ? modeNow() : unsigned(mode));
        return rc;
    }
    IOReturn setDisplayModeNow(IODisplayModeID mode, IOIndex depth) {
        if (depth != 0) return kIOReturnUnsupported;
#else
    IOReturn setDisplayMode(IODisplayModeID mode, IOIndex depth) override {
        if (depth != 0) return kIOReturnUnsupported;
#endif
#if defined(WJ_RATES)
        if(fMenu) {
            wj::Mode m{};
            return labMode(mode,m) ? labSet(m) : kIOReturnUnsupportedMode;
        }
#endif
        if (const int x = xmode(mode); x >= 0) return setScaled(x);
        if (mode != fModeID) return kIOReturnUnsupported;
        return (fXCur >= 0) ? setScaled(-1) : kIOReturnSuccess; }
    IOReturn getTimingInfoForDisplayMode(IODisplayModeID mode, IOTimingInformation *info) override {
        wj::Mode m{};
        if(labMode(mode,m)) mode &= ~int(wj::Alt);
        if ((mode != fModeID && xmode(mode) < 0) || !info) return kIOReturnUnsupportedMode;
        bzero(info, sizeof(*info));
        info->appleTimingID = kIOTimingIDInvalid;   // no detailed timing: the panel keeps the firmware's
        if (fHead && fCfg.pixelClockKHz) {          // the monitor's: the timing the tool programmed
            IODetailedTimingInformationV2 *d = &info->detailedInfo.v2;
            info->flags = kIODetailedTimingValid;
            d->pixelClock = d->minPixelClock = d->maxPixelClock = (UInt64)fCfg.pixelClockKHz * 1000;
            d->horizontalActive = fCfg.width; d->horizontalBlanking = fCfg.hTotal - fCfg.width;
            d->horizontalSyncOffset = fCfg.hSyncStart - fCfg.width; d->horizontalSyncPulseWidth = fCfg.hSyncEnd - fCfg.hSyncStart;
            d->verticalActive = fCfg.height; d->verticalBlanking = fCfg.vTotal - fCfg.height;
            d->verticalSyncOffset = fCfg.vSyncStart - fCfg.height; d->verticalSyncPulseWidth = fCfg.vSyncEnd - fCfg.vSyncStart;
            d->horizontalSyncConfig = (fCfg.syncFlags & 1) ? kIOSyncPositivePolarity : 0;
            d->verticalSyncConfig = (fCfg.syncFlags & 2) ? kIOSyncPositivePolarity : 0;
            d->numLinks = 1;
        }
        return kIOReturnSuccess;
    }
    IOItemCount getConnectionCount() override { return 1; }
    IOReturn registerForInterruptType(IOSelect type, IOFBInterruptProc proc, OSObject *target, void *ref, void **iref) override {
        if (type == kIOFBVBLInterruptType) {
            for (Irq &q : fVbl) if (!q.proc) {
                q.target = target; q.ref = ref; __atomic_store_n(&q.proc, proc, __ATOMIC_RELEASE);
                PFBLOG("VBL handler %u: %s", (unsigned)(&q - fVbl), target ? target->getMetaClass()->getClassName() : "(no target)");
                if (iref) *iref = &q;
                return kIOReturnSuccess;
            }
            PFBLOG("VBL handler refused: all %u taken", (unsigned)(sizeof fVbl / sizeof fVbl[0]));
            return kIOReturnNoResources;
        }
        if (type == kIOFBConnectInterruptType) { fConnect = { proc, target, ref }; if (iref) *iref = &fConnect; return kIOReturnSuccess; }
        return kIOReturnUnsupported;
    }
    IOReturn unregisterInterrupt(void *iref) override {
        for (Irq &q : fVbl) if (iref == &q) __atomic_store_n(&q.proc, (IOFBInterruptProc)nullptr, __ATOMIC_RELEASE);
        return kIOReturnSuccess;
    }
    IOReturn setInterruptState(void *, UInt32) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *) override { return kIOReturnSuccess; }
    IOReturn setGammaTable(UInt32, UInt32, UInt32, void *, bool) override { return kIOReturnSuccess; }
    IOReturn setCLUTWithEntries(IOColorEntry *, UInt32, UInt32, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setApertureEnable(IOPixelAperture, IOOptionBits) override { return kIOReturnSuccess; }
    IOReturn setStartupDisplayMode(IODisplayModeID, IOIndex) override { return kIOReturnSuccess; }
    // power and connection answers as NullMoth's NMIntelFB/NVRMFB give them: acknowledge at once, never queue on the
    // controller thread (a base-class power change waited 45 s for an acknowledge and froze WindowServer restarts)
    IOReturn setPowerState(unsigned long ordinal, IOService *) override {
#if defined(WJ_RATES)
        if(!ordinal) labReturn();
#endif
        if(!ordinal) flipHome(wj::PAsked);
        handleEvent(ordinal ? kIOFBNotifyDidPowerOn : kIOFBNotifyWillPowerOff);
        return kIOPMAckImplied;
    }
    // After a system sleep IOFramebuffer leaves pagingState false (systemWork, kIOFBNotifyWillSleep) until the driver
    // reports the wake from the controller's power thread. This driver acknowledges power changes itself and never
    // gets onto that thread (handleEvent is a no-op anywhere else), so after a wake from hibernation every user-client
    // call waited in _extEntry for good: WindowServer sat in displayDidWake -> IOFBGetCurrentDisplayModeAndDepth until
    // the watchdog panicked the Mac. debug.phxfb_wake=1 (written once the GPU has been brought up again) opens the
    // gate: pagingState back on and the sleepers on fServerConnect woken, under the controller's work loop.
    static IOReturn wakeGated(OSObject *o, void *, void *, void *, void *) {
        PhxAMDFB *me = static_cast<PhxAMDFB *>(o);
        me->pagingState = true;
        struct Gate : IOWorkLoop { static void wake(IOWorkLoop *w, void *e) { static_cast<Gate *>(w)->wakeupGate(e, false); } };
        if (IOWorkLoop *wl = me->getControllerWorkLoop()) Gate::wake(wl, &me->fServerConnect);
        return kIOReturnSuccess;
    }
    void forceWake() {
        IOWorkLoop *wl = getControllerWorkLoop();
        if (wl) wl->runAction(&PhxAMDFB::wakeGated, this); else pagingState = true;
        deliverFramebufferNotification(kIOFBNotifyDidWake, (void *)true);
        deliverFramebufferNotification(kIOFBNotifyDidPowerOn, (void *)false);   // the pair IOFBController sends after a power-up
        blReapply();
    }
    IOReturn setAttribute(IOSelect attribute, uintptr_t value) override {
        trace("attr", attribute, value);
        if (attribute == kIOWindowServerActiveAttribute) {
            // WindowServer's state for the display: 4 (kIOWSAA_Sleep) when it puts the displays to sleep, 0/1 when it
            // draws again. An external display got no other power call (no kConnectionPower, no sync control).
            const uintptr_t st = value & 0xf;
            if (fHead) { if (st == 4) fConnPower = 0; else if (st <= 1) fConnPower = 1; }
            if (st == 4) gWsAsleep = true;
            else if (st <= 1 && gWsAsleep) {
                gWsAsleep = false;
                if (gPanelCall) { uint64_t d; clock_interval_to_deadline(1500, kMillisecondScale, &d); thread_call_enter_delayed(gPanelCall, d); }
            }
            return kIOReturnSuccess;
        }
        if (attribute == kIOPowerAttribute) {
            displayPower(value != 0);
            if (value) { IOReturn r = IOFramebuffer::setAttribute(attribute, value); handleEvent(kIOFBNotifyDidPowerOn);
                         return r == kIOReturnUnsupported ? kIOReturnSuccess : r; }
            handleEvent(kIOFBNotifyWillPowerOff);
            IOReturn r = IOFramebuffer::setAttribute(attribute, value);
            return r == kIOReturnUnsupported ? kIOReturnSuccess : r;
        }
        return IOFramebuffer::setAttribute(attribute, value);
    }
    IOReturn getAttribute(IOSelect attribute, uintptr_t *value) override {
        if (attribute == kIOWindowServerActiveAttribute) { if (value) *value = 1; return kIOReturnSuccess; }
        return IOFramebuffer::getAttribute(attribute, value);
    }
    IOReturn setAttributeForConnection(IOIndex idx, IOSelect attribute, uintptr_t value) override {
        trace("conn", attribute, value);
        switch (attribute) {
        case kConnectionPower:
            fConnPower = value != 0;
            displayPower(value != 0);
            return kIOReturnSuccess;
        case kConnectionSyncEnable:   // an external display's power: IODisplay stops the syncs to put it to sleep
            if (!fHead) return IOFramebuffer::setAttributeForConnection(idx, attribute, value);
            fConnPower = (value & (kIOHSyncDisable | kIOVSyncDisable | kIOCSyncDisable)) == 0;
            return kIOReturnSuccess;
        case kConnectionColorModesSupported: case kConnectionColorDepthsSupported:
        case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported: case kConnectionColorMode:
        case kConnectionDisplayFlags: case kConnectionFlags:
            return kIOReturnSuccess;
        default: return IOFramebuffer::setAttributeForConnection(idx, attribute, value);
        }
    }
    IOReturn getAttributeForConnection(IOIndex idx, IOSelect attr, uintptr_t *value) override {
        if (attr == kConnectionSupportsHLDDCSense && fHead && idx == 0) return kIOReturnSuccess;   // hasDDCConnect/getDDCBlock
        if (idx != 0 || !value) return kIOReturnBadArgument;
        switch (attr) {
        case kConnectionEnable: case kConnectionCheckEnable: *value = fOnline ? 1 : 0; return kIOReturnSuccess;
        case kConnectionFlags: *value = fHead ? 0 : kIOConnectionBuiltIn; return kIOReturnSuccess;
        case kConnectionSyncEnable:
            if (!fHead) return IOFramebuffer::getAttributeForConnection(idx, attr, value);
            *value = kIOHSyncDisable | kIOVSyncDisable | kIOCSyncDisable | kIONoSeparateSyncControl; return kIOReturnSuccess;
        case kConnectionColorModesSupported: case kConnectionColorMode: *value = 0x00000001; return kIOReturnSuccess;
        case kConnectionColorDepthsSupported: case kConnectionControllerColorDepth: case kConnectionControllerDepthsSupported:
            *value = 0x00000002; return kIOReturnSuccess;
        default: return IOFramebuffer::getAttributeForConnection(idx, attr, value);
        }
    }
    IOReturn connectFlags(IOIndex, IODisplayModeID id, IOOptionBits *flags) override {
        if (flags) *flags = kDisplayModeValidFlag | kDisplayModeSafeFlag | kDisplayModeDefaultFlag;
        return kIOReturnSuccess;
    }
    // The accelerator's display pipe asks for the scan-out: its CPU mapping (frames are copied in) and its physical
    // address in the GPU's VRAM aperture. With no address the pipe got no framebuffer resource, and IOAcceleratorFamily
    // marks a display pipe active only once one exists (init_framebuffer_resource sets +0x298): every WindowServer
    // transaction ended kIOReturnNotReady and no frame reached the panel (2026-10-20).
    // The scan-out through the carve-out, once PhxBringup has published where the carve-out sits (phx-fb-phys) and only
    // if that view holds the pixels the BAR shows. NULL (copy through the BAR) until then.
    IOMemoryMap *aliasMap() {
        if (fAliasMap || fAliasTries >= 3) return fAliasMap;
        if (!OSCompareAndSwap(0, 1, &fAliasBusy)) return nullptr;
        if (!fAliasMap && fAliasTries < 3) {
            fAliasTries++;
            uint64_t fbPhys = 0, barOff = ~0ull;
            if (OSIterator *it = fPCI->getChildIterator(gIOServicePlane)) {
                while (OSObject *o = it->getNextObject()) {
                    IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
                    OSNumber *n = e ? OSDynamicCast(OSNumber, e->getProperty("phx-fb-phys")) : nullptr;
                    if (n) { fbPhys = n->unsigned64BitValue(); break; }
                }
                it->release();
            }
            for (uint32_t i = 0; i < fPCI->getDeviceMemoryCount(); i++) {
                IODeviceMemory *dm = fPCI->getDeviceMemoryWithIndex(i);
                if (dm && fBase >= dm->getPhysicalAddress() && fBase - dm->getPhysicalAddress() < dm->getLength()) {
                    barOff = fBase - dm->getPhysicalAddress();
                    break;
                }
            }
            const uint64_t phys = fbPhys + barOff, bytes = fHead ? kHead1VramBytes : (uint64_t)fRowBytes * fHeight;
            IOMemoryMap *m = nullptr;
            if (fbPhys && barOff != ~0ull)
                if (IODeviceMemory *dm = IODeviceMemory::withRange(phys, bytes)) { m = dm->map(kIOMapWriteCombineCache); dm->release(); }
            if (m) {
                const volatile uint32_t *a = (const volatile uint32_t *)m->getVirtualAddress();
                const volatile uint32_t *b = (const volatile uint32_t *)fSurfMap->getVirtualAddress();
                const uint64_t words = bytes / 4, step = words / 4096 ? words / 4096 : 1;
                unsigned same = 0, nz = 0, n = 0;
                for (uint64_t w = 0; w < words; w += step, n++) { const uint32_t x = a[w], y = b[w]; same += x == y; nz += y != 0; }
                PFBLOG("alias: scan-out at BAR offset 0x%llx = system RAM 0x%llx: %u of %u samples match the BAR (%u non-zero)",
                       barOff, phys, same, n, nz);
                if (same == n && nz) fAliasMap = m; else m->release();
            } else {
                PFBLOG("alias: carve-out 0x%llx, scan-out BAR offset 0x%llx: no system-RAM view, copying through the BAR", fbPhys, barOff);
            }
        }
        fAliasBusy = 0;
        return fAliasMap;
    }
    IOReturn callPlatformFunction(const OSSymbol *fn, bool wait, void *p1, void *p2, void *p3, void *p4) override {
        if (fn && fn->isEqualTo(NVRM_VRAM_FN_SCANOUT)) {
            NVRMVramRequest *r = (NVRMVramRequest *)p1;
            if (!r || r->version != NVRM_VRAM_ABI_VERSION) return kIOReturnBadArgument;
            if (!fSurfMap) return kIOReturnNotReady;
            if (const int f = fHead ? -1 : fPresent.direct(); f >= 0 && fFlipMap) {   // flips stopped here: this is what the panel scans
                r->kva = flipKva(f); r->phys = fXCur >= 0 ? fXPhys : fBase; r->pitch = curRow();
                r->width = curW(); r->height = curH(); r->actualSize = round_page_64((uint64_t)curRow() * curH());
                return kIOReturnSuccess;
            }
            if (const int x = fXCur; x >= 0 && fXMap) {   // a scaled mode: the frame goes to the large buffer
                r->kva = (void *)fXMap->getVirtualAddress();
                r->phys = fXPhys; r->actualSize = round_page_64((uint64_t)kXW[x] * 4 * kXH[x]);
                r->width = kXW[x]; r->height = kXH[x]; r->pitch = kXW[x] * 4;
                return kIOReturnSuccess;
            }
            IOMemoryMap *alias = gAlias ? aliasMap() : nullptr;
            r->kva = (void *)(alias ? alias : fSurfMap)->getVirtualAddress();
            r->phys = fBase; r->actualSize = round_page_64((uint64_t)fRowBytes * fHeight);
            r->width = fWidth; r->height = fHeight; r->pitch = fRowBytes;
            return kIOReturnSuccess;
        }
        if (fn && fn->isEqualTo(NVRM_VRAM_FN_ALLOC)) return vramAlloc((NVRMVramRequest *)p1);
        if (fn && fn->isEqualTo(NVRM_VRAM_FN_FREE)) return vramFree((NVRMVramRequest *)p1);
        if (fn && (fn->isEqualTo(NVRM_GPUVA_FN_HANDLES) || fn->isEqualTo(NVRM_GPUVA_FN_ALLOC) || fn->isEqualTo(NVRM_GPUVA_FN_MAP) ||
                   fn->isEqualTo(NVRM_GPUVA_FN_FREE)))
            return rmCall(fn, p1);
        return IOFramebuffer::callPlatformFunction(fn, wait, p1, p2, p3, p4);
    }
};

OSDefineMetaClassAndStructors(PhxAMDFB, IOFramebuffer)

// The panel's brightness as a display parameter. IOGraphics looks for parameter handlers under the framebuffer, and
// takes a built-in TFT panel for a backlit one (AppleBacklightDisplay) only while a service named "backlight" exists.
class PhxBacklight : public IODisplayParameterHandler {
    OSDeclareDefaultStructors(PhxBacklight)
    PhxAMDFB *fFB = nullptr;
    uint32_t fLevel = kBlMax;
public:
    static PhxBacklight *withFramebuffer(PhxAMDFB *fb) {
        PhxBacklight *b = new PhxBacklight;
        if (b && !b->init()) OSSafeReleaseNULL(b);
        if (b) { b->fFB = fb; fb->backlightRead(&b->fLevel); }
        return b;
    }
    bool setDisplay(IODisplay *display) override {
        if (!display) return true;
        OSObject *p = display->copyProperty(gIODisplayParametersKey);
        OSDictionary *cur = OSDynamicCast(OSDictionary, p);
        OSDictionary *params = cur ? OSDictionary::withDictionary(cur) : OSDictionary::withCapacity(2);
        OSSafeReleaseNULL(p);
        if (!params) return false;
        fLevel = fFB->backlightLevel();
        IODisplay::addParameter(params, gIODisplayBrightnessKey, 0, kBlMax);
        IODisplay::setParameter(params, gIODisplayBrightnessKey, (SInt32)fLevel);
        // CoreBrightness sets the linear ones, as an Intel MacBook's framebuffer offers them: with "brightness" alone
        // the slider moved and no parameter ever reached the panel (2026-10-25)
        const OSSymbol *linear[] = { gIODisplayLinearBrightnessKey, gIODisplayUsableLinearBrightnessKey };
        for (const OSSymbol *k : linear) { IODisplay::addParameter(params, k, 0, kBlMax); IODisplay::setParameter(params, k, (SInt32)fLevel); }
        // The display's power state as its own parameter. Without it AppleBacklightDisplay signals power through
        // "brightness" (0 = off, 1 = dim, 255 = on, IOBacklightDisplay.cpp updatePowerParam), which this handler took for
        // levels: after the lid was closed beside an external monitor and opened again the panel stayed dark until the
        // brightness keys were used (2026-11-15).
        IODisplay::addParameter(params, gIODisplayPowerStateKey, 0, kIODisplayPowerStateOn);
        IODisplay::setParameter(params, gIODisplayPowerStateKey, kIODisplayPowerStateOn);
        display->setProperty(gIODisplayParametersKey, params);
        params->release();
        PFBLOG("backlight: brightness parameter on %s, %u of %u", display->getName(), fLevel, kBlMax);
        return true;
    }
    // the last parameter set, in the registry: PhxAMDFB's log does not reach the unified log
    uint32_t fSets = 0;
    bool doIntegerSet(OSDictionary *, const OSSymbol *paramName, UInt32 value) override {
        setProperty("PhxLastParam", const_cast<OSSymbol *>(paramName)); setProperty("PhxLastValue", value, 32); setProperty("PhxSets", ++fSets, 32);
        fFB->trace(paramName->getCStringNoCopy(), 0x20202020, value);
        if (paramName == gIODisplayPowerStateKey) {
            fFB->displayPower(value != kIODisplayPowerStateOff);
            setProperty("PhxDark", fFB->backlightDark());
            return true;
        }
        setProperty("PhxDark", fFB->backlightDark());
        if (paramName != gIODisplayBrightnessKey && paramName != gIODisplayLinearBrightnessKey
            && paramName != gIODisplayUsableLinearBrightnessKey) return false;
        if (!fFB->backlightSet(value)) return false;
        fLevel = value > kBlMax ? kBlMax : value;
        return true;
    }
    bool doDataSet(const OSSymbol *, OSData *) override { return false; }
    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *d = OSDynamicCast(OSDictionary, properties);
        if (OSCollectionIterator *it = d ? OSCollectionIterator::withCollection(d) : nullptr) {
            while (const OSSymbol *k = OSDynamicCast(OSSymbol, it->getNextObject())) fFB->trace(k->getCStringNoCopy(), 0x2a2a2a2a, 0);
            it->release();
        }
        return kIOReturnUnsupported;
    }
    bool doUpdate() override { return true; }
};
OSDefineMetaClassAndStructors(PhxBacklight, IODisplayParameterHandler)

static IOService *phxBacklightCreate(PhxAMDFB *fb)
{
    PhxBacklight *b = PhxBacklight::withFramebuffer(fb);
    if (!b) return nullptr;
    b->setName("backlight");
    if (!b->attach(fb)) { b->release(); return nullptr; }
    b->registerService();
    return b;
}

// One boot per arming: `nvram phxfb-boot=1` lets the next start take the panel, and start removes the variable and
// commits NVRAM at once, so a boot that panics after this point comes back on the firmware framebuffer without hands.
static bool takeBootArming()
{
    IORegistryEntry *opts = IORegistryEntry::fromPath("/options", gIODTPlane);
    if (!opts) return false;
    OSObject *o = opts->copyProperty("phxfb-boot");
    const bool armed = o != nullptr;
    bool stuck = false;
    OSSafeReleaseNULL(o);
    if (armed) {
        opts->removeProperty("phxfb-boot");
        // the forced commit: the throttled one (IONVRAM-SYNCNOW) left the variable in flash once, and the boot after a
        // panic took the panel again (2026-10-20)
        if (OSString *why = OSString::withCString("phxfb")) { opts->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", why); why->release(); }
        o = opts->copyProperty("phxfb-boot");
        stuck = o != nullptr;
        PFBLOG("NVRAM phxfb-boot taken (%s)", stuck ? "STILL SET: removal refused, not taking the panel" : "removed and committed");
        OSSafeReleaseNULL(o);
    }
    opts->release();
    return armed && !stuck;
}

// The same one-boot arming for the lab: `nvram phxlab=wujie-cadence` turns on scan-locked ticks, starting at the stock 60,
// and makes the cadence and flip commands available in the next boot only. The variable is gone before anything is tried, so whatever
// happens, the boot after that one behaves like the stock driver. No boot-args, EFI or USB stick involved.
// 0 nothing usable, 1 the desktop cadence, 2 the display rates (only a build that has them)
static int takeLabArming()
{
    static const char *const kWords[] = { "wujie-cadence", "wujie-rates" };
    IORegistryEntry *opts = IORegistryEntry::fromPath("/options", gIODTPlane);
    if (!opts) return 0;
    OSObject *o = opts->copyProperty("phxlab");
    if (!o) { opts->release(); return 0; }
    int ok = 0;
    for (int k = 0; k < 2 && !ok; k++) {
    const char *const kWord = kWords[k]; const unsigned kLen = k ? sizeof "wujie-rates" - 1 : sizeof "wujie-cadence" - 1; bool is = false;
    if (!strncmp(o->getMetaClass()->getClassName(), "OSString", 9)) is = static_cast<OSString *>(o)->isEqualTo(kWord);
    else if (OSData *d = OSDynamicCast(OSData, o)) {
        unsigned n = d->getLength(); const char *c = (const char *)d->getBytesNoCopy();
        while (n && !c[n - 1]) n--;
        is = n == kLen;
        for (unsigned i = 0; is && i < n; i++) is = c[i] == kWord[i];
    }
    if (is) ok = k + 1;
    }
    o->release();
    opts->removeProperty("phxlab");
    if (OSString *why = OSString::withCString("phxlab")) { opts->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", why); why->release(); }
    o = opts->copyProperty("phxlab");
    if (o) { ok = 0; o->release(); }           // it would arm every boot: refuse
    opts->release();
    PFBLOG("NVRAM phxlab taken: %s", ok ? "armed for this boot" : "not usable, ignored");
    return ok;
}

// NVRAM "phx-rates" (wj_boot.h). Read: bytes copied, 0 without the variable, -1 without NVRAM or for anything else than text.
[[maybe_unused]] static int ratesRead(char *out, unsigned size)
{
    IORegistryEntry *opts = IORegistryEntry::fromPath("/options", gIODTPlane);
    if (!opts) return -1;
    int n = 0;
    if (OSObject *o = opts->copyProperty("phx-rates")) {
        n = -1;
        if (!strncmp(o->getMetaClass()->getClassName(), "OSString", 9)) {
            const OSString *t = static_cast<OSString *>(o);
            if (t->getLength() <= size) { n = (int)t->getLength(); memcpy(out, t->getCStringNoCopy(), (size_t)n); }
        } else if (OSData *d = OSDynamicCast(OSData, o)) {
            if (d->getLength() <= size) { n = (int)d->getLength(); memcpy(out, d->getBytesNoCopy(), (size_t)n); }
        }
        o->release();
    }
    opts->release();
    return n;
}
// "" takes the variable away. True only if NVRAM reads back what was asked for.
[[maybe_unused]] static bool ratesWrite(const char *word)
{
    IORegistryEntry *opts = IORegistryEntry::fromPath("/options", gIODTPlane);
    if (!opts) return false;
    unsigned n = 0; while (word[n]) n++;
    if (!n) opts->removeProperty("phx-rates");
    else if (OSData *d = OSData::withBytes(word, n)) { opts->setProperty("phx-rates", d); d->release(); }
    if (OSString *why = OSString::withCString("phx-rates")) { opts->setProperty("IONVRAM-FORCESYNCNOW-PROPERTY", why); why->release(); }
    opts->release();
    char now[16] = {};
    return ratesRead(now, sizeof now) == (int)n && !strncmp(now, word, n);
}

static PhxAMDFB *gFbSelf[1 + kPhxExtHeads];
static bool gFbSelfHead2() { return gFbSelf[2] != nullptr; }
static void phxFb1Install();

// Head 1: created by head 0's start, attached to the same PCI device. It starts with nothing connected.
bool PhxAMDFB::startSecond(IOService *provider)
{
    fPCI = OSDynamicCast(IOPCIDevice, provider);
    if (!fPCI || !fBase) return false;
    bool inBar = false;
    for (uint32_t i = 0; i < fPCI->getDeviceMemoryCount(); i++) {
        IODeviceMemory *dm = fPCI->getDeviceMemoryWithIndex(i);
        if (dm && fBase >= dm->getPhysicalAddress() && fBase - dm->getPhysicalAddress() + kHead1VramBytes <= dm->getLength()) inBar = true;
    }
    if (!inBar) { PFBLOG("head %u: VRAM 0x%llx + %llu MB is outside the GPU's BARs", fHead, headVramOff(fHead), kHead1VramBytes >> 20); return false; }
    fBeside = true; fOnline = false;
    fWidth = 2560; fHeight = 1440; fRowBytes = 2560 * 4; fRefreshMilliHz = 60000; fFrameNs = kFrameNs;
    if (IODeviceMemory *sm = IODeviceMemory::withRange(fBase, (IOPhysicalLength)kHead1VramBytes)) {
        fSurfMap = sm->map(kIOMapWriteCombineCache); sm->release();
    }
    if (!fSurfMap) { PFBLOG("head %u: its VRAM at 0x%llx would not map", fHead, (unsigned long long)fBase); return false; }
    fMmio = fPCI->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress5);
    if (fMmio && fMmio->getLength() < 0x5800u * 4) OSSafeReleaseNULL(fMmio);
    uint32_t v = 0;
    PE_parse_boot_argn("phxfb2", &v, sizeof v);
    // 1 = on the panel's IOFBController, as the heads of one GPU are; 2 = a controller of its own. The index is the
    // accelerator's head number either way.
    setProperty("IOFBDependentID", 0x50485846ull << 32 | (v == 2 ? 2 : 1), 64);
    setProperty("IOFBDependentIndex", (uint64_t)fHead, 32);
    setProperty("PhxFBHead", (uint64_t)fHead, 32);
    if (!IOFramebuffer::start(provider)) { OSSafeReleaseNULL(fSurfMap); return false; }
    setProperty("IOFBGammaWidth", 8ull, 32);
    setProperty("IOFBGammaCount", 256ull, 32);
    setProperty("DisplayGammaChannels", 3ull, 32);
    setProperty("DisplayGammaEntryCount", 256ull, 32);
    setProperty("DisplayGammaEntrySize", 1ull, 32);
    publishMode();
    fVblTimer = thread_call_allocate(vblFire, this);
    static IOPMPowerState states[2] = {
        { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
        { 1, kIOPMDeviceUsable, kIOPMPowerOn, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 },
    };
    registerPowerDriver(this, states, 2);
    gFbSelf[fHead] = this;
    phxFb1Install();
    PFBLOG("head %u published, offline: VRAM offset 0x%llx (physical 0x%llx), %llu MB", fHead, headVramOff(fHead), (unsigned long long)fBase,
           kHead1VramBytes >> 20);
    return true;
}

bool PhxAMDFB::start(IOService *provider)
{
    if (fHead) return startSecond(provider);
    char arg[8];
    if (PE_parse_boot_argn("-phxfboff", arg, sizeof arg)) { PFBLOG("-phxfboff: leaving the firmware framebuffer"); return false; }
    if (!takeBootArming()) { PFBLOG("NVRAM phxfb-boot not set: leaving the firmware framebuffer this boot"); return false; }
    fPCI = OSDynamicCast(IOPCIDevice, provider);
    if (!fPCI) return false;
    if (OSIterator *it = fPCI->getChildIterator(gIOServicePlane)) {
        while (OSObject *o = it->getNextObject())
            if (o != this && OSDynamicCast(IOFramebuffer, o)) fBeside = true;
        it->release();
    }
    PE_Video v;
    bzero(&v, sizeof(v));
    IOPlatformExpert *pe = getPlatform();
    if (!pe || pe->getConsoleInfo(&v) != kIOReturnSuccess || !v.v_baseAddr || v.v_depth != 32 || !v.v_width || !v.v_height ||
        v.v_rowBytes < v.v_width * 4 || v.v_width > 16384 || v.v_height > 16384) {
        PFBLOG("no usable boot console (base 0x%lx %lux%lu depth %lu row %lu): leaving the firmware framebuffer",
               v.v_baseAddr, v.v_width, v.v_height, v.v_depth, v.v_rowBytes);
        return false;
    }
    fWidth = (uint32_t)v.v_width; fHeight = (uint32_t)v.v_height; fRowBytes = (uint32_t)v.v_rowBytes;
    // once the video console is up, the platform expert hands out the console's kernel mapping, not the physical
    // address. The GOP surface sits in one of the GPU's BARs (VRAM aperture): find the BAR whose start holds the same
    // pixels as the console mapping. (A descriptor over the mapping would need prepare(): getPhysicalSegment on an
    // unwired one panicked, 2026-10-20.)
    uint64_t base = v.v_baseAddr;
    if (base >= 0xFFFF800000000000ull) {
        const volatile uint32_t *con = (const volatile uint32_t *)(uintptr_t)base;
        const uint32_t probeWords = 64u * 1024u / 4u;
        uint64_t found = 0;
        for (uint32_t i = 0; i < fPCI->getDeviceMemoryCount() && !found; i++) {
            IODeviceMemory *dm = fPCI->getDeviceMemoryWithIndex(i);
            if (!dm || dm->getLength() < (IOByteCount)fRowBytes * fHeight) continue;
            IODeviceMemory *sub = IODeviceMemory::withSubRange(dm, 0, 64u * 1024u);
            IOMemoryMap *m = sub ? sub->map(kIOMapInhibitCache) : nullptr;
            OSSafeReleaseNULL(sub);
            if (!m) continue;
            const volatile uint32_t *bar = (const volatile uint32_t *)m->getVirtualAddress();
            uint32_t same = 0, nz = 0;
            for (uint32_t w = 0; w < probeWords; w++) { const uint32_t a = con[w], b = bar[w]; same += a == b; nz += a != 0; }
            PFBLOG("BAR index %u at 0x%llx: %u of %u words match the console (%u non-zero)", i,
                   (unsigned long long)dm->getPhysicalAddress(), same, probeWords, nz);
            if (same == probeWords && nz) found = dm->getPhysicalAddress();
            m->release();
        }
        if (!found) { PFBLOG("the console surface is in none of the GPU's BARs: leaving the firmware framebuffer"); return false; }
        base = found;
    }
    // early in boot the platform expert hands out the physical address with a flag in its low bits (0x820000001): taken
    // as is, every row WindowServer drew landed one byte off and the panel showed swapped colours (2026-10-20)
    base &= ~(uint64_t)PAGE_MASK;
    fBase = (IOPhysicalAddress)base;
    PFBLOG("console: %ux%u row %u depth %lu at physical 0x%llx", fWidth, fHeight, fRowBytes, v.v_depth, (unsigned long long)fBase);
    if (IODeviceMemory *sm = IODeviceMemory::withRange(fBase, (IOPhysicalLength)fRowBytes * fHeight)) {
        fSurfMap = sm->map(kIOMapWriteCombineCache); sm->release();
    }
    if (!fSurfMap) { PFBLOG("the console surface at 0x%llx would not map write-combined", (unsigned long long)fBase); return false; }
    // IOFramebuffer::start makes the framebuffer's controller only from a dependent ID that is already set
    // (IOFBController::copyController(kDepIDCreate)); without one the controller stays NULL and the first power-change
    // callout dereferences it (IOFramebuffer::powerStateWillChangeTo, panic 2026-10-20)
    setProperty("IOFBDependentID", 0x50485846ull << 32 | 1, 64);   // 'PHXF'
    setProperty("IOFBDependentIndex", 0ull, 32);
    // the backlight's handler comes first: IOGraphics checks for a "backlight" service once, when the framebuffer opens
    fMmio = fPCI->mapDeviceMemoryWithRegister(kIOPCIConfigBaseAddress5);
    if (fMmio && fMmio->getLength() < (kBlLock + kBlSeqs[1] + 1) * 4) OSSafeReleaseNULL(fMmio);
    uint32_t bl = 0;
    if (PE_parse_boot_argn("-phxbloff", arg, sizeof arg)) PFBLOG("backlight: -phxbloff, no brightness control");
    else if (!backlightRead(&bl)) PFBLOG("backlight: the PWM is not running (no MMIO view, or off), no brightness control");
    else if (!(fBacklight = phxBacklightCreate(this))) PFBLOG("backlight: the handler would not attach");
    else {
        PFBLOG("backlight: PWM at %u of %u", bl, kBlMax); fBlLastOn = bl;
        if (const uint32_t u = blLoad()) { fBlUser = fBlLastOn = u; backlightWrite(u); PFBLOG("backlight: the user's level %u from NVRAM", u); }
    }
    fHiRes = !PE_parse_boot_argn("-phxhidpioff", arg, sizeof arg);   // start() is the panel (head 0)
    fXModes = fHiRes && fMmio && !PE_parse_boot_argn("-phxscaleoff", arg, sizeof arg);
    if (fXModes) fXLock = IOLockAlloc();
    if (!fXLock) fXModes = false;
    setProperty("PhxFBHiResModeFlag", fHiRes);
    PFBLOG("HiRes (HiDPI) mode flag %s for %ux%u", fHiRes ? "on" : "off (-phxhidpioff)", fWidth, fHeight);
    labSetup();
    if (!IOFramebuffer::start(provider)) {
#if defined(WJ_RATES)
        if(fLabCall){thread_call_free(fLabCall); fLabCall=nullptr;}
#endif
        __atomic_store_n(&gWJBurst,false,__ATOMIC_RELEASE);
        labRelease();
        if (fBacklight) { fBacklight->detach(this); OSSafeReleaseNULL(fBacklight); }
        OSSafeReleaseNULL(fMmio); OSSafeReleaseNULL(fSurfMap); return false; }
    fVa = IORangeAllocator::withRange(kVaSize - 1, PAGE_SIZE, 0, IORangeAllocator::kLocking);
    poolInit();
    setProperty("built-in", kOSBooleanTrue);
    setProperty("IOFBGammaWidth", 8ull, 32);
    setProperty("IOFBGammaCount", 256ull, 32);
    setProperty("DisplayGammaChannels", 3ull, 32);
    setProperty("DisplayGammaEntryCount", 256ull, 32);
    setProperty("DisplayGammaEntrySize", 1ull, 32);
    measureRefresh();
    cadenceStart();
    __atomic_store_n(&gWJPace,fPace,__ATOMIC_RELEASE);
    publishMode();
    fVblTimer = thread_call_allocate(vblFire, this);
    vblStart();
    static IOPMPowerState states[2] = {
        { 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
        { 1, kIOPMDeviceUsable, kIOPMPowerOn, kIOPMPowerOn, 0, 0, 0, 0, 0, 0, 0, 0 },
    };
    registerPowerDriver(this, states, 2);
    { extern void phxFbWakeInstall(void *); phxFbWakeInstall(this); }
    addFramebufferNotification(&PhxAMDFB::fbEvent, this, nullptr);
    gPhxPanel = this;
    gPanelCall = thread_call_allocate([](thread_call_param_t, thread_call_param_t) { if (gPhxPanel) gPhxPanel->panelOnline(); }, nullptr);
    phxHoldInit(this, kBootHoldSec);
    phxAgdcInstall();
    if (!gAliasSysctl) { for (auto *o : kFbOids) sysctl_register_oid(o); gAliasSysctl = true; }
    PFBLOG("panel published: %ux%u row %u at 0x%llx (vbl timer %s)", fWidth, fHeight, fRowBytes,
           (unsigned long long)fBase, fVblTimer ? "running" : "MISSING");
    uint32_t two = 0, three = 0;
    PE_parse_boot_argn("phxfb2", &two, sizeof two); PE_parse_boot_argn("phxfb3", &three, sizeof three);
    for (unsigned h = 1; h <= kPhxExtHeads && two && (h == 1 || three); h++) {
        PhxAMDFB *s = OSTypeAlloc(PhxAMDFB);
        if (s && s->init(nullptr)) {
            s->setHead(h, fBase + headVramOff(h));
            if (!s->attach(provider)) OSSafeReleaseNULL(s);
            else if (!s->start(provider)) { s->detach(provider); OSSafeReleaseNULL(s); }
        } else OSSafeReleaseNULL(s);
        fExt[h - 1] = s;
        if (!s) { PFBLOG("head %u would not start", h); break; }
    }
    return true;
}

static int gFbWakes;
static int sysctl_fbwake SYSCTL_HANDLER_ARGS {
    int v = gFbWakes;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (v) for (PhxAMDFB *fb : gFbSelf) if (fb) { fb->forceWake(); gFbWakes++; IOLog("PhxFB: wake forced (%d)\n", gFbWakes); }
    return 0;
}
SYSCTL_PROC(_debug, OID_AUTO, phxfb_wake, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0, sysctl_fbwake, "I",
            "write 1 after a system wake, once the GPU is up again: lets WindowServer back into the framebuffer");

static int sysctl_phx_flip SYSCTL_HANDLER_ARGS {
    PhxAMDFB *fb=gPhxPanel;
    int v=fb?fb->flipIsOn():0;
    if(req->newptr && req->newlen!=sizeof v) return EINVAL;
    const int err=sysctl_handle_int(oidp,&v,0,req);
    if(err||!req->newptr) return err;
    return fb?fb->flipCommand(v):ENXIO;
}
static int sysctl_phx_cadence SYSCTL_HANDLER_ARGS {
    PhxAMDFB *fb=gPhxPanel;
    int v=fb?fb->cadenceNow():0;
    if(req->newptr && req->newlen!=sizeof v) return EINVAL;
    const int err=sysctl_handle_int(oidp,&v,0,req);
    if(err||!req->newptr) return err;
    return fb?fb->cadenceCommand(v):ENXIO;
}
static int sysctl_phx_scan SYSCTL_HANDLER_ARGS {
    PhxAMDFB *fb=gPhxPanel;
    if(arg2){ if(req->newptr) return EPERM; return !fb?ENXIO:arg2==1?fb->scanRead(req):fb->statsRead(req); }
    int v=0;
    if(req->newptr && req->newlen!=sizeof v) return EINVAL;
    const int err=sysctl_handle_int(oidp,&v,0,req);
    if(err||!req->newptr) return err;
    return fb?fb->scanCommand(v):ENXIO;
}
// nvrm-accel.cpp: head 0 only, fb is a framebuffer the accelerator holds
int wjFlipBegin(IOService *fb,uint32_t w,uint32_t h,void **kva,uint32_t *pitch,int *slot,uint32_t *gen) {
    PhxAMDFB *p=OSDynamicCast(PhxAMDFB,fb);
    return p?p->flipBegin(w,h,kva,pitch,slot,gen):0;
}
bool wjFlipEnd(IOService *fb,int slot,uint32_t gen) { PhxAMDFB *p=OSDynamicCast(PhxAMDFB,fb); return p&&p->flipEnd(slot,gen); }
bool wjFlipDone(IOService *fb) { PhxAMDFB *p=OSDynamicCast(PhxAMDFB,fb); return !p||p->flipDone(); }
#if defined(WJ_RATES)
static int sysctl_phx_rates SYSCTL_HANDLER_ARGS {
    int v=0;
    if(req->newptr && req->newlen!=sizeof v) return EINVAL;
    const int err=sysctl_handle_int(oidp,&v,0,req);
    if(err||!req->newptr) return err;
    PhxAMDFB *fb=gPhxPanel;
    return fb?fb->labCommand(v):ENXIO;
}
#endif
static int sysctl_fblid SYSCTL_HANDLER_ARGS {
    int v = -1;
    int err = sysctl_handle_int(oidp, &v, 0, req);
    if (err || !req->newptr) return err;
    if (gFbSelf[0] && (v == 0 || v == 1)) gFbSelf[0]->lidChanged(v == 1);
    return 0;
}
SYSCTL_PROC(_debug, OID_AUTO, phxfb_lid, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0, sysctl_fblid, "I",
            "test: 1 = act as if the lid closed, 0 = as if it opened (the panel leaves the desktop beside an external monitor)");

void phxFbWakeInstall(void *fb) { if (!gFbSelf[0]) { gFbSelf[0] = static_cast<PhxAMDFB *>(fb); sysctl_register_oid(&sysctl__debug_phxfb_wake); sysctl_register_oid(&sysctl__debug_phxfb_lid); } }

// debug.phxfb1_* for head 1 and debug.phxfb2_* for head 2: arg2 is the head
static int sysctl_fbNconfig SYSCTL_HANDLER_ARGS {
    PhxAMDFB *fb = gFbSelf[arg2];
    if (!fb) return ENXIO;
    if (!req->newptr) { PhxFB1Config c = fb->config(); c.version = 1; return SYSCTL_OUT(req, &c, sizeof c); }
    if (req->newlen != sizeof(PhxFB1Config)) return EINVAL;
    PhxFB1Config *c = (PhxFB1Config *)IOMalloc(sizeof(PhxFB1Config));
    if (!c) return ENOMEM;
    int err = SYSCTL_IN(req, c, sizeof *c);
    if (!err) { const IOReturn r = fb->applyConfig(*c); err = r == kIOReturnSuccess ? 0 : r == kIOReturnBadArgument ? EINVAL : ENXIO; }
    IOFree(c, sizeof(PhxFB1Config));
    return err;
}
SYSCTL_PROC(_debug, OID_AUTO, phxfb1_config, CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 1, sysctl_fbNconfig, "S,PhxFB1Config",
            "head 1 (HDMI): the mode and EDID of the monitor user space has lit, or offline");
SYSCTL_PROC(_debug, OID_AUTO, phxfb2_config, CTLTYPE_OPAQUE | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 2, sysctl_fbNconfig, "S,PhxFB1Config",
            "head 2 (USB-C DisplayPort, phxfb3=1): the mode and EDID of the monitor user space has lit, or offline");
static int sysctl_fbNpower SYSCTL_HANDLER_ARGS {
    int v = gFbSelf[arg2] ? (int)gFbSelf[arg2]->connPower() : -1;
    return sysctl_handle_int(oidp, &v, 0, req);
}
SYSCTL_PROC(_debug, OID_AUTO, phxfb1_power, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 1, sysctl_fbNpower, "I",
            "head 1: the connection power WindowServer last asked for (0 = display sleep)");
SYSCTL_PROC(_debug, OID_AUTO, phxfb2_power, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 2, sysctl_fbNpower, "I",
            "head 2: the connection power WindowServer last asked for (0 = display sleep)");
static int sysctl_fb1hw SYSCTL_HANDLER_ARGS {
    int v = gFbSelf[1] ? gFbSelf[1]->hwState() : -1;
    return sysctl_handle_int(oidp, &v, 0, req);
}
SYSCTL_PROC(_debug, OID_AUTO, phxfb1_hw, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 0, sysctl_fb1hw, "I",
            "the external ports: bit 0 monitor on the HDMI port (HPD), bit 1 its encoder on, bit 2 DAL DMUB firmware running, bit 3 OTG1 running, bit 4 DP sink on the USB-C port, bit 5 its encoder on, bit 6 OTG2 running, bit 7 head 2 exists");
static struct sysctl_oid *const kFb1Oids[] = { &sysctl__debug_phxfb1_config, &sysctl__debug_phxfb1_power, &sysctl__debug_phxfb1_hw };
static struct sysctl_oid *const kFb2Oids[] = { &sysctl__debug_phxfb2_config, &sysctl__debug_phxfb2_power };
static bool gFb1Sysctl, gFb2Sysctl;
static void phxFb1Install() {
    if (!gFb1Sysctl && gFbSelf[1]) { for (auto *o : kFb1Oids) sysctl_register_oid(o); gFb1Sysctl = true; }
    if (!gFb2Sysctl && gFbSelf[2]) { for (auto *o : kFb2Oids) sysctl_register_oid(o); gFb2Sysctl = true; }
}

void PhxAMDFB::stop(IOService *provider)
{
    fStopping = true;
    if (gPhxPanel == this) gPhxPanel = nullptr;
    for (PhxAMDFB *&e : fExt) if (e) { e->terminate(kIOServiceRequired | kIOServiceSynchronous); OSSafeReleaseNULL(e); }
    if (fHead) {
        if (gFbSelf[fHead] == this) gFbSelf[fHead] = nullptr;
        if (fHead == 1 && gFb1Sysctl) { for (auto *o : kFb1Oids) sysctl_unregister_oid(o); gFb1Sysctl = false; }
        if (fHead == 2 && gFb2Sysctl) { for (auto *o : kFb2Oids) sysctl_unregister_oid(o); gFb2Sysctl = false; }
    } else {
        if (gFbSelf[0] == this) { gFbSelf[0] = nullptr; sysctl_unregister_oid(&sysctl__debug_phxfb_wake); sysctl_unregister_oid(&sysctl__debug_phxfb_lid); }
        phxAgdcRemove();
        if (gAliasSysctl) { for (auto *o : kFbOids) sysctl_unregister_oid(o); gAliasSysctl = false; }
    }
    if(!fHead){
        __atomic_store_n(&gWJPace,false,__ATOMIC_RELEASE);
        __atomic_store_n(&gWJBurst,false,__ATOMIC_RELEASE);
#if defined(WJ_RATES)
        if(fLabCall){
            thread_call_cancel(fLabCall);
            while(!thread_call_free(fLabCall)){thread_call_cancel(fLabCall);IOSleep(5);}
            fLabCall=nullptr;
        }
        labReturn();
#endif
        labRelease();
        fFlipOn=false; flipHome(wj::PAsked);
    }
    if (fVblTimer) { thread_call_cancel(fVblTimer); while (!thread_call_free(fVblTimer)) { thread_call_cancel(fVblTimer); IOSleep(5); } fVblTimer = nullptr; }
    if (fBlSaveCall) { thread_call_cancel(fBlSaveCall); while (!thread_call_free(fBlSaveCall)) { thread_call_cancel(fBlSaveCall); IOSleep(5); } fBlSaveCall = nullptr; }
    gPhxFrameAbs[fHead] = 0;
    if (fBacklight) { fBacklight->terminate(); OSSafeReleaseNULL(fBacklight); }
    if (fXCur >= 0 && fMmio) { fXCur = -1; xProgram(-1); }   // the firmware's native scan-out back before the buffer goes
    OSSafeReleaseNULL(fXMap);
    OSSafeReleaseNULL(fFlipMap);
    if (fXLock) { IOLockFree(fXLock); fXLock = nullptr; }
    OSSafeReleaseNULL(fMmio);
    OSSafeReleaseNULL(fAliasMap);
    OSSafeReleaseNULL(fSurfMap);
    OSSafeReleaseNULL(fVa);
    poolFree();
    IOFramebuffer::stop(provider);
}
