// WUJIE15XA: tear-free, hardware-confirmed presents on HUBP0. No IOKit in here, the B-machine tests compile it too.
//
// The stock path copies every frame into the one surface the panel is scanning. A copy can therefore land across a
// scan (torn), or be overwritten before it was ever scanned, and nothing in the driver can tell. Here a frame is copied
// into a surface that is NOT being scanned, HUBP0 is pointed at it, and the frame only counts as presented once the
// hardware says so (SURFACE_FLIP_PENDING clear and EARLIEST_INUSE equal to the new address), the test Linux's
// hubp2_is_flip_pending makes. The write order (high, then low) and the latch at the next VUPDATE are what this same
// machine's Linux traces show; the address registers are the ones the scaled modes already program on it.
// Surfaces stay physically contiguous in the carve-out: no GPU page tables, VMIDs, TLB or aperture registers.
#pragma once
#include "wj_layout.h"
namespace wj {
constexpr uint32_t FlipPending=0x100u;
// SURFACE_UPDATE_LOCK, FLIP_TYPE (immediate), VUPDATE_SKIP_NUM, MASTER_UPDATE_LOCK_STATUS, stereosync flips
constexpr uint32_t FlipUnsafe=0x000132f3u;
constexpr uint32_t OdmHistory=0x400u, OdmCurrent=0x2000u;
enum PresentWhy : uint32_t { PNone, PScan, PView, PAddress, PControl, PUnderflow, PNotLatched, PLost, PMemory, PAsked };
enum PresentState : uint32_t { POff, PArmed, PFault };

inline uint64_t address(uint32_t hi,uint32_t lo){return uint64_t(hi&0xffff)<<32|lo;}

struct Presenter {
    enum : int { Count=3, Home=-1, None=-2 };
    uint64_t buf[Count]={}, home=0, programmed=0;
    int front=Home, pend=None;
    uint32_t w=0,h=0, state=POff, why=PNone, odmBase=0, hubpBase=0;
    uint32_t pendFrame=0, lastLatch=0; uint64_t pendNs=0;
    bool haveLatch=false;
    // submitted: flips written. latched: flips the scan-out confirmed. gap[k]: panel frames between two confirmed flips.
    uint64_t submitted=0, latched=0, gap[4]={}, late=0, faults=0;

    template<class IO> uint64_t earliest(IO &io){return address(io.rd(EarlyHi),io.rd(EarlyLo));}
    template<class IO> uint64_t wanted(IO &io){return address(io.rd(AddrHi),io.rd(AddrLo));}
    static bool okTotal(uint32_t last){const uint32_t t=(last>>16)&0x7fff;return t==VT;}

    template<class IO> PresentWhy check(IO &io) {
        const uint32_t m=io.rd(Master), o=io.rd(Input), hub=io.rd(Hubp), fc=io.rd(FlipCtl);
        if(m==UINT32_MAX||!(m&1)||io.rd(HTotal)!=HT-1||io.rd(VTotal)!=VT-1||!okTotal(io.rd(Last))||
           (io.rd(Stream)&0x10001)!=0x10001) return PScan;
        if(o==UINT32_MAX||hub==UINT32_MAX||(o&OdmCurrent)) return PUnderflow;
        if(state==PArmed ? ((o&OdmHistory)&~odmBase)||((hub^hubpBase)&0x70000000u) : (o&OdmHistory)!=0) return PUnderflow;
        if(!scanFormat(io,w,h)) return PView;
        if((hub&1)||fc==UINT32_MAX||(fc&FlipUnsafe)||io.rd(SurfCtl)!=0||(io.rd(SurfVmid)&0xf)!=0||io.rd(Lock)!=0) return PControl;
        return PNone;
    }
    void drop(uint32_t reason,bool fault){
        haveLatch=false;
        if(state==PFault||(state==POff&&!fault)) return;    // a fault, and the first reason for it, stay for this boot
        state=fault?PFault:POff; why=reason; if(fault) ++faults;
    }
    // Takes over from whatever single surface is on the panel. Writes nothing.
    template<class IO> bool arm(IO &io,uint64_t homeAddress,const uint64_t (&b)[Count],uint32_t width,uint32_t height) {
        if(state!=POff) return state==PArmed;
        w=width; h=height;
        for(int i=0;i<Count;++i){
            // one high word for all: a flip then changes a single register, nothing to tear
            if(!b[i]||(b[i]&0xffff)||b[i]==homeAddress||(b[i]>>32)!=(homeAddress>>32)){why=PAddress;return false;}
            for(int j=0;j<i;++j) if(b[i]==b[j]){why=PAddress;return false;}
        }
        const PresentWhy rc=check(io);
        if(rc!=PNone){why=rc;return false;}
        if((io.rd(FlipCtl)&FlipPending)||wanted(io)!=homeAddress||earliest(io)!=homeAddress){why=PAddress;return false;}
        for(int i=0;i<Count;++i) buf[i]=b[i];
        home=programmed=homeAddress; front=Home; pend=None;
        odmBase=io.rd(Input)&OdmHistory; hubpBase=io.rd(Hubp);
        haveLatch=false; state=PArmed; why=PNone;
        return true;
    }
    int freeBuffer() const { for(int i=0;i<Count;++i) if(i!=front&&i!=pend) return i; return None; }
    // The surface a plain copy must go to when flips are off: always the one HUBP0 was last pointed at.
    int direct() const { return pend>=0?pend:front; }

    enum Poll { Idle, Waiting, Latched, Failed };
    template<class IO> Poll poll(IO &io) {
        if(state!=PArmed) return Failed;
        if(pend==None) return Idle;
        const uint32_t fc=io.rd(FlipCtl), f=io.rd(Frame), o=io.rd(Input);
        if(fc==UINT32_MAX||f>CountMask||o==UINT32_MAX){drop(PScan,true);return Failed;}
        if((o&OdmCurrent)||((o&OdmHistory)&~odmBase)){drop(PUnderflow,true);return Failed;}
        if(!(fc&FlipPending)&&earliest(io)==buf[pend]){
            if(haveLatch){
                const uint32_t n=(f-lastLatch)&CountMask;
                ++gap[n<=1?0:n==2?1:n==3?2:3];
            }
            haveLatch=true; lastLatch=f; front=pend; pend=None; ++latched;
            return Latched;
        }
        // Three scans, or 60 ms if the scan itself stopped. The panel still shows a complete older frame.
        if(((f-pendFrame)&CountMask)>=3||io.ns()-pendNs>60000000ull){drop(PNotLatched,true);return Failed;}
        return Waiting;
    }
    // The buffer must hold the whole frame (stores fenced) before this is called.
    template<class IO> bool commit(IO &io,int i) {
        if(state!=PArmed||i<0||i>=Count||i==front||i==pend) return false;
        if(pend!=None){
            for(unsigned n=0;n<80&&poll(io)==Waiting;++n){if(!n) ++late; io.us(250);}
            if(state!=PArmed) return false;
            if(pend!=None) return false;       // this frame is dropped, the one in flight still lands
        }
        if(wanted(io)!=programmed){front=Home;pend=None;drop(PLost,true);return false;}
        const PresentWhy rc=check(io);
        if(rc!=PNone){drop(rc,true);return false;}
        pendFrame=io.rd(Frame); pendNs=io.ns();
        io.wr(AddrHi,uint32_t(buf[i]>>32)); io.wr(AddrLo,uint32_t(buf[i]));
        (void)io.rd(AddrLo);                   // posts the write
        programmed=buf[i]; pend=i; ++submitted;
        return true;
    }
    // Back to the stock surface, which must already hold the picture. Also usable after a fault.
    template<class IO> bool goHome(IO &io,uint32_t reason) {
        if(!home) return true;
        if(wanted(io)==home&&earliest(io)==home){forget(reason);return true;}
        if(io.rd(Lock)!=0||(io.rd(FlipCtl)&FlipUnsafe)) return false;
        io.wr(AddrHi,uint32_t(home>>32)); io.wr(AddrLo,uint32_t(home));
        (void)io.rd(AddrLo);
        programmed=home;
        bool ok=false;
        for(unsigned n=0;n<200&&!ok;++n){ok=!(io.rd(FlipCtl)&FlipPending)&&earliest(io)==home; if(!ok) io.us(250);}
        front=Home; pend=None;
        drop(ok?reason:PNotLatched,!ok);
        return ok;
    }
    // Someone else (the scaler, a firmware wake) has programmed the stock surface.
    void forget(uint32_t reason){front=Home;pend=None;programmed=home;drop(reason,false);}
};

// ---- the software VBL, locked to the scan it stands for ----------------------------------------------------------
constexpr uint32_t TickLine=24;     // default; the driver passes tickLine(VSTARTUP) of the running firmware timing
// ns from a scan position to line `at` of the next frame, or with every=2 of the one after; 0 = position unusable. skipped: the tick came so late that the
// next one would follow within a third of a frame, so one is left out.
inline uint64_t toNextTick(uint32_t line,uint32_t total,uint32_t nativeMilliHz,bool &skipped,uint32_t at=TickLine,uint32_t every=1){
    skipped=false;
    if(total!=VT||line>=total||!((nativeMilliHz>=118000&&nativeMilliHz<=122000)||(nativeMilliHz>=59000&&nativeMilliHz<=61000))||at>=VT||every<1||every>2) return 0;
    uint32_t lines=total-line+at;           // a tick a few lines early (line<at) still stands for this frame
    if(lines<total/3){lines+=total;skipped=true;}
    lines+=(every-1)*total;
    return uint64_t(lines)*1000000000000ull/(uint64_t(nativeMilliHz)*VT);
}
} // namespace wj
