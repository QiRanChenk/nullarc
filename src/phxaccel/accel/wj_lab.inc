// Included inside PhxAMDFB after wj_fb.inc: latched presents, the frame recorder and their controls.
// Lock order: fXLock is a leaf. Nothing below calls out of this file while holding it.
static constexpr uint64_t kFlipOff = kXOff + kXBytes;                       // 292 MiB, three surfaces of 36 MiB behind the scaled one
static constexpr uint64_t kFlipBytes = 3 * kXBytes;                         // ends at 400 MiB
static_assert(kFlipOff==wj::FlipAt&&kFlipOff+kFlipBytes==wj::FlipEnd&&kXBytes==wj::SlotBytes&&kXOff==wj::StockAt,"wj_layout.h describes these surfaces");
wj::Presenter fPresent{};
bool fFlipGate=false;               // boot-arg phxflip=wujie-latched
volatile bool fFlipOn=false;        // debug.phx_flip
volatile bool fPipeTest=false;
uint32_t fFlipGen=0;                // mode switches: a frame copied for the old mode is not shown in the new one
uint32_t fFlipSkip=0; volatile SInt32 fDirect=0;    // calls left before the next attempt to arm; plain copies into the scanned surface
uint32_t fFlipDropped=0, fFlipStale=0, fTickSkips=0, fTickBlind=0;
IOMemoryMap *fFlipMap=nullptr;
uint64_t fFlipMc=0, fFlipSince=0;
uint32_t fFlipReady=0;              // 0 unmapped, 1 canary laid, 2 usable, 3 unusable
uint32_t fFlipLayout=~0u;            // wj::LayoutWhy
thread_call_t fLeaseCall=nullptr;    // switches flips off by itself: a wrong picture must not need a working keyboard or network
uint32_t fFlipRaw[6]={};            // what a refused arm saw: FlipCtl, SurfCtl, VMID, Hubp, Input, ViewSize

uint8_t *flipKva(int i) const { return (uint8_t *)fFlipMap->getVirtualAddress()+uint64_t(i)*kXBytes; }
static uint32_t canary(uint64_t at){return uint32_t(at>>12)*2654435761u^0x5a5aa5a5u;}
// Nothing in this driver, PhxBringup or the boot tools uses this part of the carve-out. That is checked, not assumed:
// a pattern has to survive half a second before the memory is ever scanned.
bool flipMemory() {
    if(fFlipReady>=2) return fFlipReady==2;
    if(!fFlipReady){
        uint64_t phys,mc,size;
        if(!carveOut(&phys,&mc,&size)) return false;                        // PhxBringup not up yet, ask again
        fFlipReady=3;
        WJBus io=bus();
        fFlipLayout=wj::layout(phys,mc,size,io.rd(wj::FbBase),io.rd(wj::FbTop),io.rd(wj::FbOffset));
        setProperty("WJFlipLayout",fFlipLayout,32);
        if(fFlipLayout!=wj::LOk){PFBLOG("WJ flip: carve-out layout not proven (%u)",fFlipLayout);return false;}
        IODeviceMemory *dm=IODeviceMemory::withRange(phys+kFlipOff,kFlipBytes);
        if(dm){fFlipMap=dm->map(kIOMapWriteCombineCache);dm->release();}
        if(!fFlipMap||fFlipMap->getLength()<kFlipBytes){PFBLOG("WJ flip: the surfaces would not map");return false;}
        fFlipMc=mc+kFlipOff;
        uint8_t *p=flipKva(0);
        for(uint64_t at=0;at<kFlipBytes;at+=4096){
            const uint64_t v=uint64_t(canary(at))<<32|canary(at);
            __builtin_nontemporal_store(v,(uint64_t *)(p+at));
        }
        __asm__ __volatile__("sfence" ::: "memory");
        fFlipSince=mach_absolute_time(); fFlipReady=1;
        return false;
    }
    uint64_t ns; absolutetime_to_nanoseconds(mach_absolute_time()-fFlipSince,&ns);
    if(ns<500000000ull) return false;
    uint32_t bad=0;
    for(uint64_t at=0;at<kFlipBytes;at+=4096){
        const uint8_t *q=flipKva(0)+at;
        __asm__ __volatile__("clflush %0" :: "m"(*q));                      // the view is write-back: look at DRAM
        __asm__ __volatile__("mfence" ::: "memory");
        const uint64_t v=*(const volatile uint64_t *)q;
        bad+=v!=(uint64_t(canary(at))<<32|canary(at));
    }
    fFlipReady=bad?3:2;
    PFBLOG("WJ flip: surfaces at VRAM 0x%llx, %u of %llu pages changed by someone else%s",kFlipOff,bad,kFlipBytes/4096,bad?": not used":"");
    setProperty("WJFlipMemory",fFlipReady,32);
    return fFlipReady==2;
}
bool flipAwake() const { return fMmio && fXLock && !fStopping && fOnline && !fBlDark && !gWsAsleep && !fLidClosed; }
// where HUBP0 points when nothing is flipped
uint64_t stockAddress(WJBus &io) const { return fXCur>=0?fXMc:(fXSaveN?savedAddress():wj::address(io.rd(wj::AddrHi),io.rd(wj::AddrLo))); }
uint64_t savedAddress() const {
    uint32_t hi=0,lo=0;
    for(unsigned i=0;i<fXSaveN;i++){ if(fXSave[i].reg==kAddrHi) hi=fXSave[i].val; if(fXSave[i].reg==kAddr) lo=fXSave[i].val; }
    return wj::address(hi,lo);
}
uint8_t *surfaceKva(int i) {
    if(i>=0) return flipKva(i);
    if(fXCur>=0) return fXMap?(uint8_t *)fXMap->getVirtualAddress():nullptr;
    IOMemoryMap *m=gAlias?aliasMap():nullptr;
    return (uint8_t *)(m?m:fSurfMap)->getVirtualAddress();
}
// Before native registers are saved for the scaler: the address a flip left there is not the native one.
void flipFixSave() {
    if(fXCur>=0||!fPresent.home||fPresent.direct()<0) return;
    for(unsigned i=0;i<fXSaveN;i++){
        if(fXSave[i].reg==kAddrHi) fXSave[i].val=uint32_t(fPresent.home>>32);
        if(fXSave[i].reg==kAddr) fXSave[i].val=uint32_t(fPresent.home);
    }
}
void copySurface(uint8_t *to,const uint8_t *from) {
    // same rows on both sides: every surface here is scanned with the pitch of the current mode
    const uint64_t n=uint64_t(curRow())*curH()/8;
    const volatile uint64_t *s=(const volatile uint64_t *)from; uint64_t *d=(uint64_t *)to;
    for(uint64_t i=0;i<n;i++) __builtin_nontemporal_store((uint64_t)s[i],&d[i]);
    __asm__ __volatile__("sfence" ::: "memory");
}
void flipState() {
    setProperty("WJFlipState",fPresent.state,32); setProperty("WJFlipWhy",fPresent.why,32);
}
// ---- the display pipe's side (nvrm-accel.cpp) -------------------------------------------------------------------
// 0 = no flip, copy as always; 1 = copy into *kva and call flipEnd; 2 = the frame is not wanted now;
// 3 = no flip, and the stock surface may have moved: ask for it again
int flipBegin(uint32_t w,uint32_t h,void **kva,uint32_t *pitch,int *slot,uint32_t *gen) {
    if(fPipeTest) return 2;
    if(fHead) return 0;
    if((!fFlipOn&&fPresent.direct()<0)||!flipAwake()||w!=curW()||h!=curH()){OSIncrementAtomic(&fDirect);return fFlipGate?3:0;}
    IOLockLock(fXLock);
    int rc=3;
    // A fault leaves the last complete frame on the panel. Move back to the stock surface before the next one is copied.
    if(fPresent.state==wj::PFault&&fPresent.direct()>=0) (void)flipHomeLocked(wj::PAsked);
    if(fPresent.state==wj::POff&&fFlipOn){
        if(fFlipSkip) --fFlipSkip;
        else {
            fFlipSkip=30;
            WJBus io=bus();
            if(flipMemory()){
                const uint64_t b[3]={fFlipMc,fFlipMc+kXBytes,fFlipMc+2*kXBytes};
                if(!fPresent.arm(io,stockAddress(io),b,curW(),curH())){
                    const wj::Reg k[6]={wj::FlipCtl,wj::SurfCtl,wj::SurfVmid,wj::Hubp,wj::Input,wj::ViewSize};
                    for(int i=0;i<6;i++) fFlipRaw[i]=io.rd(k[i]);
                }
                flipState();
            }
        }
    }
    if(fPresent.state==wj::PArmed){
        const int i=fPresent.freeBuffer();
        *kva=flipKva(i); *pitch=curRow(); *slot=i; *gen=fFlipGen; rc=1;
    } else OSIncrementAtomic(&fDirect);
    IOLockUnlock(fXLock);
    return rc;
}
bool flipEnd(int slot,uint32_t gen) {
    if(!fXLock) return false;
    IOLockLock(fXLock);
    bool ok=false;
    if(gen!=fFlipGen||fPipeTest||fStopping) fFlipStale++;
    else {
        WJBus io=bus();
        ok=fPresent.commit(io,slot);
        if(!ok){
            // The frame must not get lost: it may be the last one before the desktop goes idle.
            fFlipDropped++;
            (void)flipHomeLocked(wj::PNotLatched,slot);
        }
    }
    IOLockUnlock(fXLock);
    return ok;
}
// Has the last flip reached the panel? Never waits: a busy lock counts as "not yet".
bool flipDone() {
    if(!fXLock||!IOLockTryLock(fXLock)) return false;
    WJBus io=bus();
    const auto r=fPresent.poll(io);
    if(r==wj::Presenter::Failed && fPresent.state==wj::PFault) flipState();
    IOLockUnlock(fXLock);
    return r!=wj::Presenter::Waiting;
}
// ---- leaving --------------------------------------------------------------------------------------------------------
// fXLock held. The picture is brought back to the stock surface first, so the panel does not jump to an old frame.
bool flipHomeLocked(uint32_t why,int newest=wj::Presenter::None) {
    if(!fMmio||(newest<0&&fPresent.state==wj::POff&&fPresent.front==wj::Presenter::Home&&fPresent.pend==wj::Presenter::None)) return true;
    WJBus io=bus();
    const int from=newest>=0?newest:fPresent.direct();
    if(from>=0) if(uint8_t *to=surfaceKva(wj::Presenter::Home)) copySurface(to,flipKva(from));
    bool ok=fPresent.goHome(io,why);
    if(!ok&&fXCur>=0){xProgram(fXCur);fPresent.forget(why);ok=true;}       // the scaler's own path, under the OTG lock
    fFlipSkip=30; fFlipGen++;
    flipState();
    return ok;
}
void flipHome(uint32_t why){ if(!fXLock||fHead) return; IOLockLock(fXLock); (void)flipHomeLocked(why); IOLockUnlock(fXLock); }
static constexpr unsigned kLeaseSec=120;
static void leaseEnd(thread_call_param_t p,thread_call_param_t) {
    auto *fb=static_cast<PhxAMDFB *>(p);
    if(fb->fStopping) return;
    if(fb->fArmed&&!fb->fMenu) fb->fCadWant=60;
    if(!fb->fFlipOn) return;
    fb->fFlipOn=false; fb->flipHome(wj::PAsked);
    PFBLOG("WJ: lease over, stock surface and stock cadence");
}
volatile int fCadWant=-1;           // taken over by the next tick, so that only the tick changes the cadence
void leaseRenew(){uint64_t d=0;clock_interval_to_deadline(kLeaseSec,kSecondScale,&d);thread_call_enter_delayed(fLeaseCall,d);}
int cadenceNow() const { return !fPace?0:fMenu?(fAsk60?60:120):120/int(fCad.div); }
int cadenceCommand(int v) {          // 120, 60, or 0 = automatic
    if(!fPace||fMenu||fHead||!fLeaseCall) return ENOTSUP;
    if(v!=0&&v!=60&&v!=120) return EINVAL;
    fCadWant=v;
    if(fArmed) leaseRenew();
    return 0;
}
int flipCommand(int v) {
    if(!fFlipGate||fHead||!fXLock) return ENOTSUP;
    if(v==2) return pipeTest();
    if(v!=0&&v!=1) return EINVAL;
    if(!v){if(!fArmed) thread_call_cancel(fLeaseCall);fFlipOn=false;flipHome(wj::PAsked);return 0;}
    IOLockLock(fXLock);
    const bool fault=fPresent.state==wj::PFault;                            // one fault ends flips until the next boot
    IOLockUnlock(fXLock);
    if(fault) return EIO;
    leaseRenew();
    fFlipSkip=0; fFlipOn=true;
    return 0;
}
// ---- proof of what the pipe can do without WindowServer: 240 flips between two pictures that differ in 32x32 pixels ----
uint32_t fPipeFlips=0,fPipeFrames=0;
int pipeTest() {
    if(!fFlipOn||!flipAwake()) return EBUSY;
    int rc=EIO;
    IOLockLock(fXLock);
    if(fPresent.state==wj::PArmed&&!fPipeTest){
        fPipeTest=true; fFlipGen++;            // a frame being copied right now is not shown afterwards
        WJBus io=bus();
        for(int n=0;n<40&&fPresent.poll(io)==wj::Presenter::Waiting;n++) IOSleep(1);
        const int a=fPresent.freeBuffer(), shown=fPresent.front;
        int b=wj::Presenter::None;
        for(int i=0;i<3;i++) if(i!=a&&i!=shown) b=i;
        if(fPresent.state==wj::PArmed&&a>=0&&b>=0){
            const uint8_t *src=surfaceKva(shown);
            copySurface(flipKva(a),src); copySurface(flipKva(b),src);
            for(unsigned y=curH()-32;y<curH();y++) for(unsigned x=curW()-32;x<curW();x++)
                __builtin_nontemporal_store((int)(((volatile uint32_t *)flipKva(a))[uint64_t(y)*curW()+x]^0x00404040u),(int *)&((uint32_t *)flipKva(a))[uint64_t(y)*curW()+x]);
            __asm__ __volatile__("sfence" ::: "memory");
            const uint32_t f0=io.rd(wj::Frame); const uint64_t l0=fPresent.latched, t0=io.ns();
            int next=a; unsigned sent=0;
            while(sent<240&&io.ns()-t0<5000000000ull&&fPresent.state==wj::PArmed){
                if(fPresent.poll(io)==wj::Presenter::Waiting){IOSleep(1);continue;}
                if(!fPresent.commit(io,next)) break;
                next=next==a?b:a; sent++;
                IOSleep(1);
            }
            for(int n=0;n<40&&fPresent.poll(io)==wj::Presenter::Waiting;n++) IOSleep(1);
            fPipeFlips=uint32_t(fPresent.latched-l0); fPipeFrames=(io.rd(wj::Frame)-f0)&wj::CountMask;
            // 240 is even: the unmarked picture is on the panel
            rc=fPresent.state==wj::PArmed&&sent==240?0:EIO;
        }
        fPipeTest=false; flipState();
    } else rc=EBUSY;
    IOLockUnlock(fXLock);
    return rc;
}
// ---- the recorder ------------------------------------------------------------------------------------------------------
wj::Scan fScan{};
wj::ScanRecord *fScanLog=nullptr;
thread_call_t fScanCall=nullptr;
IOLock *fScanLock=nullptr;
static void scanTick(thread_call_param_t p,thread_call_param_t) {
    auto *fb=static_cast<PhxAMDFB *>(p);
    IOLockLock(fb->fScanLock);
    bool more=false;
    if(fb->fScan.on){
        WJBus io=fb->bus();
        if(fb->fStopping||fb->fBlDark) fb->fScan.finish(io,wj::SAsked);
        else more=fb->fScan.sample(io,fb->fScanLog,(uint32_t)fb->fDirect,fb->fPresent.submitted,fb->fPresent.latched);
    }
    if(more){uint64_t d=0;clock_interval_to_deadline(3500,kMicrosecondScale,&d);thread_call_enter_delayed(fb->fScanCall,d);}
    IOLockUnlock(fb->fScanLock);
}
int scanCommand(int seconds) {
    if(!fScanLock||!fScanCall||!fScanLog||fStopping) return ENOTSUP;
    if(seconds<0||seconds>20) return EINVAL;
    int rc=0;
    IOLockLock(fScanLock);
    WJBus io=bus();
    if(!seconds) fScan.finish(io,wj::SAsked);
    else if(fScan.on) rc=EBUSY;
    else if(!flipAwake()) rc=EBUSY;
    else if(!fScan.begin(io,wj::ScanMax,uint64_t(seconds)*1000000000ull)) rc=EIO;
    else {uint64_t d=0;clock_interval_to_deadline(20,kMillisecondScale,&d);thread_call_enter_delayed(fScanCall,d);}
    IOLockUnlock(fScanLock);
    return rc;
}
int scanRead(struct sysctl_req *req) {
    if(!fScanLock||!fScanLog) return ENOTSUP;
    IOLockLock(fScanLock);
    int rc=fScan.on?EBUSY:0;
    if(!rc) rc=SYSCTL_OUT(req,&fScan.head,sizeof fScan.head);
    if(!rc&&fScan.head.count) rc=SYSCTL_OUT(req,fScanLog,fScan.head.count*sizeof(wj::ScanRecord));
    IOLockUnlock(fScanLock);
    return rc;
}
// ---- one snapshot of every counter, so that no two layers are read at different times ---------------------------------
struct Stats { uint32_t version,bytes; uint64_t ns; uint32_t frame,line,total,odm,hubp,buffer; uint64_t vbl,seq,submitted,latched,gap[4],late,faults,early;
               uint32_t state,why,dropped,stale,tickSkips,tickBlind,direct,pipeFlips,pipeFrames,flipOn,scale,milliHz,raw[6];
               uint32_t tickHz,tickAuto,raises,drops; };
static_assert(sizeof(Stats)==216,"ABI");
int statsRead(struct sysctl_req *req) {
    if(!fMmio||!fXLock) return ENOTSUP;
    Stats s{}; WJBus io=bus();
    IOLockLock(fXLock);
    if(fPresent.state==wj::PArmed&&!fPipeTest) (void)fPresent.poll(io);     // an idle desktop: nobody asked since the last flip
    s.early=(uint64_t)gWJEarly; s.version=2; s.tickHz=uint32_t(cadenceNow()); s.tickAuto=fCad.automatic; s.raises=fCad.raises; s.drops=fCad.drops; s.bytes=sizeof s; s.ns=io.ns(); s.frame=io.rd(wj::Frame); s.line=io.rd(wj::Position)&0x7fff;
    s.total=(io.rd(wj::Last)>>16)&0x7fff; s.odm=io.rd(wj::Input); s.hubp=io.rd(wj::Hubp); s.buffer=io.rd(wj::Buffer);
    s.vbl=(uint64_t)gVblN; s.seq=gPhxVblSeq[0]; s.submitted=fPresent.submitted; s.latched=fPresent.latched;
    for(int i=0;i<4;i++) s.gap[i]=fPresent.gap[i];
    s.late=fPresent.late; s.faults=fPresent.faults; s.state=fPresent.state; s.why=fPresent.why;
    s.dropped=fFlipDropped; s.stale=fFlipStale; s.tickSkips=fTickSkips; s.tickBlind=fTickBlind; s.direct=(uint32_t)fDirect;
    s.pipeFlips=fPipeFlips; s.pipeFrames=fPipeFrames; s.flipOn=fFlipOn; s.scale=uint32_t(fXCur+1); s.milliHz=fRefreshMilliHz;
    for(int i=0;i<6;i++) s.raw[i]=fFlipRaw[i];
    IOLockUnlock(fXLock);
    return SYSCTL_OUT(req,&s,sizeof s);
}
void labRelease() {
    if(fLeaseCall){
        thread_call_cancel(fLeaseCall);
        while(!thread_call_free(fLeaseCall)){thread_call_cancel(fLeaseCall);IOSleep(5);}
        fLeaseCall=nullptr;
    }
    if(fScanCall){
        thread_call_cancel(fScanCall);
        while(!thread_call_free(fScanCall)){thread_call_cancel(fScanCall);IOSleep(5);}
        fScanCall=nullptr;
    }
    if(fScanLock&&fMmio){IOLockLock(fScanLock);WJBus io=bus();fScan.finish(io,wj::SAsked);IOLockUnlock(fScanLock);}
    if(fScanLog){IOFree(fScanLog,wj::ScanMax*sizeof(wj::ScanRecord));fScanLog=nullptr;}
    if(fScanLock){IOLockFree(fScanLock);fScanLock=nullptr;}
}
void labPrepare(bool flips) {          // only reached on the exact machine, with an exact boot argument
    fLeaseCall=thread_call_allocate(leaseEnd,this);
    fFlipGate=flips&&fXLock&&fXModes&&!fBeside&&fLeaseCall;
    fScanLock=IOLockAlloc(); fScanCall=thread_call_allocate(scanTick,this);
    fScanLog=(wj::ScanRecord *)IOMalloc(wj::ScanMax*sizeof(wj::ScanRecord));
    if(fScanLog) bzero(fScanLog,wj::ScanMax*sizeof(wj::ScanRecord));
    setProperty("WJFlipGate",fFlipGate);
}
int flipIsOn() const { return fFlipOn; }
// The tick follows the scan-out itself: TickLine of the next frame, from where the scan is now. Free-running at the
// panel's average rate it drifted through the frame, and a tick just before the latch made WindowServer wait another
// whole refresh for a flip that was a few lines away. Read-only; an unusable position falls back to the plain timer.
uint64_t tickFromScan(uint64_t &missed) {
    if(!fMmio||fHead) return 0;
    WJBus io=bus();
    const uint32_t total=(io.rd(wj::Last)>>16)&0x7fff, line=io.rd(wj::Position)&0x7fff;
    bool skipped=false;
    const uint64_t ns=wj::toNextTick(line,total,scanMilliHz(),skipped,fTickLine,tickEvery());
    if(!ns) fTickBlind++;
    if(skipped){fTickSkips++;missed=1;}
    return ns;
}
