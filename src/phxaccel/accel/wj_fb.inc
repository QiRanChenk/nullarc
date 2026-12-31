// Included inside PhxAMDFB. The catalogue is frozen before IOFramebuffer::start.
// Existing display identity/overrides, scaled surfaces, DDC and external heads are retained.
struct WJBus {
    volatile uint32_t *bar;
    uint32_t rd(wj::Reg r){return bar[uint32_t(r)];}
    void wr(wj::Reg r,uint32_t v){            // the flip address and the CRC engine; the panel's timing only inside a rate switch
#if defined(WJ_RATES)
        if(open&&wj::writable(r,v)){bar[uint32_t(r)]=v;return;}
#endif
        if(r==wj::AddrHi||r==wj::AddrLo||(r>=wj::CrcCtl&&r<=wj::CrcBY)) bar[uint32_t(r)]=v;
    }
    bool open=false;
    void us(unsigned n){IODelay(n);}
    bool mask(){uint64_t f;__asm__ __volatile__("pushfq; popq %0; cli":"=r"(f)::"memory");return (f&0x200)!=0;}
    void unmask(bool was){if(was) __asm__ __volatile__("sti":::"memory");}
    void ms(unsigned n){IOSleep(n);}
    uint64_t ns(){uint64_t n=0;absolutetime_to_nanoseconds(mach_absolute_time(),&n);return n;}
};
bool fPace=false;
bool fMenu=false;                   // 60 and 120 Hz are listed: from the start of the framebuffer to its end, or not at all
bool fAsk60=false;                  // macOS is in a 60 Hz mode. The desktop then runs at 60; the panel follows (fLow) when it may
bool fArmed=false;                  // one-boot arming: everything switched on by command runs on the lease
wj::Cadence fCad{};
uint32_t fTickLine=wj::TickLine; SInt64 fCadSeen=0;
uint32_t fMeasured=0;               // OTG0 at the firmware's timing, mHz
bool fLow=false;                    // OTG0 scans at 60 Hz
WJBus bus() const {return {(volatile uint32_t *)fMmio->getVirtualAddress()};}
bool labMode(IODisplayModeID id,wj::Mode &m) const { return !fHead && fMenu && wj::mode(uint32_t(id),fXModes,true,m); }
unsigned labLowBit() const { return fMenu && __atomic_load_n(&fAsk60,__ATOMIC_ACQUIRE) ? wj::Alt : 0; }
// Scans per desktop tick. A 60 Hz mode on a panel at 120 is what build 49 always is: every second scan.
unsigned tickEvery() const { return !fMenu ? fCad.div : __atomic_load_n(&fAsk60,__ATOMIC_ACQUIRE)&&!__atomic_load_n(&fLow,__ATOMIC_ACQUIRE) ? 2u : 1u; }
uint32_t scanMilliHz() const { return __atomic_load_n(&fLow,__ATOMIC_ACQUIRE)?fMeasured/2:fMeasured; }
void tickPeriod(uint64_t period){
    __atomic_store_n(&fFrameNs,period,__ATOMIC_RELEASE);
    if(fVblRun){uint64_t abs=0;nanoseconds_to_absolutetime(period,&abs);__atomic_store_n(&gPhxFrameAbs[0],abs,__ATOMIC_RELEASE);}
}
#if defined(WJ_RATES)
// The registered rate and the desktop's tick are the mode's; WJScanMilliHz is what the panel really does.
void rateTold(){
    fRefreshMilliHz=fAsk60?wj::Slow.real:wj::Fast.real; fHTotal=wj::HT; fVTotal=wj::VT;
    fCad.manual(wj::Cadence::Full); tickPeriod(1000000000000ull/scanMilliHz()*tickEvery());
    setProperty("WJScanMilliHz",fLow?wj::Slow.real:wj::Fast.real,32); setProperty("WJTickHz",fAsk60?60u:120u,32); setProperty("WJTickAuto",false);
    setProperty("WJTimerMilliHz",scanMilliHz()/tickEvery(),32); setProperty("WJEffectiveDivisor",tickEvery(),32);
    publishMode();
}
#endif
// Tick spacing only. The mode table, the pixel clock macOS is told and the scan stay as they are.
void cadenceApply(){
    tickPeriod(1000000000000ull/fMeasured*fCad.div);
    setProperty("WJTickHz",120u/fCad.div,32); setProperty("WJTickAuto",fCad.automatic);
    setProperty("WJTimerMilliHz",fMeasured/fCad.div,32); setProperty("WJEffectiveDivisor",fCad.div,32);
}
// After measureRefresh has set the stock table (phxvbldiv). A short measurement a little off 60 must not cost modes.
void cadenceStart(){
    if(!fPace) return;
    if(wj::unspecifiedRate(fRefreshMilliHz)) fRefreshMilliHz=60000;
    else {PFBLOG("WJ: the mode table is not at 60 (%u mHz, phxvbldiv missing?), cadence control off",fRefreshMilliHz);fPace=false;setProperty("WJPace",false);
#if defined(WJ_RATES)
        if(fRateGate){fRateGate=false;fBoot=wj::BNone;(void)ratesWrite("");}      // nothing was offered: nothing to hold against this boot
#endif
        return;}
    setProperty("WJScanMilliHz",120000u,32);        // what the panel does, for the link timing AGDC reports
    cadenceApply();
#if defined(WJ_RATES)
    if(fRateGate){ fMenu=true; labEvent(EvListed,WNone,modeNow(),modeNow()); rateTold(); labState(); labSchedule(); }
#endif
}
void cadenceTick(uint64_t now,SInt64 submitted){
    const SInt64 n=submitted-fCadSeen; fCadSeen=submitted;
    const uint32_t was=fCad.div;
    if(!fMenu&&fCad.tick(n>0?uint32_t(n):0u,now)!=was) cadenceApply();
}
void labSetup(){
    if(fHead || !fPCI || !fMmio || !fMmio->getVirtualAddress()) return;
    auto flags=wj::options([](const char *k,char *p,unsigned n){return PE_parse_boot_argn(k,p,int(n));});
    if(takeLabArming()==1){flags=wj::Flags{true,false,0u,true,false};
        fArmed=true;setProperty("WJArmedOnce",true);}
    const uint32_t id=(uint32_t(fPCI->configRead16(kIOPCIConfigDeviceID))<<16)|fPCI->configRead16(kIOPCIConfigVendorID);
    const uint32_t sub=(uint32_t(fPCI->configRead16(kIOPCIConfigSubSystemID))<<16)|fPCI->configRead16(kIOPCIConfigSubSystemVendorID);
    const bool here=wj::target(id,sub,fPCI->configRead8(kIOPCIConfigRevisionID),fWidth,fHeight,fRowBytes);
    flags.panel=0;
#if defined(WJ_RATES)
    // 60 and 120 Hz are offered on this one machine unless switched off or the last boot that offered them did not come up well.
    char no[8]; const bool asked=flags.pace;
    if(here&&fXLock&&fXModes&&fBacklight&&!fBeside&&!PE_parse_boot_argn("-phxratesoff",no,sizeof no)) flags.panel=ratesAllowed();
    if(flags.panel) flags.pace=true;
#endif
    if(!flags.pace&&!flags.burst&&!flags.panel&&!flags.flip) return;
    if(!here) {
        PFBLOG("WJ: PCI or boot surface mismatch, legacy only");return;
    }
    labPrepare(flags.flip);                    // the recorder works even if a check below refuses the rest
    WJBus io=bus();
    const bool based=wj::base(io);
    if(based) fMeasured=wj::calibrate(io);
#if defined(WJ_RATES)
    if(flags.panel){
        fRateGate=based&&fMeasured&&(fLabCall=thread_call_allocate(labWatch,this));
        if(!fRateGate){ fBoot=wj::BNone; (void)ratesWrite(""); flags.pace=asked; }       // nothing offered, nothing to hold against this boot
    }
    setProperty("WJRateGate",fRateGate);
#endif
    if(!based){PFBLOG("WJ: native timing not validated, legacy only");return;}
    __atomic_store_n(&gWJBurst,flags.burst,__ATOMIC_RELEASE);
    setProperty("WJBurstEnabled",flags.burst);
    if(!flags.pace) return;
    setProperty("WJNativeMeasuredMilliHz",fMeasured,32);
    if(!fMeasured){PFBLOG("WJ: long sample invalid, keeping original divisor");return;}
    fPace=true;
    fTickLine=wj::tickLine(io.rd(wj::VStartup));
    setProperty("WJTickLine",fTickLine,32);
    if(flags.autoCadence) fCad.start();
    setProperty("WJPace",fPace);
    PFBLOG("WJ: measured %u mHz, tick control %d, contiguous %d",fMeasured,fPace,flags.burst);
}
#if defined(WJ_RATES)
// ---- 60 and 120 Hz as display modes ---------------------------------------------------------------------------------------
// The list never changes while the system runs. macOS remembers one scaling per list, and picked another scaling and 60 Hz by
// itself every time the list appeared or went away (A, 2026-12-31). So a 60 Hz mode is always accepted: the desktop runs at 60 at
// once, and the panel goes to 60 when all of this holds: the boot has proved itself, the panel is lit and alone, nothing failed in
// this boot, the link checks out, and the session has begun (command 11): every start is at 120 Hz, and a 60 Hz mode that macOS
// brings back by itself does not reach the panel. So a restart always leads out of a picture that only a person can see is wrong.
// Nobody is asked to confirm (the owner's decision, 2026-12-31); what the hardware can tell is checked before the light comes on
// and every second after.
// Whenever that ends, the panel alone goes back to 120 Hz, dark in between, and macOS notices nothing.
wj::RateSwitch fRate{};
thread_call_t fLabCall=nullptr;
bool fRateGate=false;
wj::BootState fBoot=wj::BNone; bool fHealthy=false; unsigned fWell=0;
bool fBegun=false;                  // the session's program has set the starting rate; from here on 60 Hz is somebody's choice
uint64_t fTryAt=0; unsigned fTries=0; bool fHold=false;
unsigned fDark=0;                   // seconds of light still to wait: edpctl may be training the link
uint32_t fLastFrame=0;
volatile bool fRateBusy=false; volatile int fBlPend=-1;
static constexpr unsigned kRelitWait=8, kWell=60, kTries=5;
static constexpr uint64_t kSec=1000000000ull;
WJBus rateBus() const { WJBus b=bus(); b.open=true; return b; }
// What happened, readable in the registry long after the kernel's message buffer has wrapped. WJEvent0..15 (WJEvents counts them):
// milliseconds since boot << 32 | kind << 28 | why << 24 | mode before << 12 | mode after
enum Event : uint32_t { EvAsked=1, EvRefused, EvBack, EvListed, EvPanel60 };
enum Why : uint32_t { WNone, WUnused, WCounterUnreadable, WScanStill, WUnderflow, WTimingChanged, WLink, WDisplayOff, WCommand, WSwitchFailed, WAsked };
volatile SInt32 fEvents=0; Why fWhy=WNone;      // why the panel left 60 Hz last
unsigned modeNow() const { return unsigned(fXCur>=0?xModeID(fXCur):fModeID)|labLowBit(); }
void labEvent(Event kind,Why why,unsigned from,unsigned to){
    static const char *const key[16]={"WJEvent0","WJEvent1","WJEvent2","WJEvent3","WJEvent4","WJEvent5","WJEvent6","WJEvent7",
        "WJEvent8","WJEvent9","WJEvent10","WJEvent11","WJEvent12","WJEvent13","WJEvent14","WJEvent15"};
    const SInt32 n=OSIncrementAtomic(&fEvents);
    uint64_t ns=0; absolutetime_to_nanoseconds(mach_absolute_time(),&ns);
    setProperty(key[n&15],(ns/1000000)<<32|uint64_t(kind)<<28|uint64_t(why)<<24|uint64_t(from&0xfff)<<12|(to&0xfff),64);
    setProperty("WJEvents",uint32_t(n+1),32);
}
bool ratesAllowed(){
    char v[16]={}; const int n=ratesRead(v,sizeof v);
    wj::BootState was=n<0?wj::BOther:wj::bootState(v,unsigned(n));
    const wj::BootPlan plan=wj::bootPlan(was);
    fBoot=plan.next;
    // The mark has to be in NVRAM before anything is offered; without it a failed start would go unnoticed.
    const bool noted=plan.next==was||ratesWrite(wj::bootWord(plan.next));
    setProperty("WJRateBoot",uint32_t(was),32); setProperty("WJRateBootNow",uint32_t(fBoot),32);
    PFBLOG("rate: NVRAM phx-rates was \"%s\", 60 and 120 Hz %s",wj::bootWord(was),plan.offer&&noted?"offered":"not offered in this boot");
    return plan.offer&&noted;
}
// At 60 Hz: what is wrong, if anything. A check that had to wait for the lock runs right after the switch, within the very frame
// whose number the switch stored; the same number alone therefore proves nothing. The scan has to stand still for 50 ms.
Why labWrong(WJBus &io,WJBus &w){
    const uint32_t now=io.rd(wj::Frame);
    if(now>wj::CountMask) return WCounterUnreadable;
    if(now==fLastFrame&&!wj::RateSwitch::frames(io,1)) return WScanStill;
    fLastFrame=io.rd(wj::Frame);
    if(!wj::RateSwitch::clean(io)) return WUnderflow;
    if(!fRate.live(io)) return WTimingChanged;
    return fRate.sink(w)?WNone:WLink;
}
void labState(){
    setProperty("WJRateResult",uint32_t(fRate.last),32); setProperty("WJRateStep",uint32_t(fRate.failedAt),32);
    setProperty("WJRateMilliHz",fRate.rate,32); setProperty("WJRateM",fRate.m,32); setProperty("WJRateLink",fRate.setting,32);
    setProperty("WJRateDarkUs",fRate.darkUs,32); setProperty("WJRateLocked",fRate.locked); setProperty("WJRateWhy",uint32_t(fWhy),32);
    setProperty("WJRateLow",fLow); setProperty("WJRateAsked",fAsk60); setProperty("WJRateBegun",fBegun);
    setProperty("WJRateWait",fDark!=0); setProperty("WJRateReady",fHealthy); setProperty("WJMenu",fMenu);
}
bool labAwake() const {
    return fRateGate && !fStopping && fOnline && !fBlDark && !gWsAsleep && !fLidClosed && !extOnline() && fMmio && fVblRun && fVblTimer;
}
void labSchedule(unsigned ms=1000){ uint64_t d=0;clock_interval_to_deadline(ms,kMillisecondScale,&d);thread_call_enter_delayed(fLabCall,d); }
// A brightness that arrives while the panel is dark on purpose waits (backlightWrite).
struct Hold { PhxAMDFB *f; explicit Hold(PhxAMDFB *p):f(p){f->fBlPend=-1;f->fRateBusy=true;}
    ~Hold(){f->fRateBusy=false;const int v=__atomic_exchange_n(&f->fBlPend,-1,__ATOMIC_ACQ_REL);if(v>=0&&!f->fBlDark)f->backlightWrite(uint32_t(v));} };
void panelMoved(bool low){ __atomic_store_n(&fLow,low,__ATOMIC_RELEASE); rateTold(); }
// fXLock held. The panel to 60 Hz if it may. macOS is not told anything: it is in the 60 Hz mode already.
void labFollowLocked(){
    if(fLow||!fMenu||!fAsk60||!fBegun||fHold||fRate.locked||fDark||!fHealthy||!labAwake()) return;
    const uint64_t now=bus().ns();
    if(fTries>=kTries||now<fTryAt) return;
    WJBus io=rateBus();
    fRate.setting=0;
    if(wj::RateSwitch::isDark(io)) return;
    ++fTries; fTryAt=now+10*kSec;                                   // a refusal costs a quarter of a second under the lock
    if(!fRate.link(io)){ fRate.last=wj::RRefused; labState(); return; }
    (void)flipHomeLocked(wj::PAsked);
    wj::RateResult r;
    { Hold hold(this); r=fRate.change(io,wj::Slow); }
    if(r==wj::ROk){
        fLastFrame=bus().rd(wj::Frame); fTries=0; fWhy=WNone;
        panelMoved(true); labEvent(EvPanel60,WNone,modeNow(),modeNow());
    }else if(fRate.locked){ fWhy=WSwitchFailed; labEvent(EvBack,fWhy,modeNow(),modeNow()); }
    labState();
    PFBLOG("rate: panel to 60 Hz, result %u step %u, %u mHz, dark %u us",(unsigned)r,(unsigned)fRate.failedAt,fRate.rate,fRate.darkUs);
}
// fXLock held. The panel to 120 Hz; the mode stays. True if OTG0 is known to scan at 120 Hz afterwards.
bool labBackLocked(bool ends,Why why){
    if(!fLow) return true;
    fWhy=why;
    Hold hold(this); WJBus io=rateBus();
    const wj::RateResult r=fRate.leave(io);
    if(ends) fRate.locked=true;
    if(r!=wj::RLost&&r!=wj::RRefused) panelMoved(false);
    labEvent(EvBack,why,modeNow(),modeNow()); labState();
    PFBLOG("rate: panel back to 120 Hz for reason %u, result %u step %u",(unsigned)why,(unsigned)r,(unsigned)fRate.failedAt);
    return !fLow;
}
void labReturn(){                   // display sleep, lid, power off, unload
    if(!fRateGate||!fXLock) return;
    IOLockLock(fXLock);
    fDark=kRelitWait;
    (void)labBackLocked(false,WDisplayOff);
    IOLockUnlock(fXLock);
}
static void labWatch(thread_call_param_t p,thread_call_param_t){ static_cast<PhxAMDFB *>(p)->labTick(); }
void labTick(){
    if(fStopping||!fMenu) return;
    bool proved=false;
    IOLockLock(fXLock);
    WJBus io=bus();
    const bool lit=!wj::RateSwitch::isDark(io), awake=labAwake();
    if(!fHealthy&&lit&&awake&&wjSubmitted()>0&&++fWell>=kWell){ fHealthy=proved=true; labState(); }
    if(!lit||!awake){
        // brightness 0 for 10 s makes edpctl cut the panel's power and train the link its own way: not at 60 Hz
        const bool first=!fDark; fDark=kRelitWait;
        (void)labBackLocked(false,WDisplayOff);
        if(first) labState();
    } else if(fDark){
        if(!--fDark){ fTries=0; fTryAt=0; labState(); }
    } else if(fLow){
        WJBus w=rateBus();                  // edpctl uses the AUX channel only around a dark panel, which was dealt with above
        const Why wrong=labWrong(io,w);
        if(wrong) fRate.at(wj::SWatch,false);
        if(wrong) (void)labBackLocked(true,wrong);
    } else labFollowLocked();
    IOLockUnlock(fXLock);
    // Not under the lock: this waits for the firmware. "off", said in the meantime, stays.
    if(proved&&(fBoot==wj::BRun0||fBoot==wj::BRun1)){
        if(ratesWrite("")) fBoot=wj::BNone;
        setProperty("WJRateBootNow",uint32_t(fBoot),32);
    }
    if(!fStopping) labSchedule();
}
IOReturn labSet(const wj::Mode &m){
    if(!fMenu||!fXLock||fStopping) return kIOReturnNotReady;
    IOLockLock(fXLock);
    IOReturn rc=kIOReturnSuccess;
    if(m.scale!=fXCur) rc=setScaledLocked(m.scale,true);                    // whatever can fail without the panel fails first
    if(rc==kIOReturnSuccess&&m.hz==60){
        if(!fAsk60){ fTries=0; fTryAt=0; __atomic_store_n(&fAsk60,true,__ATOMIC_RELEASE); rateTold(); }
        fHold=false;                                                        // chosen again
        labFollowLocked();
        if(fRate.last>=wj::RDark&&fRate.locked) rc=kIOReturnIOError;
    }else if(rc==kIOReturnSuccess){
        if(fLow){
            (void)flipHomeLocked(wj::PAsked);
            wj::RateResult r;
            { Hold hold(this); WJBus io=rateBus(); r=fRate.change(io,wj::Fast); }
            if(r==wj::ROk){ fWhy=WAsked; panelMoved(false); }
            else if(r==wj::RRefused){ if(!labBackLocked(false,WTimingChanged)) rc=kIOReturnIOError; }   // 120 Hz is always granted if it can be had
            else { if(r!=wj::RLost) panelMoved(false); fWhy=WSwitchFailed; labEvent(EvBack,fWhy,modeNow(),modeNow()); if(r!=wj::RReturned) rc=kIOReturnIOError; }
            PFBLOG("rate: panel to 120 Hz, result %u step %u, %u mHz, dark %u us",(unsigned)r,(unsigned)fRate.failedAt,fRate.rate,fRate.darkUs);
        }
        if(!fLow){ __atomic_store_n(&fAsk60,false,__ATOMIC_RELEASE); fHold=false; rateTold(); }
    }
    if(rc==kIOReturnSuccess&&m.scale!=fXCur) rc=setScaledLocked(m.scale);
    labState();
    IOLockUnlock(fXLock);
    return rc;
}
// debug.phx_rates: 11 = the session has begun and its starting rate is set, 120 = the panel back to 120 Hz until a 60 Hz mode is
// chosen again. 4 = off from now on, 5 = on again with the next restart.
int labCommand(int command){
    if(!fRateGate){                                                         // not offered in this boot: only the switch for the next one
        if(command!=4&&command!=5) return ENXIO;
        return ratesWrite(command==4?"off":"")?0:EIO;
    }
    if(!fXLock||!fMmio||fStopping) return ENXIO;
    if(command!=4&&command!=5&&command!=11&&command!=120) return EINVAL;
    if((command==4||command==5)&&!ratesWrite(command==4?"off":fHealthy?"":wj::bootWord(wj::BRun0))) return EIO;
    IOLockLock(fXLock);
    int rc=0; bool soon=false;
    if(command==11){ soon=!fBegun; fBegun=true; }
    else if(command==120){ fHold=true; rc=labBackLocked(false,WCommand)?0:EIO; }
    else if(command==4){ fBoot=wj::BOff; fRate.locked=true; if(!fLow) fWhy=WCommand; rc=labBackLocked(true,WCommand)?0:EIO; }
    else if(command==5) fBoot=fHealthy?wj::BNone:wj::BRun0;
    labState();
    setProperty("WJRateBootNow",uint32_t(fBoot),32);
    IOLockUnlock(fXLock);
    if(soon&&!fStopping) labSchedule(100);
    return rc;
}
#endif
