#include "hw.h"
#include <cerrno>
#include <string>
#include <map>
#include <random>
struct TestBus {Hw *io;bool open=false;uint32_t rd(Reg r){return io->rd(r);}
    void wr(Reg r,uint32_t v){assert(r==AddrHi||r==AddrLo||(r>=CrcCtl&&r<=CrcBY)||(open&&wj::writable(r,v)));io->wr(r,v);}void us(unsigned t){io->us(t);}void ms(unsigned t){io->ms(t);}uint64_t ns(){return io->ns();}bool mask(){return io->mask();}void unmask(bool b){io->unmask(b);}};
struct RegFile {Hw *io;struct Ref{Hw*io;uint32_t k;operator uint32_t()const{return io->rd(Reg(k));}void operator=(uint32_t v){io->wr(Reg(k),v);}};Ref operator[](uint32_t k){return {io,k};}};
static Hw *gHw;
void IOSleep(unsigned n){gHw->ms(n);}
uint64_t mach_absolute_time(){return gHw->t;}
void absolutetime_to_nanoseconds(uint64_t a,uint64_t*b){*b=a;}
template<class T,class V> void ntstore(V v,T*p){*p=T(v);}
typedef unsigned char byte;
struct IOMemoryMap{std::vector<uint8_t> m;explicit IOMemoryMap(size_t n):m(n,1){}uintptr_t getVirtualAddress(){return (uintptr_t)m.data();}uint64_t getLength(){return m.size();}};
using Map=IOMemoryMap; const int kIOMapWriteCombineCache=0;
struct IODeviceMemory{uint64_t n;static IODeviceMemory*withRange(uint64_t,uint64_t n){return new IODeviceMemory{n};}IOMemoryMap*map(int){return new IOMemoryMap(n);}void release(){delete this;}};
using SInt32=int; using SInt64=int64_t;
SInt32 OSIncrementAtomic(volatile SInt32*p){const SInt32 v=*p;*p=v+1;return v;}
struct sysctl_req{std::vector<uint8_t> out;};
int SYSCTL_OUT(sysctl_req*r,const void*p,size_t n){auto*b=(const uint8_t*)p;r->out.insert(r->out.end(),b,b+n);return 0;}
static int armed=0; static int takeLabArming(){const int a=armed;armed=0;return a;}
// NVRAM "phx-rates": off unless a test says otherwise, so that everything older runs as it did
static std::string nv="off"; static bool nvDead=false; static unsigned nvWrites=0;
[[maybe_unused]] static int ratesRead(char*o,unsigned n){if(nv=="?")return -1;if(nv.size()>n)return -1;memcpy(o,nv.data(),nv.size());return int(nv.size());}
[[maybe_unused]] static bool ratesWrite(const char*w){++nvWrites;if(nvDead)return false;nv=w;return true;}
static SInt64 gSub=0; SInt64 wjSubmitted(){return gSub;}
static SInt64 gVblN,gWJEarly; static uint64_t gPhxVblSeq[1]; static int gAlias=0;
using IOLock=bool; IOLock*IOLockAlloc(){return new bool(false);} void IOLockFree(IOLock*l){delete l;}
void*IOMalloc(size_t n){return malloc(n);} void IOFree(void*p,size_t){free(p);}
bool thread_call_cancel(void*){return true;} bool thread_call_free(void*){return true;}
const int kMicrosecondScale=1000,kSecondScale=1000000000;
struct PhxRegVal;
#include "phxscale_tables.h"
#include "wj_cadence.h"
#include "wj_boot.h"
using IODisplayModeID=int;using IOItemCount=unsigned;using IOReturn=int;using IOIndex=int;
using IOFixed1616=int;using IOOptionBits=uint32_t;using IOPixelAperture=int;using UInt64=uint64_t;
using thread_call_param_t=void*;using thread_call_t=void*;
static bool gWJBurst,gWsAsleep;
static uint64_t gPhxFrameAbs[1];
static std::map<std::string,std::string> args;
bool PE_parse_boot_argn(const char*k,char*p,int n){if(!args.count(k))return false;snprintf(p,n,"%s",args[k].c_str());return true;}
struct PCI {unsigned id=0x1900; unsigned configRead16(unsigned k){return k==0?0x1002:k==2?id:k==44?0x1d05:0x137d;} unsigned configRead8(unsigned){return 0xb3;}};

enum {kIOPCIConfigVendorID=0,kIOPCIConfigDeviceID=2,kIOPCIConfigSubSystemVendorID=44,kIOPCIConfigSubSystemID=46,kIOPCIConfigRevisionID=8};
enum {kIOReturnSuccess,kIOReturnNotReady,kIOReturnIOError,kIOReturnUnsupported,kIOReturnUnsupportedMode,kIOReturnBadArgument,kIOReturnNoMemory};
enum {kDisplayModeValidFlag=1,kDisplayModeSafeFlag=2,kDisplayModeDefaultFlag=4,kDisplayModeValidForHiResFlag=8,kIOFBSystemAperture=0,kIORGBDirectPixels=1,kIOTimingIDInvalid=0,kIODigitalSignal=1,kIOSyncPositivePolarity=1,kIODetailedTimingValid=1,kIOScaleStretchToFit=1,kIOScalingInfoValid=2};
constexpr auto IO32BitDirectPixels="ARGB";
struct IODisplayModeInformation {uint32_t nominalWidth,nominalHeight,flags,maxDepthIndex;int refreshRate;};
struct IOPixelInformation {uint32_t bytesPerRow,bitsPerPixel,pixelType,componentCount,bitsPerComponent,componentMasks[4],activeWidth,activeHeight;char pixelFormat[40];};
struct IODetailedTimingInformationV2 {uint64_t pixelClock;uint32_t horizontalActive,horizontalBlanking,horizontalSyncOffset,horizontalSyncPulseWidth,verticalActive,verticalBlanking,verticalSyncOffset,verticalSyncPulseWidth,numLinks,horizontalScaled,verticalScaled;uint32_t signalConfig,horizontalSyncConfig,verticalSyncConfig,scalerFlags;uint64_t minPixelClock,maxPixelClock;};
struct IOTimingInformation {uint32_t flags,appleTimingID;struct {IODetailedTimingInformationV2 v2;} detailedInfo;};
void nanoseconds_to_absolutetime(uint64_t n,uint64_t *p){*p=n;}
bool busy=false;
void IOLockLock(bool *l){assert(!*l);*l=true;}
void IOLockUnlock(bool *l){assert(*l);*l=false;}
bool IOLockTryLock(bool *l){if(*l)return false;*l=true;return true;}
void *thread_call_allocate(void(*)(void*,void*),void*p){return p;}
unsigned scheduled=0;
void thread_call_enter_delayed(void*p,uint64_t d){assert(p&&d);++scheduled;}
const int kMillisecondScale=1000000;
void clock_interval_to_deadline(int a,int b,uint64_t*d){*d=uint64_t(a)*uint64_t(b);}
#define PFBLOG(...) (void)0
struct PhxAMDFB{
    mutable Hw sim; PCI pci,*fPCI=&pci; Map mm{16},surf{2560*1600*4},*fMmio=&mm,*fSurfMap=&surf;
    bool carveKnown=true; uint64_t carveSize=6ull<<30;
    bool fStopping=false,fBlDark=false,fLidClosed=false,fBacklight=true,fHiRes=true,fBeside=false,fOnline=true,external=false,fVblRun=true,fVblTimer=true;
    uint32_t fWidth=2560,fHeight=1600,fRowBytes=10240,fHead=0,fHTotal=0,fVTotal=0,fRefreshMilliHz=60000; uint64_t fFrameNs=16666666; int fModeID=1;
    unsigned notified=0;
    bool backlightWrite(uint32_t level){        // phxfb.cpp's, reduced to the one generator that runs on A
#if defined(WJ_RATES)
        if(fRateBusy){fBlPend=(int)level;return true;}
#endif
        sim.r[0x63d9]=(sim.r[0x63d9]&~0xffffu)|(level*0x4e20/320);return true;}
    struct {void(*proc)(void*,void*)=nullptr;void* target=nullptr;void* ref=nullptr;}fConnect;
    struct {uint32_t pixelClockKHz,width,height,hTotal,hSyncStart,hSyncEnd,vTotal,vSyncStart,vSyncEnd,syncFlags;} fCfg{};
    std::map<std::string,uint64_t> props; void setProperty(const char*k,uint64_t v,int=0){props[k]=v;} void publishMode(){} bool extOnline()const{return external;} IOMemoryMap*aliasMap(){return nullptr;}
#include "Driver.inc"
};
static bool gLock;
struct Rig {
    PhxAMDFB f; std::map<uint64_t,uint8_t*> at; uint32_t picture=1; bool full=false;
    explicit Rig(std::map<std::string,std::string> a,uint32_t odm=0){args=a;gHw=&f.sim;gLock=false;f.fXLock=&gLock;f.fXModes=true;f.sim.r[Input]=odm;f.sim.scaler=true;f.sim.r[FbBase]=0x8000;f.sim.r[FbTop]=0x817f;f.sim.r[FbOffset]=0x1000;
        for(unsigned i=0x41b0;i<0x41e0;++i)f.sim.r[i]=0;for(unsigned i=0x3aa9;i<=0x3ab0;++i)if(!f.sim.r.count(i))f.sim.r[i]=0;
        f.fConnect.proc=[](void*t,void*){++*(unsigned*)t;};f.fConnect.target=&f.notified;f.labSetup();f.cadenceStart();}
    ~Rig(){f.labRelease();delete f.fFlipMap;delete f.fXMap;assert(!gLock);}
    uint8_t *stock(){return f.fXCur>=0?(uint8_t*)f.fXMap->getVirtualAddress():(uint8_t*)f.surf.getVirtualAddress();}
    uint8_t *onPanel(){const uint64_t a=f.sim.shown;if(f.fFlipMap)for(int i=0;i<3;++i)if(a==f.fFlipMc+i*f.kXBytes)return f.flipKva(i);assert(a==(f.fXCur>=0?f.fXMc:0x8000000000ull));return stock();}
    // one WindowServer frame through the display pipe, as performTransaction does it
    int frame(){void*k=nullptr;uint32_t row=0;int slot=-1;uint32_t gen=0;const uint32_t w=f.curW(),h=f.curH();const int rc=f.flipBegin(w,h,&k,&row,&slot,&gen);if(rc==2)return 2;
        uint8_t *to=rc==1?(uint8_t*)k:f.fPresent.direct()>=0?f.flipKva(f.fPresent.direct()):stock();if(rc!=1)row=f.curRow();
        if(rc==1)assert(to!=onPanel()); const uint32_t v=++picture; assert(row==w*4); if(full)for(uint32_t i=0;i<w*h;++i)((uint32_t*)to)[i]=v^i;else for(uint32_t y:{0u,h/2,h-1}) *(uint32_t*)(to+uint64_t(y)*row)=v;
        f.sim.us(2100); if(rc==1)f.flipEnd(slot,gen); for(int i=0;i<30&&!f.flipDone();++i)f.sim.ms(1); return rc;}
    void check(){f.sim.ms(40);uint8_t*p=onPanel();for(uint32_t y:{0u,f.curH()/2,f.curH()-1})assert(*(uint32_t*)(p+uint64_t(y)*f.curRow())==picture);}
    void warm(){for(int i=0;i<400&&f.fPresent.state!=wj::PArmed;++i){frame();f.sim.ms(5);}}
};
#if defined(WJ_RATES)
#define GATE(x) (x).f.fRateGate
#else
#define GATE(x) 0
#endif
using A=std::map<std::string,std::string>;
int main(){
    for(A a:{A{},A{{"phxflip","1"}},A{{"phxflip","wujie-latched1"}},A{{"phxrates","wujie-60-12"}}}){Rig r(a);const auto w=r.f.sim.writes;assert(r.frame()==0&&r.f.flipCommand(1)==ENOTSUP&&r.f.scanCommand(1)==ENOTSUP&&r.f.sim.writes==w&&r.f.getDisplayModeCount()==3);r.check();}
    {Rig r({{"phxflip","wujie-latched"}});r.frame();r.frame();r.check();assert(r.f.sim.writes==0);}
    puts("PASS no or wrong boot argument, or not switched on: stock path, no register write");
    for(int x:{-1,0,1}){Rig r({{"phxflip","wujie-latched"}});assert(!r.f.setScaled(x));assert(!r.f.flipCommand(1));r.warm();assert(r.f.fPresent.state==wj::PArmed);
        for(int i=0;i<40;++i)assert(r.frame()==1);r.check();assert(r.f.fPresent.latched>=40);
        for(int y:{1,-1,0,-1,1,x}){assert(!r.f.setScaled(y));r.frame();r.check();r.warm();assert(r.f.fPresent.state==wj::PArmed);r.frame();r.check();}
        assert(!r.f.flipCommand(0)&&r.f.sim.shown==(x<0?0x8000000000ull:r.f.fXMc));r.check();r.frame();r.check();assert(r.f.fPresent.state==wj::POff);
        assert(!r.f.setScaled(-1)&&r.f.sim.shown+0==r.f.sim.shown);r.f.sim.ms(20);assert(r.f.sim.shown==0x8000000000ull);}
    puts("PASS flips in all three rasters, every switch between them, native address restored, off returns to the stock surface with the same picture");
    {   // a frame copied for the old raster, a foreign writer, a small carve-out, sticky underflow
        Rig r({{"phxflip","wujie-latched"}});r.f.setScaled(1);r.f.flipCommand(1);r.warm();void*k;uint32_t row,g;int s;assert(r.f.flipBegin(3840,2400,&k,&row,&s,&g)==1);r.f.setScaled(-1);assert(!r.f.flipEnd(s,g)&&r.f.fFlipStale==1);r.f.sim.ms(20);assert(r.f.sim.shown==0x8000000000ull);
        Rig q({{"phxflip","wujie-latched"}});q.f.flipCommand(1);q.frame();for(int i=0;i<40;++i)q.frame();if(q.f.fFlipReady==1){q.f.flipKva(1)[8192]^=1;}for(int i=0;i<400;++i)q.frame();assert(q.f.fFlipReady==3&&q.f.fPresent.state==wj::POff);q.check();
        Rig c({{"phxflip","wujie-latched"}});c.f.carveSize=400ull<<20;c.f.flipCommand(1);for(int i=0;i<50;++i)c.frame();assert(c.f.fFlipReady==3&&!c.f.sim.writes);c.check();
        Rig u({{"phxflip","wujie-latched"}},0x400);u.f.flipCommand(1);for(int i=0;i<400;++i)u.frame();assert(u.f.fPresent.state==wj::POff&&u.f.fPresent.why==wj::PUnderflow&&!u.f.sim.writes);assert(!u.f.scanCommand(1));}
    puts("PASS stale frame, foreign writer in the carve-out, small carve-out, sticky underflow at arm time (recorder still available)");
    for(int x:{-1,1})for(int kind=0;kind<5;++kind){Rig r({{"phxflip","wujie-latched"}});r.f.setScaled(x);r.f.flipCommand(1);r.warm();for(int i=0;i<5;++i)r.frame();r.check();
        if(kind==0)r.f.sim.stuckFlip=true;if(kind==1)r.f.sim.r[Input]|=0x400;if(kind==2)r.f.sim.r[Hubp]|=0x10000000;if(kind==3)r.f.sim.home(x<0?0x8000000000ull:r.f.fXMc);if(kind==4)r.f.sim.r[SurfVmid]=1;
        for(int i=0;i<6;++i){r.frame();if(kind==0&&i==2)r.f.sim.stuckFlip=false;}
        if(kind==4)r.f.sim.r[SurfVmid]=0;
        for(int i=0;i<3;++i)r.frame();r.check();assert(r.f.fPresent.state==wj::PFault&&r.f.flipCommand(1)==EIO&&r.f.sim.shown==(x<0?0x8000000000ull:r.f.fXMc));}
    puts("PASS five faults in two rasters: newest frame on the panel, stock path, no second try this boot");
    {   // sleep, wake, flip test
        Rig r({{"phxflip","wujie-latched"}});r.f.setScaled(1);r.f.flipCommand(1);r.warm();r.frame();assert(!r.f.flipCommand(2)&&r.f.fPipeFlips==240&&r.f.fPipeFrames>=240&&r.f.fPipeFrames<=243);r.check();
        r.f.flipHome(wj::PAsked);assert(r.f.sim.shown==r.f.fXMc);r.check();r.f.fBlDark=true;assert(r.frame()==3);r.f.fBlDark=false;r.warm();assert(r.frame()==1);r.check();
        assert(!r.f.scanCommand(1));for(int i=0;i<400&&r.f.fScan.on;++i){PhxAMDFB::scanTick(&r.f,nullptr);r.f.sim.us(3600);if(i==3){sysctl_req q;assert(r.f.scanRead(&q)==EBUSY);}}sysctl_req q;assert(!r.f.scanRead(&q)&&q.out.size()==64+40*r.f.fScan.head.count&&r.f.fScan.head.count>100);sysctl_req z;assert(!r.f.statsRead(&z)&&z.out.size()==216);}
    puts("PASS display sleep and wake, 240 flips without WindowServer, recorder and counters through their sysctl paths");
    {   armed=1;Rig r({{"phxvbldiv","2"}});assert(r.f.fPace&&r.f.fFlipGate&&!GATE(r)&&!r.f.fFlipOn&&!r.f.sim.writes&&!armed);Rig q({});assert(!q.f.fPace&&!q.f.fFlipGate&&!GATE(q));
        armed=1;Rig u(A{},0x400);assert(!u.f.fPace&&!GATE(u)&&u.f.fFlipGate);}
    puts("PASS one-boot NVRAM arming: this boot only, never the panel path, nothing written by itself, sticky underflow keeps the old cadence");
#if defined(WJ_RATES)
#include "rates.inc"
#else
    {Rig r({{"phxflip","wujie-latched"},{"phxpace","wujie120hz"},{"phxrates","wujie-60-120"}});r.f.setScaled(1);r.f.flipCommand(1);r.warm();for(int i=0;i<300;++i)r.frame();assert(!r.f.flipCommand(2));r.f.setScaled(-1);r.warm();r.frame();r.f.scanCommand(1);r.f.scanCommand(0);
        assert(r.f.getDisplayModeCount()==3&&r.f.setDisplayMode(0x104,0)!=0&&r.f.sim.total==VT);
        for(auto k:{VMin,VMax,VCtl,Trig,VTotal,Buffer,Input,AuxCtl,Arb,Go,Data,Int,Master,Hubp,Msa1,wj::DtoPhase,Stream,wj::PwmCtl})assert(!r.f.sim.written.count(k));}
    puts("PASS trial build: a full session writes no timing, trigger, underflow, AUX or MSA register, and offers no 60 Hz mode");
#endif
    {   // cadence: the table, the scan and every register stay; only the tick spacing moves
        armed=1;Rig r(A{{"phxvbldiv","2"}});r.f.sim.r[VStartup]=13;auto&f=r.f;assert(f.fPace&&f.cadenceNow()==60&&f.fRefreshMilliHz==60000&&f.fFrameNs>16600000&&f.props["WJScanMilliHz"]==120000);
        auto table=[&]{std::vector<uint64_t> t;int ids[6]={};t.push_back(f.getDisplayModeCount());f.getDisplayModes(ids);for(int i=0;i<3;++i){IODisplayModeInformation m{};f.getInformationForDisplayMode(ids[i],&m);IOTimingInformation q{};f.getTimingInfoForDisplayMode(ids[i],&q);t.insert(t.end(),{uint64_t(ids[i]),m.nominalWidth,m.nominalHeight,m.flags,uint64_t(m.refreshRate),q.flags});}return t;};
        const auto t0=table();const auto w=f.sim.writes;assert(t0[0]==3&&t0[5]==(60u<<16)&&t0[6]==0&&t0[11]==(60u<<16)&&t0[17]==(60u<<16));
        {Rig stock(A{{"phxvbldiv","2"}});int ids[6]={};stock.f.getDisplayModes(ids);for(int i=0;i<3;++i){IODisplayModeInformation m{};stock.f.getInformationForDisplayMode(ids[i],&m);assert(m.flags==t0[4+6*i]&&uint64_t(m.refreshRate)==t0[5+6*i]);}gHw=&f.sim;}
        for(int v:{120,60,0,120}){assert(!f.cadenceCommand(v));const int want=__atomic_exchange_n(&f.fCadWant,-1,__ATOMIC_ACQ_REL);assert(want==v);if(want)f.fCad.manual(120u/want);else f.fCad.start();f.cadenceApply();assert(f.cadenceNow()==(v==120?120:60)&&f.fCad.automatic==(v==0)&&table()==t0&&f.sim.writes==w);}
        assert(f.fFrameNs<8400000&&f.cadenceCommand(90)==EINVAL);PhxAMDFB::leaseEnd(&f,nullptr);assert(f.fCadWant==60);
        for(uint32_t bad:{62193u,57486u,62600u,120000u}){args=A{{"phxpace","wujie120hz"}};PhxAMDFB*g=new PhxAMDFB;gHw=&g->sim;g->fXLock=&gLock;g->sim.r[Input]=0;g->labSetup();g->fRefreshMilliHz=bad;g->cadenceStart();assert(g->fPace==(bad==62193)&&(bad!=62193||g->fRefreshMilliHz==60000));g->labRelease();delete g;gHw=&f.sim;}}
    puts("PASS cadence 120/60/automatic: mode table identical to stock before, during and after, no register write, lease asks for 60, a table that is not at 60 leaves everything stock");
    for(int x:{-1,0,1}){   // every byte of the real frame sizes, and nothing behind them
        Rig r({{"phxflip","wujie-latched"}});r.f.setScaled(x);r.f.flipCommand(1);r.warm();r.full=true;const uint64_t n=uint64_t(r.f.curW())*r.f.curH();
        assert(n*4==wj::bytesOf(wj::Rasters[x+1]));
        for(int i=0;i<3;++i)for(uint64_t b=n*4;b<r.f.kXBytes;++b)r.f.flipKva(i)[b]=0xEE;
        for(int f=0;f<4;++f){assert(r.frame()==1);r.f.sim.ms(9);const uint32_t*p=(uint32_t*)r.onPanel();for(uint64_t i=0;i<n;++i)assert(p[i]==(r.picture^uint32_t(i)));}
        r.f.flipCommand(0);const uint32_t*p=(uint32_t*)r.onPanel();for(uint64_t i=0;i<n;++i)assert(p[i]==(r.picture^uint32_t(i)));
        for(int i=0;i<3;++i)for(uint64_t b=n*4;b<r.f.kXBytes;++b)assert(r.f.flipKva(i)[b]==0xEE);}
    puts("PASS 16,384,000 / 20,736,000 / 36,864,000 byte frames: every pixel scanned as handed over, copied home complete, no byte written behind a surface");
    {   // memory layout that cannot be shown to be right, and formats HUBP0 would read differently
        struct{Reg k;uint32_t v;unsigned why;}bad[]={{FbBase,0x8001,wj::LAperture},{FbTop,0x8017,wj::LAperture},{FbTop,UINT32_MAX,wj::LAperture},{FbOffset,0x1001,wj::LAlias},{FbOffset,UINT32_MAX,wj::LAperture}};
        for(auto&b:bad){Rig r({{"phxflip","wujie-latched"}});r.f.sim.r[b.k]=b.v;r.f.flipCommand(1);for(int i=0;i<400;++i)r.frame();assert(r.f.fFlipReady==3&&r.f.fFlipLayout==b.why&&!r.f.sim.writes&&!r.f.fFlipMap);r.check();}
        for(auto k:{std::pair<Reg,uint32_t>{SurfFormat,10},{Tiling,0x19},{ViewStart,0x10},{Pitch,0xa3f},{ViewSize,0x06400a40}}){Rig r({{"phxflip","wujie-latched"}});r.f.sim.r[k.first]=k.second;r.f.flipCommand(1);for(int i=0;i<400;++i)r.frame();assert(r.f.fPresent.state==wj::POff&&r.f.fPresent.why==wj::PView&&!r.f.sim.writes);}
        assert(wj::layout(0x1000000000,0x8000000000,512ull<<20,0x8000,0x801f,0x1000)==wj::LOk&&wj::layout(0x1000000000,0x8000000000,431ull<<20,0x8000,0x801f,0x1000)==wj::LSize&&wj::layout(0x1000100000,0x8000000000,6ull<<30,0x8000,0x817f,0x1000)==wj::LAlign);}
    puts("PASS 5 unproven memory layouts and 5 scan formats refused without a write");
    {   // the lease: no keyboard, no network, nobody there
        Rig r({{"phxflip","wujie-latched"}});r.f.setScaled(1);r.f.flipCommand(1);r.warm();r.frame();PhxAMDFB::leaseEnd(&r.f,nullptr);assert(!r.f.fFlipOn&&r.f.sim.shown==r.f.fXMc);r.check();assert(r.frame()==3);r.check();assert(!r.f.flipCommand(1));
        Rig q({{"phxflip","wujie-latched"}});q.f.flipCommand(1);q.warm();q.frame();q.f.sim.stuckFlip=true;q.frame();q.f.sim.ms(40);PhxAMDFB::leaseEnd(&q.f,nullptr);assert(!q.f.fFlipOn);q.f.sim.stuckFlip=false;q.f.sim.ms(20);q.frame();q.f.sim.ms(20);q.frame();q.check();}
    puts("PASS flips end by themselves after the lease, also when the last flip hangs");
}
