// The panel's two EDID timings on the WUJIE15XA (BOE NE153QDM-NY1): 120 Hz and 60 Hz, selected by the pixel clock alone.
// Both have the same 2720 x 1700 raster, so only DP_DTO0_PHASE changes; OTG0 keeps scanning, totals and MSA are never written.
//
// MEASURED under macOS on A, 2026-12-30, from user space: 59.888 Hz on the lit panel for
// 10.1 s and back to 119.78 Hz, no underflow; about 0.5 s dark each way. One time, native raster (1280x800 HiDPI), with the
// link as the firmware leaves it: 4 x 5.4 Gbit/s through LINK_BW_SET 0x14. off() and on() are the writes edpctl makes there.
// Inside the driver 2026-12-31: 115 s at 1920x1200 HiDPI, confirmed on the screen, no underflow. NOT MEASURED: after display sleep.
#pragma once
#include "wj_panel.h"
namespace wj {
constexpr Reg OtgClock=Reg(0x5045),Steer=Reg(0x55cd),Fifo=Reg(0x5551),BeCntl=Reg(0x5571),DpConfig=Reg(0x55cb),Scramble=Reg(0x55de),
    RateCtl=Reg(0x140),DtoPhase=Reg(0x141),DtoModulo=Reg(0x142),VidTiming=Reg(0x55d0),VidN=Reg(0x55d1),VidM=Reg(0x55d2),
    DpgCtl=Reg(0x4d14),DpgStatus=Reg(0x4d1b),PerLine=Reg(0x3b06),PerPixel=Reg(0x3b1d),
    PwmCtl=Reg(0x63d9),PwmLock=Reg(0x63dc),DdcMask=Reg(0x5d90),DdcA=Reg(0x5d91),DdcEn=Reg(0x5d92),
    Hpd1=Reg(0x53dc),Hpd2=Reg(0x53e4),Otg1=Reg(0x5081),Otg2=Reg(0x5101);
constexpr Reg second(Reg r){return Reg(uint32_t(r)+0x6c);}                  // PWRSEQ1; off on A, then never written
constexpr uint32_t RefHz=600000000u, StreamLive=0x10000u;                   // the firmware's modulo
struct Dtd { uint32_t hz,clock,m,real; };
// real: what the scan-out does, in mHz. The reference is 598.874 MHz (Linux's value for this machine), the firmware divides by
// 600: 554.88 * 598.874 / 600 / (2720 * 1700) = 119.775 Hz, measured 119.775..119.785; half of it 59.888, measured 59.888.
constexpr Dtd Fast={120,554880000u,0x8386,Real120}, Slow={60,277440000u,0x41c3,Real60};
constexpr uint32_t dtdClock(unsigned at){return (panelBytes[at]|uint32_t(panelBytes[at+1])<<8)*10000u;}
constexpr bool sameRaster(){for(unsigned i=2;i<18;++i)if(panelBytes[54+i]!=panelBytes[72+i])return false;return true;}
static_assert(dtdClock(54)==Fast.clock&&dtdClock(72)==Slow.clock&&sameRaster(),"EDID detailed timings 1 and 2 differ in the pixel clock alone");
constexpr uint64_t realOf(const Dtd &d){return (uint64_t(d.clock)*598874/600000*1000+uint64_t(HT)*VT/2)/(uint64_t(HT)*VT);}
static_assert(realOf(Fast)==Fast.real&&(realOf(Slow)==Slow.real||realOf(Slow)+1==Slow.real),"the rates macOS is told are the real ones");

// Everything the switch may ever write. The rest of the driver does not get these registers.
inline bool writable(Reg r,uint32_t v){
    switch(uint32_t(r)){
    case 0x141: return v==Fast.clock||v==Slow.clock;
    case 0x55cc: return v==0x10201||v==0x10200||v==0x100200||v==0x100201;
    case 0x55cd: return v==0x3f000000||v==0x3f000001;
    case 0x5551: return v>=0x1c&&v<=0x1f;
    case 0x5571: return v==0||v==0x100;
    case 0x55cb: return v==3;
    case 0x55de: return v==0x0101ff10;
    case 0x5d90: return v==0xcf410000;
    case 0x5d91: case 0x5d92: return v==0;
    case 0x5411: case 0x5412: case 0x5413: case 0x5416: return true;        // the AUX engine; only native reads are built
    case 0x63d9: case 0x63dc: case 0x6445: case 0x6448: return true;
    }
    return false;
}
template<class IO> struct Dpcd {
    IO &io;
    void pads(){io.wr(DdcMask,0xcf410000);io.wr(DdcA,0);io.wr(DdcEn,0);}
    bool once(uint32_t addr,uint8_t *b,unsigned n,bool &defer){
        defer=false; bool ok=false;
        io.wr(Arb,0x10000);
        if(poll(io,Arb,0xc,0x4,200,50)){
            io.wr(Int,0x42);
            if(poll(io,Status,1,0,200,50)){
                io.wr(Go,4u<<16);
                io.wr(Data,0x80000000u|((9u<<4|((addr>>16)&15))<<8)); io.wr(Data,((addr>>8)&255)<<8); io.wr(Data,(addr&255)<<8); io.wr(Data,(n-1)<<8);
                io.wr(Go,4u<<16|1u);
                if(poll(io,Status,1,1,2000,10)){
                    const uint32_t st=io.rd(Status),cnt=(st>>24)&31;
                    if(!(st&0x200)&&cnt){
                        io.wr(Data,0x80000001u);
                        const uint32_t reply=(io.rd(Data)>>12)&15; defer=reply==2;
                        if(!reply&&cnt==n+1){for(unsigned i=0;i<n;++i) b[i]=uint8_t(io.rd(Data)>>8); ok=true;}
                    }
                }
            }
        }
        io.wr(Arb,0x20004);
        return ok;
    }
    bool read(uint32_t addr,uint8_t *b,unsigned n){
        for(int t=0;t<8;++t){bool d=false;if(once(addr,b,n,d))return true;if(!d)return false;io.ms(1);}
        return false;
    }
    bool locked(){uint8_t s[4]={};return read(0x202,s,4)&&(s[0]&0x77)==0x77&&(s[1]&0x77)==0x77&&(s[2]&1)&&(s[3]&1);}
};
enum RateResult : uint32_t { ROk, RRefused, RReturned, RDark, RLost };      // refused: nothing touched; returned: 120 Hz verified and lit
enum RateStep : uint32_t { SNone, SShape, SUnderflow, SExternal, SLight, SLink, SLinkSetting, SDarkFail, SStreamOff, SClock, SRate, SStreamOn, SSinkLock, SPixelRate, SWatch };
struct Lamp { uint32_t a=0,b=0; };
struct RateSwitch {
    const Dtd *cur=&Fast; Lamp lamp; bool locked=false;                     // locked: a failure ends 60 Hz until the next boot
    RateStep failedAt=SNone; RateResult last=ROk; uint32_t rate=0, m=0, setting=0, darkUs=0;
    bool low() const { return cur==&Slow; }

    template<class IO> static bool waitBits(IO &io,Reg r,uint32_t mask,uint32_t want,unsigned ms){
        const uint64_t end=io.ns()+uint64_t(ms)*1000000ull;
        for(;;){const uint32_t v=io.rd(r); if(v!=UINT32_MAX&&(v&mask)==want) return true; if(io.ns()>=end) return false; io.us(100);}
    }
    template<class IO> static bool clean(IO &io){                           // underflow history, current, HUBP's own status
        const uint32_t o=io.rd(Input),h=io.rd(Hubp);
        return o!=UINT32_MAX&&h!=UINT32_MAX&&!(o&0x2400u)&&!(h&0x70000000u);
    }
    template<class IO> static bool frames(IO &io,unsigned n){
        const uint32_t f=io.rd(Frame);const uint64_t end=io.ns()+uint64_t(n+2)*17000000ull;
        while(((io.rd(Frame)-f)&CountMask)<n){if(io.ns()>=end) return false;io.us(500);}
        return true;
    }
    // Only the state the measurements were made in: firmware raster, DTO on the firmware's reference, HUBP with TTU off.
    template<class IO> static bool shape(IO &io,const Dtd &now){
        const uint32_t ma=io.rd(Master),st=io.rd(Stream),vs=io.rd(VStartup),rc=io.rd(RateCtl),vt=io.rd(VidTiming),vtg=io.rd(Vtg);
        if(ma==UINT32_MAX||(ma&0x10301)!=0x10201||(io.rd(OtgClock)&0x10001u)!=0x10001u) return false;
        if(st==UINT32_MAX||(st&0x10001)!=0x10001||io.rd(BeCntl)!=0x100) return false;
        if(io.rd(HTotal)!=HT-1||io.rd(VTotal)!=VT-1||io.rd(HBlank)!=((HT-2608)<<16|(HT-48))||io.rd(HSync)!=(32u<<16)||
           io.rd(VBlank)!=((VT-1603)<<16|(VT-3))||io.rd(VSync)!=(6u<<16)||((io.rd(Last)>>16)&0x7fff)!=VT) return false;
        if(io.rd(VMin)||io.rd(VMax)||io.rd(VCtl)||io.rd(VMid)||io.rd(Lock)||(io.rd(Global)&0x0e000000)) return false;
        if(io.rd(Msa1)!=(HT<<16|VT)||io.rd(Msa2)!=((HT-2608)<<16|(VT-1603))||io.rd(Msa4)!=(2560u<<16|1600u)) return false;
        if(vs==0||vs>VT-1603||(vtg&0x7fff)||!(vtg>>31)) return false;
        if(rc==UINT32_MAX||!(rc&0x10)||(rc&0x3000)!=0x1000||io.rd(DtoPhase)!=now.clock||io.rd(DtoModulo)!=RefHz) return false;
        if(vt==UINT32_MAX||!(vt&0x100)||(vt&0xff003c10)||io.rd(VidN)!=0x8000) return false;
        const uint32_t h=io.rd(Hubp);
        return (h&0x1000u)&&!(h&1u)&&!io.rd(PerLine)&&!io.rd(PerPixel)&&!(io.rd(DpgCtl)&1u)&&!(io.rd(DpgStatus)&1u);
    }
    template<class IO> bool measure(IO &io,const Dtd &t){
        for(int i=0;i<5;++i){
            Stamp a{},b{}; rate=0;
            if(!frames(io,2)) return false;
            if(!stamp(io,a)) continue;
            io.ms(200);
            if(!stamp(io,b)) continue;
            rate=estimate(a,b,VT,190000000,400000000);
            if(closeRate(rate,t.hz)&&((io.rd(Last)>>16)&0x7fff)==VT) return true;
            if(rate) return false;                                          // a real reading, of the wrong rate
        }
        return false;
    }
    template<class IO> static bool duty(IO &io,Reg c,uint32_t &d){const uint32_t v=io.rd(c);d=v>>31?v&0xffff:0;return v!=UINT32_MAX;}
    template<class IO> static bool readLamp(IO &io,Lamp &l){                // an enabled generator must be lit; unreadable is not "off"
        const uint32_t b=io.rd(second(PwmCtl));
        return duty(io,PwmCtl,l.a)&&l.a&&duty(io,second(PwmCtl),l.b)&&(l.b||!(b>>31));
    }
    template<class IO> static bool isDark(IO &io){uint32_t a=1,b=1;return duty(io,PwmCtl,a)&&duty(io,second(PwmCtl),b)&&!a&&!b;}
    template<class IO> static bool pwm(IO &io,bool restore,Lamp l){
        bool ok=true;
        for(int i=0;i<2;++i){
            const Reg c=i?second(PwmCtl):PwmCtl,k=i?second(PwmLock):PwmLock; const uint32_t v=restore?(i?l.b:l.a):0;
            if(i&&!l.b) continue;                                           // not enabled at entry: never written
            io.wr(k,io.rd(k)|0x80000001u); io.wr(c,(io.rd(c)&~0xffffu)|v); io.wr(k,(io.rd(k)|0x80000000u)&~1u);
            ok&=poll(io,k,0x100,0,100,100)&&(io.rd(c)&0xffff)==v;
        }
        return ok;
    }
    template<class IO> static bool off(IO &io){
        if(io.rd(Stream)&(StreamLive|1u)){
            io.wr(Stream,0x10201); io.wr(Stream,0x10200);
            if(!waitBits(io,Stream,StreamLive|1u,0,100)) return false;
        }
        io.wr(Steer,0x3f000001); io.wr(Fifo,0x1c); io.wr(BeCntl,0);
        return true;
    }
    template<class IO> static bool on(IO &io){
        io.wr(BeCntl,0x100); io.wr(Fifo,0x1c); io.wr(Fifo,0x1e); io.wr(Fifo,0x1c); io.wr(Fifo,0x1d); io.wr(DpConfig,3); io.wr(Scramble,0x0101ff10);
        io.wr(Fifo,0x1f); io.wr(Fifo,0x1d); io.wr(Stream,0x100200);
        io.wr(Steer,0x3f000001); io.us(10); io.wr(Steer,0x3f000000); io.us(100); io.wr(Stream,0x100201);
        io.wr(Fifo,0x1f); io.wr(Fifo,0x1d);
        return waitBits(io,Stream,StreamLive|1u,StreamLive|1u,100);
    }
    // One write, dark, nothing on the wire, aimed at the blank lines before the firmware's fetch starts (line 84).
    template<class IO> static bool clock(IO &io,const Dtd &t){
        const uint32_t s=io.rd(Stream); if(s==UINT32_MAX||(s&(StreamLive|1u))||!isDark(io)||io.rd(DtoModulo)!=RefHz) return false;
        const uint32_t p=io.rd(DtoPhase); if(p==UINT32_MAX) return false;
        if(p!=t.clock){
            const uint64_t end=io.ns()+60000000ull;
            for(;;){const uint32_t l=io.rd(Position)&0x7fff;if(l>=4&&l<=40)break;if(io.ns()>=end)return false;}
            io.wr(DtoPhase,t.clock);
        }
        return io.rd(DtoPhase)==t.clock;
    }
    template<class IO> static bool sink(IO &io){Dpcd<IO> d{io};for(int i=0;i<40;++i){if(d.locked())return true;io.ms(3);}return false;}
    // The encoder's own measurement of the clock on the wire. It reads 0 for about 0.24 s after the stream starts.
    template<class IO> bool pixels(IO &io,const Dtd &t){
        const uint64_t end=io.ns()+3000000000ull;
        for(;;){m=io.rd(VidM);if(m<=0xffffff&&uint64_t(m)*100>=uint64_t(t.m)*99&&uint64_t(m)*100<=uint64_t(t.m)*101)return true;if(io.ns()>=end)return false;io.ms(5);}
    }
    // The link as the 60 Hz measurement had it: rate through 0x100 = 0x14. edpctl relights through the rate table instead.
    template<class IO> bool link(IO &io){
        Dpcd<IO> d{io}; uint8_t c[8],l[2],set,down,pow,psr;
        d.pads();
        if(!d.read(0,c,8)||c[0]!=0x14||c[1]!=0x14||(c[2]&31)!=4||!(c[7]&0x40)||!d.read(0x100,l,2)||(l[1]&31)!=4||!d.read(0x115,&set,1)||
           !d.read(0x107,&down,1)||(down&0x80)||!d.read(0x600,&pow,1)||(pow&7)!=1||!d.read(0x170,&psr,1)||(psr&1)||!d.locked()){failedAt=SLink;return false;}
        setting=uint32_t(l[0])<<8|set;
        if(l[0]==0x14&&!set) return true;
        // edpctl's way after a display sleep: entry 6 of the panel's own rate table, which has to say 5.4 Gbit/s (in 200 kHz).
        // The same lanes, rate and stream on the wire; what the sink makes of 60 Hz is checked before the light comes on, every time.
        uint8_t e[2];
        if(!l[0]&&set==6&&d.read(0x1c,e,2)&&(uint32_t(e[1])<<8|e[0])==27000) return true;
        failedAt=SLinkSetting; return false;
    }
    template<class IO> bool entry(IO &io){
        auto no=[&](RateStep w){failedAt=w;return false;};
        failedAt=SNone;
        if(!clean(io)) return no(SUnderflow);
        if(!shape(io,*cur)) return no(SShape);
        const uint32_t o1=io.rd(Otg1),o2=io.rd(Otg2),h1=io.rd(Hpd1),h2=io.rd(Hpd2);
        if(((o1|o2)&1)||((h1|h2)&0x10)||o1==UINT32_MAX||o2==UINT32_MAX||h1==UINT32_MAX||h2==UINT32_MAX) return no(SExternal);
        if(!readLamp(io,lamp)) return no(SLight);
        if(!measure(io,*cur)) return no(SRate);
        return link(io);
    }
    bool at(RateStep w,bool ok){if(!ok&&!failedAt)failedAt=w;return ok;}
    template<class IO> bool lit(IO &io,const Dtd &t,bool light){
        return at(SStreamOn,on(io)&&frames(io,3))&&at(SSinkLock,sink(io))&&at(SPixelRate,pixels(io,t))&&at(SUnderflow,clean(io))&&at(SLight,!light||pwm(io,true,lamp));
    }
    template<class IO> bool to(IO &io,const Dtd &t){return at(SClock,clock(io,t))&&at(SRate,measure(io,t))&&at(SUnderflow,clean(io));}
    // Back to the firmware's timing from any state, at most two attempts. Leaves the light off unless the picture was verified.
    template<class IO> RateResult back(IO &io,bool light=true){
        bool scan=false;
        for(int i=0;i<2;++i){
            (void)pwm(io,false,lamp);
            const bool stopped=off(io);
            scan=(io.rd(DtoPhase)==Fast.clock||(stopped&&clock(io,Fast)))&&measure(io,Fast);
            if(scan) cur=&Fast;
            if(scan&&stopped&&on(io)&&frames(io,3)&&sink(io)&&pixels(io,Fast)&&clean(io)&&(!light||pwm(io,true,lamp))) return RReturned;
        }
        (void)pwm(io,false,lamp);
        return scan?RDark:RLost;
    }
    RateResult done(RateResult r){last=r;if(r>=RReturned)locked=true;return r;}
    // To the other timing. show=false: the clock goes there and back while nothing reaches the panel (the check before 60 Hz is offered).
    template<class IO> RateResult change(IO &io,const Dtd &t,bool show=true){
        if(locked||&t==cur||!entry(io)) return last=RRefused;
        const uint64_t t0=io.ns();
        if(!pwm(io,false,lamp)){failedAt=SDarkFail;(void)pwm(io,true,lamp);return done(RRefused);}
        const bool ok=at(SStreamOff,off(io))&&to(io,t)&&(show||to(io,*cur))&&lit(io,show?t:*cur,true);
        darkUs=uint32_t((io.ns()-t0)/1000);
        if(!ok) return done(back(io));
        if(show) cur=&t;
        return last=ROk;
    }
    // Leaving 60 Hz for display sleep, a changed state or a missing confirmation: needs no healthy starting point.
    template<class IO> RateResult leave(IO &io){
        if(!low()) return last=ROk;
        failedAt=SNone;
        Lamp now; const bool light=readLamp(io,now); if(light) lamp=now;
        // A light that cannot be put out: the 60 Hz picture is better than a torn-down stream behind it.
        if(light&&!pwm(io,false,lamp)){(void)pwm(io,true,lamp);failedAt=SDarkFail;return last=RRefused;}
        const RateResult r=back(io,light);
        if(r==RReturned) return last=ROk;
        return done(r);
    }
    template<class IO> bool live(IO &io){                                   // cheap, no AUX; for the periodic check at 60 Hz
        return clean(io)&&shape(io,*cur);
    }
};
} // namespace wj
