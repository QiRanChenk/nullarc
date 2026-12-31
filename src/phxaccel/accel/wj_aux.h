// DCN 3.1.4 AUX0. Register definitions cross-checked with AMD's dcn_3_1_4_{offset,sh_mask}.h.
// Mirrors the local edpctl AUX transport. No AUX reset, pin programming, training or
// arbitrary user-supplied requests. The only writable sink bit is 0x107[7].
#pragma once
#include "wj_policy.h"
#include "wj_boe.h"
namespace wj {
enum Reg : uint32_t {
    Input=0x4f8a, HTotal=0x4fea,HBlank=0x4feb,HSync=0x4fec,HPol=0x4fed,
    VTotal=0x4fef,VMin=0x4ff0,VMax=0x4ff1,VMid=0x4ff2,VCtl=0x4ff3,
    VBlank=0x4ff6,VSync=0x4ff7,VPol=0x4ff8,Trig=0x4ff9,Master=0x5001,Interlace=0x5004,
    Position=0x500a,Frame=0x500c,Buffer=0x501b,Lock=0x504a,Keep=0x504e,Global=0x5051,
    Limit=0x5058,Last=0x505a,AuxCtl=0x5410,Go=0x5411,Arb=0x5412,Int=0x5413,Status=0x5414,Data=0x5416,
    Stream=0x55cc,Msa1=0x560c,Msa2=0x560d,Msa3=0x560e,Msa4=0x560f,
    // HUBP0 / HUBPREQ0 (segment 2 base 0x34c0). AddrLo is written last: it arms the flip.
    FbBase=0x3935,FbTop=0x3936,FbOffset=0x3937,SurfFormat=0x3aa5,Tiling=0x3aa7,ViewStart=0x3aa9,VStartup=0x5046,Vtg=0x39ed,
    ViewSize=0x3aaa,Hubp=0x3ab3,Pitch=0x3ac7,SurfVmid=0x3ac9,AddrLo=0x3aca,AddrHi=0x3acb,
    SurfCtl=0x3ada,FlipCtl=0x3adb,EarlyLo=0x3ae5,EarlyHi=0x3ae6,
    // OTG0 CRC engine 0 and the FMT0 dither control (the latter is only ever read)
    CrcCtl=0x5028,CrcAX=0x5029,CrcAY=0x502a,CrcBX=0x502b,CrcBY=0x502c,CrcRG=0x502d,CrcB=0x502e,
    Dither=0x4d01
};
template<class IO> bool poll(IO &io, Reg reg,uint32_t mask,uint32_t expected,unsigned count,unsigned delay) {
    while(count--) {
        const uint32_t v=io.rd(reg);
        if(v==UINT32_MAX) return false;
        if((v&mask)==expected) return true;
        io.us(delay);
    }
    return false;
}
template<class IO> class Aux {
    IO &io;
    bool granted=false;
    // On a failed I2C-over-AUX MOT transaction, issue a best-effort STOP
    // (an address-only read, never a data write).
    bool transact(unsigned op,uint32_t addr,uint8_t *buf,unsigned n) {
        const bool tx=op==4||op==8;
        const unsigned count=3+(n?1u:0u)+(tx?n:0u);
        if(!granted||n>16||count>20||(n&&!buf)||addr>0xfffff) return false;
        for(unsigned attempt=0;attempt<3;++attempt) {
            if((io.rd(Arb)&12)!=4 || io.rd(Go)&1) return false;
            const uint32_t intr=io.rd(Int);
            if(intr==UINT32_MAX || (intr&4)) return false; // another interrupt client
            io.wr(Int,(intr&0x4444u)|2u);
            if(!poll(io,Status,1,0,40,5)) return false;
            io.wr(Go,count<<16);
            io.wr(Data,0x80000000u|((op<<4|addr>>16)<<8));
            io.wr(Data,addr&0xff00); io.wr(Data,(addr&255)<<8);
            if(n) io.wr(Data,(n-1)<<8);
            if(tx) for(unsigned k=0;k<n;++k) io.wr(Data,uint32_t(buf[k])<<8);
            io.wr(Go,(count<<16)|1u);
            if(!poll(io,Status,1,1,300,10)) return false;
            const uint32_t st=io.rd(Status);
            const unsigned bytes=(st>>24)&31;
            if(st==UINT32_MAX || !bytes || (st&0x00de5f80u)) return false;
            io.wr(Data,0x80000001u);
            const uint32_t reply=io.rd(Data);
            if(reply==UINT32_MAX) return false;
            const uint32_t code=(reply>>12)&15;
            if(code==2||code==8) {io.us(400); continue;} // AUX / I2C DEFER
            if(code || bytes!=1+(tx?0:n)) return false;
            if(!tx) for(unsigned i=0;i<n;++i) {
                const uint32_t d=io.rd(Data);
                if(d==UINT32_MAX) return false;
                buf[i]=uint8_t(d>>8);
            }
            return true;
        }
        return false;
    }
public:
    explicit Aux(IO &bus):io(bus){}
    Aux(const Aux&)=delete;
    ~Aux(){ release(); }
    bool acquire() {
        if(granted) return false;
        const uint32_t a=io.rd(Arb);
        if((io.rd(AuxCtl)&0x31)!=1 || (a&0x0101000cu) || (io.rd(Go)&1)) return false;
        io.wr(Arb,(a&0x503u)|0x10000u);
        if(!poll(io,Arb,12,4,100,5)) { io.wr(Arb,(a&0x503u)|0x20000u); return false; }
        granted=true;
        return true;
    }
    bool release() {
        if(!granted) return true;
        granted=false;
        const uint32_t a=io.rd(Arb);
        if(a==UINT32_MAX) return false;
        io.wr(Arb,(a&0x50fu)|0x20000u);
        return poll(io,Arb,0x10004,0,100,5);
    }
    bool identify(){
        uint8_t b[16];
        for(unsigned off=0;off<256;off+=16){
            uint8_t index=uint8_t(off);
            if(!transact(4,0x50,&index,1) || !transact(1,0x50,b,16)){
                (void)transact(1,0x50,nullptr,0); return false;
            }
            for(unsigned j=0;j<16;++j) if(b[j]!=panelBytes[off+j]) return false;
        }
        return true;
    }
    bool link(uint8_t &down){
        uint8_t caps[8],stat[4],lanes,power;
        if(!transact(9,0,caps,8)||caps[0]!=0x14||caps[1]!=0x14||(caps[2]&31)!=4||!(caps[7]&0x40)) return false;
        if(!transact(9,0x101,&lanes,1)||(lanes&31)!=4||!transact(9,0x600,&power,1)||(power&7)!=1) return false;
        if(!transact(9,0x202,stat,4)||(stat[0]&0x77)!=0x77||(stat[1]&0x77)!=0x77||!(stat[2]&1)||!(stat[3]&1)) return false;
        return transact(9,0x107,&down,1) && !(down&~0x90u);
    }
    bool setIgnore(uint8_t original,bool enable) {
        uint8_t cur=0, goal=enable?uint8_t(original|0x80):original;
        if(!transact(9,0x107,&cur,1)||((cur^original)&0x7f)) return false;
        if(cur==goal) return true;
        // No retry of a link change on an ambiguous write. The caller rolls back.
        return transact(8,0x107,&goal,1)&&transact(9,0x107,&cur,1)&&cur==goal;
    }
};
} // namespace wj
