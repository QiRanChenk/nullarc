// What the panel link was really sent, one record per scanned frame, without touching any underflow bit.
//
// OTG0's CRC engine 0 checksums the pixels that leave the timing generator. Two uses:
//   * a frame whose checksum differs from the one before it carried a different picture: distinct frames per second,
//     measured at the output and independent of VBL ticks, submissions and flips;
//   * while the scanned surface cannot change (flips confirmed by address, no direct copy), every frame must repeat the
//     same checksum. One that does not is an output error in that very frame, whether or not the sticky underflow
//     bit was already set before.
// Writes only OTG_CRC_CNTL and the CRC0 windows, and only while nobody else uses them; both are put back.
// Temporal dithering would make still pictures vary: Dither is recorded and the report refuses such a baseline.
#pragma once
#include "wj_present.h"
namespace wj {
struct ScanRecord { uint32_t frame,line,rg,b,use,odm,hubp,direct; uint64_t ns; };
static_assert(sizeof(ScanRecord)==40,"ABI");
struct ScanHeader { uint32_t magic,version,count,capacity,stop,dither,crcCtl,total; uint64_t start,end,submitted,latched; };
static_assert(sizeof(ScanHeader)==64,"ABI");
enum ScanStop : uint32_t { SRunning, SDone, SFull, SAsked, SBusy, SScan, SCrcTaken, SUnreadable };
constexpr uint32_t ScanMagic=0x31534a57u, ScanMax=2600, CrcOn=0x11u;   // EN | CONT_EN, select 0 = union of A and B
struct Scan {
    ScanHeader head{};
    uint32_t saved[4]={};
    bool on=false;
    template<class IO> bool begin(IO &io,uint32_t capacity,uint64_t forNs) {
        if(on) return false;
        head={ScanMagic,1,0,capacity<ScanMax?capacity:ScanMax,SRunning,io.rd(Dither),0,(io.rd(Last)>>16)&0x7fff,io.ns(),0,0,0};
        head.end=head.start+forNs;
        if(!(io.rd(Master)&1)||io.rd(Master)==UINT32_MAX||io.rd(HTotal)!=HT-1||io.rd(VTotal)!=VT-1){head.stop=SScan;return false;}
        if(io.rd(CrcCtl)!=0){head.stop=SCrcTaken;return false;}
        const Reg win[4]={CrcAX,CrcAY,CrcBX,CrcBY};
        for(int i=0;i<4;++i) saved[i]=io.rd(win[i]);
        const uint32_t v[4]={2560u<<16,1600u<<16,2560u<<16,1600u<<16};
        for(int i=0;i<4;++i) io.wr(win[i],v[i]);
        io.wr(CrcCtl,CrcOn);
        on=true; head.crcCtl=io.rd(CrcCtl);
        if((head.crcCtl&~0xf0000000u)!=CrcOn){finish(io,SCrcTaken);return false;}
        return true;
    }
    template<class IO> void finish(IO &io,uint32_t why) {
        if(!on) return;
        on=false; head.stop=why; head.end=io.ns();
        if((io.rd(CrcCtl)&~0xf0000000u)==CrcOn){
            io.wr(CrcCtl,0);
            const Reg win[4]={CrcAX,CrcAY,CrcBX,CrcBY};
            for(int i=0;i<4;++i) io.wr(win[i],saved[i]);
        }
    }
    // Called about every 4 ms. At most one record per frame, always from the same part of it, so that a checksum that is
    // replaced at the end of the active area is never read from both sides.
    template<class IO> bool sample(IO &io,ScanRecord *out,uint32_t direct,uint64_t submitted,uint64_t latched) {
        if(!on) return false;
        head.submitted=submitted; head.latched=latched;
        const uint64_t t=io.ns();
        if(t>=head.end){finish(io,SDone);return false;}
        const uint32_t f=io.rd(Frame), line=io.rd(Position)&0x7fff;
        if(f>CountMask){finish(io,SUnreadable);return false;}
        if(line<30||line>1400) return true;
        if(head.count&&out[head.count-1].frame==f) return true;
        if((io.rd(CrcCtl)&~0xf0000000u)!=CrcOn){finish(io,SCrcTaken);return false;}
        ScanRecord r{f,line,io.rd(CrcRG),io.rd(CrcB),io.rd(EarlyLo),io.rd(Input),io.rd(Hubp),direct,t};
        if(io.rd(CrcRG)!=r.rg||io.rd(CrcB)!=r.b||io.rd(Frame)!=f||(io.rd(Position)&0x7fff)>1590) return true;
        out[head.count++]=r;
        if(head.count>=head.capacity){finish(io,SFull);return false;}
        return true;
    }
};
} // namespace wj
