// Read-only measurements of OTG0 on the WUJIE15XA. The earlier variable-total (3400 line) switch is gone: the panel's 60 Hz
// timing is a second pixel clock with the same totals, see wj_rate.h.
#pragma once
#include "wj_aux.h"
namespace wj {
template<class IO> inline bool stamp(IO &io,Stamp &out) {
    for(int i=0;i<4;++i){
        const uint64_t t=io.ns();
        const uint32_t a=io.rd(Frame), p=io.rd(Position), b=io.rd(Frame);
        const uint64_t end=io.ns();
        if(a==b && a<=CountMask && p!=UINT32_MAX && end>=t && end-t<50000){
            out={a,p&0x7fff,t+(end-t)/2};
            return true;
        }
    }
    return false;
}
template<class IO> inline bool base(IO &io){
    return io.rd(HTotal)==HT-1 && io.rd(VTotal)==VT-1 &&
       (io.rd(Master)&1) && io.rd(Master)!=UINT32_MAX && !(io.rd(Interlace)&1) &&
       // Derived from (2560,2608,2640,2720) x (1600,1603,1609,1700), +H -V.
       io.rd(HBlank)==((HT-2608)<<16|(HT-48)) && io.rd(HSync)==(32u<<16) && !(io.rd(HPol)&1) &&
       io.rd(VBlank)==((VT-1603)<<16|(VT-3)) && io.rd(VSync)==(6u<<16) &&
       io.rd(VPol)==1 && (io.rd(Stream)&0x10001)==0x10001 && io.rd(Stream)!=UINT32_MAX &&
       !(io.rd(Input)&0x400);
}
template<class IO> inline uint32_t calibrate(IO &io){
    if(!base(io)) return 0;
    Stamp a{},b{};
    if(!stamp(io,a)) return 0;
    io.ms(800);
    if(!stamp(io,b)||!base(io)) return 0;
    const uint32_t mhz=estimate(a,b,VT,790000000,1200000000);
    // Frame count can advance at VBL instead of at line zero. A sample straddling
    // that boundary is ambiguous: use neither it nor the legacy short estimate.
    return closeRate(mhz,120)?mhz:0;
}
// How often OTG0 scans, by whole frames between two changes of its counter. Counting frames in a fixed 200 ms gives 23.96 of them
// here: 23 in about one boot of 25, which build 49 then published as 57.486 Hz (2026-12-30 23:36), 25 after a late wake-up as 62.193.
template<class IO> inline uint32_t rateByEdges(IO &io,uint32_t &frames){
    auto edge=[&](uint32_t &c,uint64_t &t){const uint32_t a=io.rd(Frame);for(unsigned i=0;i<4000;++i){io.us(20);c=io.rd(Frame);if(c==UINT32_MAX)return false;if(c!=a){t=io.ns();return true;}}return false;};
    uint32_t a=0,b=0;uint64_t t0=0,t1=0;frames=0;
    if(!edge(a,t0)) return 0;
    io.ms(200);
    if(!edge(b,t1)||t1<=t0) return 0;
    frames=(b-a)&CountMask;
    return uint32_t(uint64_t(frames)*1000000000000ull/(t1-t0));
}
} // namespace wj
