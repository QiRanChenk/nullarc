// WUJIE15XA experiment. No kernel interfaces, also compiled into the B-machine tests.
#pragma once
#include <stdint.h>
namespace wj {
constexpr uint32_t CountMask=0xffffff, HT=2720, VT=1700, NativeHz=120, Pclk=554880000;
constexpr uint32_t Alt=0x100;
constexpr uint32_t Real120=119775, Real60=59888;     // mHz, see wj_rate.h
static_assert(uint64_t(HT)*VT*NativeHz==Pclk && Pclk/2==277440000, "BOE0C85 DTD pair");
static_assert(uint64_t(3840)*2400*4<=0x2400000ull, "existing single-scanout extent");
struct Flags { bool pace, burst; unsigned panel; bool flip; bool autoCadence; };
template<class Read> inline Flags options(Read read) {
    // All keys require exact, nonnumeric values longer than an XNU 64-bit numeric result.
    // A leading digit, suffix, empty or truncated string never opts in.
    auto is = [&](const char *key, const char *value) {
        alignas(8) char val[32]={};
        if (!read(key,val,sizeof val)) return false;
        for (unsigned i=0;i<sizeof val;++i) {
            if(val[i]!=value[i]) return false;
            if(!value[i]) return true;
        }
        return false;
    };
    return {is("phxpace","wujie120hz"),is("phxburst","contiguous"),
#if defined(WJ_RATES)
            is("phxrates","wujie-60-120") ? 1u : 0u
#else
            0u
#endif
            , is("phxflip","wujie-latched"), is("phxcadence","auto")};
}
inline bool target(uint32_t id,uint32_t sub,uint32_t rev,uint32_t w,uint32_t h,uint32_t stride) {
    return id==0x19001002 && sub==0x137d1d05 && (rev&255)==0xb3 && w==2560 && h==1600 && stride==10240;
}
struct Mode { uint32_t id, w, h, hz, total; int scale; };
inline bool mode(uint32_t id,bool scales,bool menu,Mode &m) {
    const bool low=(id&Alt)!=0;
    if(low && !menu) return false;
    const uint32_t base=id&~Alt;
    if(base!=1 && (!scales || (base!=2 && base!=4))) return false;
    m={id,base==1?2560u:base==2?2880u:3840u,base==1?1600u:base==2?1800u:2400u,
       low?60u:120u, VT,base==1?-1:base==2?0:1};
    return true;
}
inline bool burst(bool enabled,unsigned head,bool sse,bool skip,uint32_t w,uint32_t h,
                  uint32_t pitch,uint32_t dpitch,uintptr_t src,uintptr_t dst) {
    // Collapse the existing SSE copy only if the complete ranges already passed the
    // descriptor / scanout checks and there is no per-line padding or conversion tail.
    if(!enabled||head||!sse||skip||!src||!dst||((src|dst)&63)) return false;
    if(!((w==2560&&h==1600)||(w==2880&&h==1800)||(w==3840&&h==2400))) return false;
    uint64_t len=uint64_t(pitch)*h;
    if(pitch!=4*w||dpitch!=pitch||len>0x2400000u||src+len<src||dst+len<dst) return false;
    return src+len<=dst||dst+len<=src;
}
struct Stamp { uint32_t frame,line; uint64_t ns; };
inline uint32_t estimate(Stamp a,Stamp b,uint32_t total,uint64_t minNs,uint64_t maxNs) {
    if (total!=VT||a.line>=total||b.line>=total||b.ns<=a.ns) return 0;
    const uint64_t dt=b.ns-a.ns;
    if(dt<minNs||dt>maxNs||dt>3000000000ull) return 0;
    const uint32_t n=(b.frame-a.frame)&CountMask;
    if(n<4||n>400) return 0;
    // Use fractional scans at the endpoints as well as the wrapping frame counter.
    const uint64_t lines=uint64_t(n)*total+b.line-a.line;
    return uint32_t(lines*1000000000000ull/(dt*total));
}
inline bool closeRate(uint32_t mhz,uint32_t nominal){
    return (nominal==120||nominal==60)&&mhz>=nominal*990&&mhz<=nominal*1010;
}
inline uint64_t nextTick(uint64_t due,uint64_t now,uint64_t period,uint64_t &missed){
    missed=0;
    if(!period||period>100000000ull||now>UINT64_MAX-2*period) return 0;
    if(!due||due>now+period) return now+period;
    // Preserve phase, but never bunch callbacks after a late frame.
    if(now>due) missed=(now-due)/period;
    uint64_t next=due+(missed+1)*period;
    if(next-now<period/3) { next+=period; ++missed; }
    return next;
}
inline bool ackAllowed(uint64_t deadline,uint64_t now,bool active,bool fault){
    return deadline&&now<deadline&&active&&!fault;
}
} // namespace wj
