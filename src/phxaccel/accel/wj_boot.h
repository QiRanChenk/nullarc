// 60 and 120 Hz are offered from the start of the framebuffer, without anybody asking. What that must not do is keep a machine
// from starting: a boot that offers them marks NVRAM "phx-rates" first and takes the mark away once the desktop has run well for
// a minute. A mark found at the next start means that boot never got there: this one is build 49's, 120 Hz only. One more try
// follows; if that fails too it stays off until somebody says otherwise. "off" is the owner's own switch.
#pragma once
#include <stdint.h>
namespace wj {
enum BootState : uint32_t { BNone, BRun0, BFail1, BRun1, BFail2, BOff, BOther };
inline const char *bootWord(BootState s){
    static const char *const w[]={"","run0","fail1","run1","fail2","off",""};
    return w[s<=BOther?s:BOther];
}
inline BootState bootState(const char *c,unsigned n){           // n bytes, not necessarily terminated; 0 = no variable
    while(n&&!c[n-1]) --n;
    if(!n) return BNone;
    for(uint32_t s=BRun0;s<=BOff;++s){
        const char *w=bootWord(BootState(s)); unsigned i=0;
        while(i<n&&w[i]&&w[i]==c[i]) ++i;
        if(i==n&&!w[i]) return BootState(s);
    }
    return BOther;                                              // not ours, or damaged: off, and left as it is
}
struct BootPlan { bool offer; BootState next; };
inline BootPlan bootPlan(BootState s){
    switch(s){
    case BNone:  return {true,BRun0};
    case BRun0:  return {false,BFail1};
    case BFail1: return {true,BRun1};
    case BRun1:  return {false,BFail2};
    default:     return {false,s};
    }
}
} // namespace wj
