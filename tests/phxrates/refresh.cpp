// Build 49's count over a fixed sleep against rateByEdges, over every phase of the scan and late wake-ups.
#include "hw.h"
#include <random>
static uint32_t snap(uint32_t m){static const uint32_t k[]={48000,50000,60000,75000,90000,100000,120000,144000,165000,240000};for(uint32_t x:k)if(m>x*49/50&&m<x*51/50)return x;return m;}
int main(){
    // the two odd values A has registered are whole frames over the sleep
    assert(uint32_t(23*1000000000000ull/200048707)/2==57486&&uint32_t(25*1000000000000ull/200987249)/2==62193);
    std::mt19937 g(1);std::map<uint32_t,unsigned> old,neu;const int N=4000;
    for(int i=0;i<N;++i){Hw h;h.run(g()%9000000);const uint32_t late=g()%100<90?g()%300:g()%3000;
        const uint32_t c0=h.rd(Frame);const uint64_t t0=h.ns();h.us(200000+late);const uint32_t c1=h.rd(Frame);old[snap(uint32_t(uint64_t(c1-c0&CountMask)*1000000000000ull/(h.ns()-t0)))/2]++;
        h.preempt=0;uint32_t n=0;const uint32_t m=rateByEdges(h,n);assert(m>119000&&m<120500);neu[snap(m)/2]++;}
    unsigned bad=0;for(auto&x:old)if(x.first!=60000)bad+=x.second;assert(bad>N/100&&neu.size()==1&&neu.count(60000));
    printf("PASS refresh at boot, %d starts: build 49's way registers something other than 60 Hz in %.1f%% of them (e.g. %u mHz), edge to edge never\n",N,100.0*bad/N,old.begin()->first);
    Hw s;s.stopped=true;uint32_t n;assert(!rateByEdges(s,n));puts("PASS a scan that stands still is reported as such");
}
