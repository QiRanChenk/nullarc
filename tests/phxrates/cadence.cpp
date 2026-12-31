// The automatic cadence on synthetic loads and on the frame stream recorded on A at 21:27-21:29 (one flag per scanned frame:
// did WindowServer hand over a frame). A at full rate is the demand; at half rate two scans share one tick.
#define WJ_PANEL_LAB 1
#include "hw.h"
#include "wj_cadence.h"
#include <random>
struct Run {double full,served,raiseMs;uint32_t raises,drops,ticks,scans;};
static Run play(const std::vector<uint8_t>&d,uint32_t pin=0){
    Cadence c;if(pin)c.manual(pin);else c.start();size_t i=0;uint32_t acc=0,full=0,served=0,want=0,ticks=0;double first=-1;
    for(auto x:d)want+=x;
    while(i<d.size()){acc=0;for(uint32_t k=0;k<c.div&&i<d.size();++k,++i){acc+=d[i];full+=c.div==1;}served+=acc!=0;++ticks;c.tick(acc?1:0,1000000000ull+i*8349000ull);if(c.div==1&&first<0)first=i*8.349;}
    return {100.0*full/d.size(),want?100.0*served/want:100,first,c.raises,c.drops,ticks,uint32_t(d.size())};
}
static std::vector<uint8_t> every(uint32_t num,uint32_t den,uint32_t frames){std::vector<uint8_t> v;uint32_t a=0;for(uint32_t i=0;i<frames;++i){a+=num;v.push_back(a>=den);if(a>=den)a-=den;}return v;}
static void add(std::vector<uint8_t>&a,const std::vector<uint8_t>&b){a.insert(a.end(),b.begin(),b.end());}
int main(){
    assert(tickLine(13)==94&&tickLine(99)==24&&tickLine(97)==24&&tickLine(0)==97&&tickLine(UINT32_MAX)==97);
    bool s;for(uint32_t vs:{13u,99u})for(uint32_t e:{1u,2u})for(uint32_t l=0;l<VT;++l){const uint32_t at=tickLine(vs);const double x=l+toNextTick(l,VT,119775,s,at,e)/4911.0;assert(fabs(x-(at+VT*e+(s?VT:0)))<8);}
    assert(!toNextTick(5,VT,119775,s,VT,1)&&!toNextTick(5,VT,119775,s,24,3)&&!toNextTick(5,VT,119775,s,24,0));
    {   // a flip latches at line 84 with this firmware: seen by the tick at 94, missed at 24
        for(uint32_t at:{24u,94u}){Hw h;h.latchLine=84;Presenter p;const uint64_t B[3]={0x8012400000ull,0x8014800000ull,0x8016c00000ull};assert(p.arm(h,0x8000000000ull,B,2560,1600));uint32_t early=0;
            for(int k=0;k<500;++k){const uint64_t a=toNextTick(h.rd(Position)&0x7fff,VT,119750,s,at);h.run(a);if(p.poll(h)==Presenter::Waiting)++early;h.us(4000);while(p.poll(h)==Presenter::Waiting)h.us(100);assert(p.commit(h,p.freeBuffer()));}
            assert(at==24?early>=498:early==0);printf("     tick at line %u: %u of 500 frames were let go before the scan-out had them\n",at,early);}}
    puts("PASS tick line follows the firmware's VSTARTUP, half-rate ticks land on the same line two scans later");
    struct{const char*n;std::vector<uint8_t> d;double lo,hi;uint32_t maxRaise;}t[]={
        {"idle",every(0,1,12000),0,0,0},{"clock, caret",every(3,120,12000),0,0,0},{"24 fps",every(24,120,12000),0,0,0},{"30 fps",every(30,120,12000),0,0,0},{"60 fps for 100 s",every(1,2,12000),0,5,7},{"120 fps",every(1,1,12000),99,100,1},{"100 fps",every(100,120,12000),95,100,1}};
    for(auto&x:t){const auto r=play(x.d);printf("     %-16s %5.1f%% of the time at 120, %u raises, ticks %u for %u scans\n",x.n,r.full,r.raises,r.ticks,r.scans);assert(r.full>=x.lo&&r.full<=x.hi&&r.raises<=x.maxRaise);}
    {std::vector<uint8_t> v;for(int k=0;k<20;++k){add(v,every(1,1,240));add(v,every(3,120,240));}const auto r=play(v);printf("     scroll 2 s, rest 2 s: %.1f%% at 120, %u raises for 20 scrolls\n",r.full,r.raises);assert(r.raises==20&&r.full>45&&r.full<65);}
    {std::vector<uint8_t> v;for(int k=0;k<40;++k){add(v,every(1,1,120));add(v,every(3,120,90));}const auto r=play(v);printf("     scroll 1 s, rest 0.75 s: %u raises for 40 scrolls, %.1f%% of the frames served\n",r.raises,r.served);assert(r.raises>=39&&r.served>85);}
    {std::mt19937 g(7);uint32_t worst=0;for(int k=0;k<3000;++k){std::vector<uint8_t> v;const uint32_t p=g()%101;for(int i=0;i<2400;++i)v.push_back(g()%100<p);const auto r=play(v);worst=std::max(worst,r.raises);assert(r.raises>=r.drops&&r.raises-r.drops<=1);}printf("     random load, 3000 runs of 20 s: at most %u changes up\n",worst);assert(worst<=8);}
    puts("PASS automatic cadence: low rate for rest and for 24/30/60 fps, full rate for more, no flapping");
}
