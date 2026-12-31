// Presenter, scan-locked tick and frame recorder against the hardware model.
#define WJ_PANEL_LAB 1
#include "hw.h"
static const uint64_t B[3]={0x8012400000ull,0x8014800000ull,0x8016c00000ull}, Home0=0x8000000000ull;
static void only(Hw &h,std::set<uint32_t> ok){for(auto k:h.written)assert(ok.count(k));}
int main(){
    {   // 120 latched flips a second, high word always before low, nothing else written
        Hw h;Presenter p;assert(p.arm(h,Home0,B,2560,1600)&&!h.writes);
        const uint32_t f0=h.frame;unsigned sent=0;
        while(sent<600){assert(p.poll(h)!=Presenter::Failed);if(p.pend==Presenter::None){const int i=p.freeBuffer();assert(B[i]!=h.shown);assert(p.commit(h,i));++sent;}h.us(500);}
        while(p.pend!=Presenter::None){h.us(300);p.poll(h);}
        const uint32_t n=(h.frame-f0)&CountMask;
        assert(p.latched==600&&n>=600&&n<=603&&p.gap[0]==599);
        for(size_t i=0;i<h.order.size();i+=2)assert(h.order[i]==AddrHi&&h.order[i+1]==AddrLo);
        only(h,{AddrHi,AddrLo});
        printf("PASS 600 flips confirmed in %u scanned frames, no buffer reused while scanned or pending\n",n);
    }
    for(uint32_t scale:{0u,1u,2u}){   // all three rasters, at both frame lengths
        const uint32_t w=scale==0?2560:scale==1?2880:3840,ht=scale==0?1600:scale==1?1800:2400;
        for(bool slow:{false,true}){Hw h;h.r[ViewSize]=ht<<16|w;h.r[Pitch]=w-1;
            if(slow){h.eff=wj::Slow.clock;h.r[0x141]=wj::Slow.clock;h.ms(40);}
            Presenter p;assert(p.arm(h,Home0,B,w,ht));assert(p.commit(h,0));h.ms(slow?18:9);assert(p.poll(h)==Presenter::Latched&&h.shown==B[0]);
            assert(p.goHome(h,PAsked)&&h.shown==Home0&&p.state==POff);}
    }
    puts("PASS three rasters x two frame lengths, there and home again");
    {   // refusals write nothing
        const std::pair<Reg,uint32_t> bad[]={{Input,0x400},{Input,0x2000},{Input,UINT32_MAX},{Hubp,1},{FlipCtl,1},{FlipCtl,2},{FlipCtl,0x10},{FlipCtl,0x200},{FlipCtl,UINT32_MAX},
            {SurfCtl,1},{SurfVmid,1},{Lock,1},{ViewSize,0},{Pitch,0},{Master,0},{Stream,0},{VTotal,1},{HTotal,1},{Last,0},{AddrLo,0x1000}};
        for(auto k:bad){Hw h;h.r[k.first]=k.second;Presenter p;assert(!p.arm(h,Home0,B,2560,1600)&&!h.writes&&p.state==POff&&p.why!=PNone);}
        const uint64_t c[3][3]={{B[0],B[0],B[1]},{Home0,B[0],B[1]},{0x7012400000ull,B[0],B[1]}};
        for(auto &x:c){Hw h;Presenter p;assert(!p.arm(h,Home0,x,2560,1600)&&!h.writes);}
        printf("PASS %zu refused states and 3 refused address sets, no write\n",sizeof bad/sizeof *bad);
    }
    {   // faults: each stops flipping for good, names its reason, and home still works when the hardware does
        struct F{const char *n;PresentWhy why;std::function<void(Hw&)> f;bool home;};
        const F faults[]={{"never latches",PNotLatched,[](Hw&h){h.stuckFlip=true;},false},{"scan stopped",PNotLatched,[](Hw&h){h.stopped=true;},false},
            {"new sticky underflow",PUnderflow,[](Hw&h){h.r[Input]|=0x400;},true},{"current underflow",PUnderflow,[](Hw&h){h.r[Input]|=0x2000;},true},
            {"HUBP status changed",PUnderflow,[](Hw&h){h.r[Hubp]|=0x30000000;},true},{"address taken over",PLost,[](Hw&h){h.home(0x8010000000ull);},true},
            {"viewport changed",PView,[](Hw&h){h.r[ViewSize]=0x09600f00;},true},{"immediate flips",PControl,[](Hw&h){h.r[FlipCtl]|=2;},false}};
        for(auto &f:faults){Hw h;Presenter p;assert(p.arm(h,Home0,B,2560,1600));
            for(int i=0;i<5;++i){assert(p.commit(h,p.freeBuffer()));h.ms(9);p.poll(h);}
            assert(p.latched==5);f.f(h);
            for(int i=0;i<8&&p.state==PArmed;++i){(void)p.commit(h,p.freeBuffer());h.ms(9);if(h.stopped)h.t+=9000000;p.poll(h);}
            assert(p.state==PFault&&p.why==f.why&&p.faults==1&&p.latched<=6);
            const auto w=h.writes;assert(!p.commit(h,0)&&!p.arm(h,Home0,B,2560,1600)&&h.writes==w);
            assert(p.goHome(h,PAsked)==f.home&&p.state==PFault&&p.why==f.why);
            if(f.home)assert(h.shown==Home0&&p.direct()<0);
        }
        printf("PASS %zu faults stop flips for this boot; no later flip\n",sizeof faults/sizeof *faults);
    }
    {   // tick: free-running timer against the scan-locked one, 0.1%% clock error, up to 0.4 ms of lateness
        for(bool locked:{false,true}){Hw h;Presenter p;assert(p.arm(h,Home0,B,2560,1600));unsigned seed=7;uint64_t due=h.t+3000000;const uint32_t f0=h.frame;
            for(int k=0;k<6000;++k){
                if(h.t<due)h.run(due-h.t);seed=seed*1103515245+12345;h.run((seed>>16)%400*1000);
                if(p.poll(h)!=Presenter::Waiting){h.us(4200);assert(p.commit(h,p.freeBuffer()));}   // compose + copy, then flip
                bool sk;const uint64_t a=toNextTick(h.rd(Position)&0x7fff,(h.rd(Last)>>16),119750,sk);
                due=locked?h.t+a:due+8342000;
            }
            const double hz=double(p.latched)*119.75/((h.frame-f0)&CountMask);
            printf("     %s tick: %.1f confirmed frames/s, frame gaps %llu/%llu/%llu/%llu\n",locked?"scan-locked ":"free-running",hz,(unsigned long long)p.gap[0],(unsigned long long)p.gap[1],(unsigned long long)p.gap[2],(unsigned long long)p.gap[3]);
            if(locked)assert(hz>119.5&&p.gap[1]+p.gap[2]+p.gap[3]==0);else assert(hz<118);
        }
        bool s;assert(!toNextTick(1700,VT,119750,s)&&!toNextTick(5,1800,119750,s)&&!toNextTick(5,VT,0,s));
        for(uint32_t hz:{119775u,59888u})for(uint32_t l=0;l<VT;++l){const uint64_t a=toNextTick(l,VT,hz,s);const double x=l+a*(hz*1e-3*VT)/1e9;assert(a>0&&s==(VT-l+24<VT/3)&&fabs(x-(VT+24+(s?VT:0)))<6);}
        puts("PASS every scan position maps to line 24 of the next frame");
    }
    {   // recorder: counts pictures, is put back, and finds one bad frame although the sticky bit was set all along
        for(int kind=0;kind<4;++kind){Hw h;Presenter p;assert(p.arm(h,Home0,B,2560,1600));if(kind==3)h.r[Input]|=0x400;
            Scan s;std::vector<ScanRecord> log(ScanMax);h.ms(20);assert(s.begin(h,ScanMax,4000000000ull));h.ms(20);
            if(kind>=2)h.glitchAt=(h.frame+200)&CountMask;
            const uint32_t f0=h.frame;bool on=true;unsigned k=0;
            while(on){on=s.sample(h,log.data(),0,p.submitted,p.latched);h.us(3700);if(kind==1&&(++k%2)&&p.poll(h)!=Presenter::Waiting)p.commit(h,p.freeBuffer());}
            assert(s.head.stop==SDone&&h.r[CrcCtl]==0&&h.r[CrcAX]==0&&h.r[CrcBY]==0);
            const uint32_t frames=(h.frame-f0)&CountMask;assert(s.head.count>=frames*95/100);
            unsigned distinct=0;for(unsigned i=1;i<s.head.count;++i)distinct+=log[i].rg!=log[i-1].rg;
            if(kind==0)assert(!distinct);if(kind==1)assert(distinct>s.head.count*90/100);if(kind>=2)assert(distinct==2);
            only(h,{AddrHi,AddrLo,CrcCtl,CrcAX,CrcAY,CrcBX,CrcBY});

        }
        Hw h;Scan s;h.r[CrcCtl]=1;assert(!s.begin(h,10,1)&&!h.writes&&s.head.stop==SCrcTaken);
        Hw g;Scan q;ScanRecord r[4];assert(q.begin(g,4,1000000000));g.r[CrcCtl]=0x100011;while(q.sample(g,r,0,0,0))g.ms(4);assert(q.head.stop==SCrcTaken&&g.r[CrcCtl]==0x100011);
        puts("PASS recorder: still, moving, one bad frame, one bad frame with sticky 0x400 already set; foreign CRC user left alone");
    }
}
