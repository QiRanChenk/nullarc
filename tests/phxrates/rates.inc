// The driver's own code for 60 and 120 Hz as display modes, as start, WindowServer, the menu-bar program and the watch drive it.
    using Args=std::map<std::string,std::string>;
    auto boot=[](const char*state,int scale,Args a=Args{{"phxvbldiv","2"}}){nv=state;Rig *r=new Rig(a);if(scale>=0)assert(!r->f.setDisplayMode(scale?4:2,0));return r;};
    auto secs=[](Rig &r,double s,bool here=false){for(double t=0;t<s;t+=1){if(here)r.f.labCommand(11);r.f.sim.ms(1000);++gSub;r.f.labTick();}};
    auto rig=[&](int scale){Rig *r=boot("",scale);secs(*r,61);assert(r->f.fHealthy&&nv.empty()&&!r->f.labCommand(11));r->frame();return r;};
    auto sane=[](Rig &r){assert(!r.f.sim.litBad&&!r.f.sim.unsafe&&!r.f.sim.written.count(0x6445)&&!r.f.sim.written.count(0x6448));for(auto k:{Input,Hubp,Master,VTotal,VMin,VMax,VCtl,Msa1})assert(!r.f.sim.written.count(k));};
    struct Row{int id;uint32_t w,h,fl;int hz;uint32_t tf;bool operator==(const Row&o)const{return id==o.id&&w==o.w&&h==o.h&&fl==o.fl&&hz==o.hz&&tf==o.tf;}};
    auto table=[](PhxAMDFB &f){std::vector<Row> v;int ids[8]={};const int n=f.getDisplayModeCount();f.getDisplayModes(ids);for(int i=0;i<n;++i){IODisplayModeInformation m{};IOTimingInformation q{};IOPixelInformation p{};assert(!f.getInformationForDisplayMode(ids[i],&m)&&!f.getTimingInfoForDisplayMode(ids[i],&q)&&!f.getPixelInformation(ids[i],0,0,&p)&&p.activeWidth==m.nominalWidth);v.push_back({ids[i],m.nominalWidth,m.nominalHeight,m.flags,m.refreshRate,q.flags});}return v;};
    auto now=[](Rig &r){int c,d;r.f.getCurrentDisplayMode(&c,&d);return c;};
    auto id=[](int x){return x<0?1:x==0?2:4;};
    auto evs=[](PhxAMDFB&f){std::vector<std::array<unsigned,4>> v;const unsigned n=unsigned(f.props["WJEvents"]);for(unsigned i=n>16?n-16:0;i<n;++i){const uint64_t e=f.props["WJEvent"+std::to_string(i&15)];v.push_back({unsigned(e>>28)&15,unsigned(e>>24)&15,unsigned(e>>12)&0xfff,unsigned(e)&0xfff});}return v;};
    // the desktop's tick, counted against the scan; the mode, the registered rate and the tick have to agree at any time
    auto desk=[&](Rig&r,int hz){auto&f=r.f;const double t=1e9/double(f.fFrameNs);if(!(t>hz*.99&&t<hz*1.01&&f.cadenceNow()==hz&&f.fRefreshMilliHz==(hz==60?59888u:119775u)&&((now(r)&0x100)!=0)==(hz==60)))return false;uint64_t miss=0;const uint64_t n=f.tickFromScan(miss);return n>2000000&&n<25000000;};
    auto at60=[&](Rig&r,int x){assert(!r.f.setDisplayMode(id(x)|0x100,0)&&r.f.fLow&&r.f.sim.slow()&&r.f.sim.lit());};
    std::vector<Row> stockTable,full;{nv="off";Rig s(A{{"phxvbldiv","2"}});stockTable=table(s.f);assert(stockTable.size()==3&&!s.f.fRateGate&&!s.f.fPace&&!s.f.sim.writes&&s.f.setDisplayMode(0x101,0)!=0);}
    {Rig&r=*boot("",-1);full=table(r.f);assert(full.size()==6);for(int i=0;i<3;++i){const Row&s=stockTable[i],&a=full[i],&b=full[i+3];assert(a.id==s.id&&b.id==(s.id|0x100)&&a.w==s.w&&b.w==s.w&&a.h==s.h&&a.fl==s.fl&&b.fl==s.fl&&!a.tf&&!b.tf&&a.hz==int((119775ull<<16)/1000)&&b.hz==int((59888ull<<16)/1000));}
        assert(!r.f.sim.writes&&!r.f.notified&&desk(r,120)&&now(r)==1);delete &r;}
    puts("PASS listed from the start: 60 and 120 Hz in every raster, no register written, macOS told nothing later");
    {   // the mark in NVRAM
        struct{const char*was;bool offer;const char*during,*after;}c[]={{"",true,"run0",""},{"run0",false,"fail1","fail1"},{"fail1",true,"run1",""},{"run1",false,"fail2","fail2"},{"fail2",false,"fail2","fail2"},{"off",false,"off","off"},{"nonsense",false,"nonsense","nonsense"},{"run01",false,"run01","run01"},{"?",false,"?","?"}};
        for(auto&k:c){Rig&r=*boot(k.was,-1);assert(r.f.fRateGate==k.offer&&(r.f.getDisplayModeCount()==6)==k.offer&&nv==k.during);if(k.offer)secs(r,59);assert(nv==k.during);if(!k.offer)assert(table(r.f)==stockTable&&!r.f.sim.writes&&!r.f.fPace&&r.f.labCommand(2)==ENXIO&&r.f.labCommand(11)==ENXIO);secs(r,3);assert(nv==k.after);delete &r;}
        nvDead=true;{Rig&r=*boot("",-1);assert(!r.f.fRateGate&&table(r.f)==stockTable);delete &r;}nvDead=false;
        std::string seq;nv="";for(int i=0;i<6;++i){Rig r(A{{"phxvbldiv","2"}});seq+=r.f.fRateGate?'1':'0';}assert(seq=="101000"&&nv=="fail2");
        nv="";{Rig r(A{{"phxvbldiv","2"}});secs(r,70);}{Rig r(A{{"phxvbldiv","2"}});assert(r.f.fRateGate);r.f.fBlDark=true;secs(r,200);assert(nv=="run0");r.f.fBlDark=false;secs(r,61);assert(nv.empty());}
        nv="";{const SInt64 keep=gSub;gSub=0;Rig r(A{{"phxvbldiv","2"}});for(int i=0;i<200;++i){r.f.sim.ms(1000);r.f.labTick();}assert(nv=="run0");gSub=keep+1;}
        nv="";{Rig r(A{{"phxvbldiv","2"},{"-phxratesoff","1"}});assert(!r.f.fRateGate&&nv.empty()&&table(r.f)==stockTable&&!r.f.sim.writes);}
        nv="";{Rig r(A{});assert(!r.f.fRateGate||r.f.fMenu);}
        puts("PASS start protection: a boot that never ran well for a minute makes the next one build 49's, twice in a row ends it; off, damaged, unreadable or unwritable NVRAM and the boot argument: not offered");}
    {   // off and on again
        Rig&r=*rig(1);at60(r,1);assert(!r.f.labCommand(4)&&nv=="off"&&!r.f.fLow&&!r.f.sim.slow()&&r.f.sim.lit()&&table(r.f)==full&&desk(r,60));secs(r,30,true);assert(!r.f.fLow&&nv=="off");assert(!r.f.setDisplayMode(4,0)&&!r.f.setDisplayMode(0x104,0)&&!r.f.fLow&&desk(r,60));delete &r;
        {Rig q(A{{"phxvbldiv","2"}});assert(!q.f.fRateGate&&!q.f.labCommand(5)&&nv.empty());}{Rig q(A{{"phxvbldiv","2"}});assert(q.f.fRateGate&&!q.f.labCommand(4)&&nv=="off");secs(q,70);assert(nv=="off"&&!q.f.labCommand(5)&&nv.empty());}
        puts("PASS off: panel to 120 at once, nothing offered from the next start, a boot that proves itself does not undo it; on again");}
    for(int x:{-1,0,1}){Rig &r=*boot("",x);auto&f=r.f;const int w=f.sim.dtoWrites;           // before the boot has proved itself, then without anybody, then with
        assert(!f.setDisplayMode(id(x)|0x100,0)&&now(r)==(id(x)|0x100)&&desk(r,60)&&!f.fLow);r.frame();r.check();secs(r,30);assert(!f.fLow&&f.sim.dtoWrites==unsigned(w));secs(r,60);assert(f.fHealthy&&!f.fLow&&f.sim.dtoWrites==unsigned(w)&&desk(r,60));
        secs(r,2,true);assert(f.fLow&&f.sim.slow()&&f.sim.lit()&&desk(r,60)&&f.fXCur==x);secs(r,300);assert(f.fLow);
        const uint32_t f0=f.sim.frame;const uint64_t t0=f.sim.t;for(int i=0;i<90;++i){r.frame();f.sim.ms(8);if(i%45==44)f.labTick();}const double hz=double((f.sim.frame-f0)&CountMask)*1e9/double(f.sim.t-t0);assert(hz>58.4&&hz<61.4);r.check();
        for(int i=0;i<20;++i){assert(!f.setDisplayMode(id(x),0)&&!f.fLow&&!f.sim.slow()&&desk(r,120)&&f.fXCur==x);f.labTick();f.sim.us(937*i);r.frame();assert(!f.setDisplayMode(id(x)|0x100,0)&&f.fLow&&desk(r,60)&&f.fXCur==x);f.labTick();}
        r.check();for(int m:{0x104,0x102,0x101,4,0x102,1,0x104}){const int want=m&0xff;assert(!f.setDisplayMode(m,0)&&now(r)==m&&f.fXCur==(want==1?-1:want==2?0:1)&&f.sim.slow()==((m&0x100)!=0)&&desk(r,m&0x100?60:120));f.labTick();r.frame();r.check();}
        assert(table(f)==full&&!f.notified&&!f.fRate.locked);sane(r);delete &r;}
    puts("PASS a 60 Hz mode is always accepted: desktop at 60 at once, panel at 60 once the boot has proved itself and the session has begun, and it stays without anybody's answer; 20 round trips and every raster change; list unchanged, macOS never told to read it again");
    {   // a picture only a person can see is wrong: 120 by command, and every start at 120 whatever macOS brings back
        Rig&r=*rig(1);auto&f=r.f;at60(r,1);assert(!f.labCommand(120)&&!f.fLow&&!f.fRate.locked);secs(r,300,true);assert(!f.fLow&&desk(r,60));assert(!f.setDisplayMode(4,0));at60(r,1);
        for(int c:{0,1,2,3,10,60,-1})assert(f.labCommand(c)==EINVAL);assert(f.fLow);delete &r;
        Rig&q=*boot("",1);assert(!q.f.setDisplayMode(0x104,0));secs(q,600);assert(q.f.fHealthy&&!q.f.fLow&&!q.f.sim.dtoWrites&&desk(q,60));      // no session: login window, or no program
        assert(!q.f.setDisplayMode(4,0)&&!q.f.labCommand(11));secs(q,5);assert(!q.f.fLow&&!q.f.sim.dtoWrites);assert(!q.f.setDisplayMode(0x104,0)&&q.f.fLow);secs(q,600);assert(q.f.fLow&&!q.f.fRate.locked);sane(q);delete &q;
        puts("PASS nobody is asked and nothing runs out: ten minutes at 60 Hz; 120 by command holds until 60 is chosen again; after a start the panel stays at 120 until the session has set its rate");}
    const char*fn[]={"","stream never ends","stream stays off","clock write lost","clock without effect","clock hangs the scan","return hangs the scan","panel refuses 60","panel does not come back","underflow at 60","underflow at the change","AUX dies once dark","light does not go out","light does not come back","link drops while shown"};
    for(int stage=1;stage<3;++stage)for(int k=1;k<=Hw::Drops60;++k){Rig&r=*rig(1);auto&f=r.f;auto&h=f.sim;if(stage==2){at60(r,1);h.slowEver=true;}else h.slowEver=false;
        h.fault=Hw::Fault(k);int rc=0;rc=f.setDisplayMode(stage==1?0x104:4,0);if(!rc&&stage==1)secs(r,3,true);
        secs(r,3,true);const bool lost=f.fRate.last==wj::RLost,dark=f.fRate.last==wj::RDark||lost;
        assert(!h.unsafe&&f.fXCur==1&&table(f)==full&&!f.notified&&((now(r)&0x100)!=0)==f.fAsk60);if(k!=Hw::Drops60&&!(stage==2&&k==Hw::No60))assert(!h.litBad);
        if(dark)assert(!h.lit()||k==Hw::LampStuck);if(f.fRate.locked&&!lost){secs(r,20,true);assert(!f.fLow);}
        if(!lost&&!h.stopped&&k!=Hw::ClockLost&&k!=Hw::NoEffect&&k!=Hw::LampStuck&&!f.fLow)assert(!h.slow());assert(!f.fLow||(h.slow()&&h.lit()&&h.sinkOk())||lost||k==Hw::LampStuck);
        printf("     %-9s %-26s %s%s\n",stage==1?"to 60":"back",fn[k],rc?"refused to macOS, ":"accepted, ",h.stopped?"DARK, scan-out gone: restart":lost?"DARK, clock stuck at 60: restart":dark?"DARK at 120 Hz scan":h.slow()?"60 Hz stays, lit":"120 Hz, lit");
        delete &r;}
    puts("PASS 14 faults going to 60 and coming back: never lit on an unchecked picture, 60 Hz over for this boot, raster and list kept");
    {   // screen off and on. relit 0: edpctl's rate table, 1: the firmware's way, 2: something else, 3: not at all, 4: the table does not say 5.4
        for(int how=0;how<4;++how)for(int relit=0;relit<5;++relit){Rig&r=*rig(1);auto&f=r.f;auto&d=f.sim.dpcd;d[0x1c]=relit==4?0x46:0x78;d[0x1d]=relit==4?0x50:0x69;at60(r,1);
            if(how==0)f.sim.r[0x63d9]&=~0xffffu;else if(how==1){f.fLidClosed=true;f.labReturn();}else if(how==2){f.labReturn();f.fBlDark=true;f.sim.r[0x63d9]&=~0xffffu;}else{gWsAsleep=true;}
            f.labTick();assert(!f.fLow&&!f.sim.slow()&&desk(r,60)&&now(r)==0x104);secs(r,40);assert(!f.fLow);
            if(relit==0||relit==4){d[0x100]=0;d[0x115]=6;}if(relit==2){d[0x100]=0xa;}if(relit==3)d[0x202]=0;
            f.fLidClosed=false;f.fBlDark=false;gWsAsleep=false;f.sim.r[0x63d9]=0xc0004e20;const unsigned w=f.sim.dtoWrites;secs(r,7);assert(!f.fLow&&f.sim.dtoWrites==w);secs(r,4);
            if(relit<2)assert(f.fLow);                                          // the firmware's link or edpctl's: by itself
            else assert(!f.fLow);
            if(relit==0){f.fBlDark=true;f.labReturn();secs(r,15);f.fBlDark=false;secs(r,11);assert(f.fLow);}
            if(relit>1){secs(r,90,true);assert(!f.fLow&&!f.fRate.locked&&f.sim.dtoWrites==w&&f.sim.lit());}
            assert(table(f)==full&&!f.notified&&f.fXCur==1&&desk(r,60)&&!f.setDisplayMode(4,0)&&desk(r,120));sane(r);delete &r;}
        puts("PASS brightness 0, lid, display sleep, WindowServer asleep x five ways back: modes stay listed, panel at 120 before the dark; back at 60 by itself on the firmware's link and on edpctl's, waits at 120 on any other");}
    {   // a wake from hibernation: every register gone, then the firmware's own state again
        Rig&r=*rig(1);auto&f=r.f;at60(r,1);f.labReturn();f.fBlDark=true;assert(!f.sim.slow());auto keep=f.sim.r;for(auto&k:f.sim.r)if(k.first<0x3a00||k.first>0x3b00)if(k.first!=0x140)k.second=0;f.sim.r[wj::Buffer]=0;secs(r,3);const unsigned w=f.sim.dtoWrites;f.fBlDark=false;secs(r,20,true);assert(!f.fLow&&f.sim.dtoWrites==w&&!f.fRate.locked);
        f.sim.r=keep;secs(r,20,true);assert(f.fLow&&table(f)==full&&!f.notified);delete &r;
        puts("PASS registers gone after hibernation: nothing written until the firmware's state is back, then 60 Hz again");}
    {   // an external monitor
        Rig&r=*rig(1);auto&f=r.f;at60(r,1);f.external=true;f.labTick();assert(!f.fLow&&desk(r,60)&&!f.fRate.locked);secs(r,30,true);assert(!f.fLow&&table(f)==full);f.external=false;secs(r,11);assert(f.fLow);sane(r);delete &r;
        puts("PASS an external monitor keeps the panel at 120, 60 again without it");}
    {struct{uint32_t k,v;}bad[]={{0x3ab3,0xe0000},{0x3b06,0x75a5},{0x4f8a,0x400},{0x3ab3,0x100f1000},{0x142,0x23b21790},{0x140,0x1080},{0x55d0,0},{0x5081,1},{0x53e4,0x10},{0x504a,0x101},{0x6445,0x80000000}};
        for(auto&b:bad){Rig&r=*rig(-1);const uint32_t was=r.f.sim.r[b.k];r.f.sim.r[b.k]=b.v;assert(!r.f.setDisplayMode(0x101,0)&&!r.f.fLow&&!r.f.sim.dtoWrites&&r.f.sim.stream&&r.f.sim.lit()&&desk(r,60));secs(r,100,true);assert(!r.f.sim.dtoWrites&&!r.f.fRate.locked&&r.f.fTries<=5);r.f.sim.r[b.k]=was;assert(!r.f.setDisplayMode(1,0));at60(r,-1);r.f.sim.r[0x504a]=0;delete &r;}
        for(auto d:{std::pair<int,int>{0x101,0x82},{0x107,0x90},{0x170,1},{0x202,0x70},{0x600,2}}){Rig&r=*rig(-1);r.f.sim.dpcd[d.first]=uint8_t(d.second);assert(!r.f.setDisplayMode(0x101,0)&&!r.f.fLow&&!r.f.sim.dtoWrites);secs(r,60,true);assert(!r.f.sim.dtoWrites);delete &r;}
        puts("PASS 16 unproven states: panel stays at 120 without a write, desktop 60, at most 5 tries, works once the state is right");}
    {   // the check that waited for the lock, and real faults behind the switch
        int lost=0;for(int us=0;us<40000;us+=500)for(int x:{-1,0,1}){Rig&r=*rig(x);at60(r,x);r.f.sim.us(us);r.f.labTick();lost+=!r.f.fLow;delete &r;}assert(!lost);
        for(auto k:{std::pair<int,unsigned>{Hw::Under60,4},{Hw::Drops60,6}}){Rig&r=*rig(0);auto&f=r.f;at60(r,0);f.sim.fault=Hw::Fault(k.first);f.sim.ms(1300);f.labTick();assert(!f.fLow&&!f.sim.slow()&&f.fRate.locked&&f.fWhy==k.second&&f.fXCur==0&&table(f)==full&&desk(r,60)&&evs(f).back()[0]==3&&evs(f).back()[1]==k.second);delete &r;}
        {Rig&r=*rig(1);auto&f=r.f;at60(r,1);const uint32_t still=f.sim.frame;f.sim.onRead=[&](Hw&h,uint32_t){h.frame=still;};f.labTick();assert(f.fRate.locked&&!f.sim.lit()&&f.fWhy==3);f.sim.onRead=nullptr;delete &r;}
        {Rig&r=*rig(1);auto&f=r.f;at60(r,1);f.sim.r[0x3b06]=1;f.labTick();assert(f.fRate.locked&&f.fWhy==5&&!f.sim.slow());delete &r;}
        puts("PASS a check right after the switch keeps 60 Hz (240 of 240); underflow, lost link, scan standing still, changed timing end it with the reason on record");}
    {Rig&r=*rig(1);r.f.sim.onRead=[&](Hw&h,uint32_t){static bool once=false;if(!once&&!h.stream){once=true;r.f.backlightWrite(100);assert(!h.lit());}};at60(r,1);r.f.sim.onRead=nullptr;assert((r.f.sim.r[0x63d9]&0xffff)==100*0x4e20/320);sane(r);delete &r;}
    puts("PASS a brightness key during the dark half second waits for the picture");
    {std::mt19937 g(7);unsigned lit60=0;for(int n=0;n<60;++n){Rig&r=*rig(int(g()%3)-1);auto&f=r.f;f.sim.dpcd[0x1c]=0x78;f.sim.dpcd[0x1d]=0x69;const int all[]={1,2,4,0x101,0x102,0x104};
        for(int i=0;i<60;++i){switch(g()%8){case 0:case 1:{const int m=all[g()%6];assert(!f.setDisplayMode(m,0)&&now(r)==m);break;}case 2:f.labCommand(11);break;case 3:if(!f.fBlDark&&g()%2)break;f.fBlDark=!f.fBlDark;if(f.fBlDark){f.labReturn();f.sim.r[0x63d9]&=~0xffffu;}else{if(g()%2){f.sim.dpcd[0x100]=0;f.sim.dpcd[0x115]=6;}f.sim.r[0x63d9]=0xc0004e20;}break;case 4:f.labCommand(120);break;case 5:if(!f.external&&g()%3)break;f.external=!f.external;break;default:secs(r,1+g()%24,g()%4!=0);}
            f.labTick();lit60+=f.fLow;assert(!f.fLow||(f.fAsk60&&!f.fBlDark&&!f.external));assert(f.fLow==f.sim.slow()&&table(f)==full&&!f.notified&&desk(r,f.fAsk60?60:120));}
        sane(r);delete &r;}
     printf("     %u of 3600 steps at 60 Hz\n",lit60);assert(lit60>3600/20);printf("PASS 60 random sessions of 60 steps (modes, screen off, monitor, waiting): list, mode, tick and scan always agree, %u steps at 60 Hz\n",lit60);}
    nv="off";
