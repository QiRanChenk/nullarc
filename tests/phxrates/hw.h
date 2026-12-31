// A behavioural model of OTG0 + HUBP0 + CRC0 for the windowed transaction, the presenter and the recorder.
// The timing generator counts lines and compares for the end of frame, so a total set below the current line runs away
// (as real counters do), and the three AMD update modes really differ. Every register access costs 1.3 us.
#pragma once
#include "wj_panel.h"
#include "wj_scan.h"
#include "wj_rate.h"
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <set>
#include <vector>
#if 1
namespace wj{constexpr uint32_t DbMode=0x03000000u,TrigRW=0x1f3f0fff,Selector=(2u<<16)|3u;}
#endif
using namespace wj;
enum Semantics { AnyTime, FrameStart, DpFrameStart };
struct Hw {
    std::map<uint32_t,uint32_t> r;
    std::array<uint8_t,0x601> dpcd{}; std::array<uint8_t,256> edid{}; std::vector<unsigned> fifo,reply; unsigned offset=0,idx=0;
    Semantics sem=AnyTime;
    uint64_t t=1000000, frac=0; uint32_t line=500, frame=0xfffff0, total=VT; bool runaway=false; uint32_t runaways=0;
    uint32_t aMin=0,aMax=0,aCtl=0;                         // what the generator is acting on
    uint64_t shown=0,armed=0; bool pending=false,stuckFlip=false,stopped=false; uint32_t masked=0; bool irqOff=false;
    std::set<uint32_t> written; std::vector<uint32_t> order; uint32_t writes=0;
    bool ignoreMsa()const{return dpcd[0x107]&0x80;}
    bool scaler=false;                                      // the driver's own scaler writes, only under the OTG lock
    uint32_t blankFrames=0;                                 // long frames sent to a sink that still follows the MSA
    std::function<uint32_t(uint64_t)> picture=[](uint64_t a){return uint32_t(a>>16)*2654435761u;};
    uint32_t crc=0; uint32_t latchLine=6; uint32_t glitchAt=0; bool sticky=false; uint32_t preempt=0; // us stolen before an unmasked write
    uint32_t smiUs=0,smiAt=0,ctlWrites=0,overruns=0; bool smiAfter=false,smiTwice=false;  // a stall no driver can mask, before (or after) the n-th selector write
    std::vector<uint64_t> shownLog;
    std::function<void(Hw&,uint32_t)> onRead;
    // the pixel clock, the encoder, the panel and its light, with the registers read on A
    enum Fault { None, StreamStuck, StreamOff, ClockLost, NoEffect, Hangs, HangsBack, No60, NoReturn, Under60, UnderChange, AuxDead, LampStuck, LampOff, Drops60 } fault=None;
    uint32_t eff=554880000; bool stream=true,slowEver=false,lit60=false; uint64_t liveSince=0; uint32_t litBad=0,clears=0,unsafe=0,dtoWrites=0,litSlow=0,at60=0; int killAfter=-1;
    bool lit(){return r[0x63d9]>>31&&(r[0x63d9]&0xffff);}
    bool slow()const{return eff!=wj::Fast.clock;}
    bool sinkOk()const{return stream&&!stopped&&!(slow()&&(fault==No60||(fault==Drops60&&litSlow>60)))&&!(!slow()&&slowEver&&fault==NoReturn);}
    Hw(){
        const std::pair<uint32_t,uint32_t> live[]={          // as the firmware of the WUJIE15XA leaves them
            {0x4f8a,0},{0x4fea,0xa9f},{0x4feb,0x700a70},{0x4fec,0x200000},{0x4fed,0},{0x4fef,0x6a3},{0x4ff0,0},{0x4ff1,0},{0x4ff2,0},
            {0x4ff3,0},{0x4ff6,0x6106a1},{0x4ff7,0x60000},{0x4ff8,1},{0x4ff9,0},{0x5001,0x11201},{0x5004,0},{0x501b,0},{0x504a,0},
            {0x140,0x1090},{0x141,0x2112cc00},{0x142,0x23c34600},{0x5045,0x10101},{0x55cd,0x3f000000},{0x55cb,3},{0x55d0,0x100},{0x55d1,0x8000},{0x55d2,0x8385},{0x55de,0x101ff10},{0x5551,0x1d},{0x5571,0x100},{0x4d14,0x30},{0x4d1b,0},{0x3b06,0},{0x3b1d,0},{0x63d9,0xc0004e20},{0x63dc,0x80000000},{0x6445,0},{0x6448,0x80000000},{0x5d90,0},{0x5d91,0},{0x5d92,0},{0x53dc,0},{0x53e4,0},{0x5081,0},{0x5101,0},
            {0x504e,0},{0x5051,0},{0x5058,0x7fff},{0x505a,0x6a40000},{0x5410,0x1040101},{0x5411,0xa0000},{0x5412,0},{0x5413,0},
            {0x5414,0},{0x5416,0},{0x55cc,0x10201},{0x560c,0xaa006a4},{0x560d,0x700061},{0x560e,0x208006},{0x560f,0xa000640},
            {0x3aaa,0x06400a00},{0x3ab3,0x000f1000},{0x3ac7,0x9ff},{0x3ac9,0},{0x3ada,0},{0x3adb,0x04100000},
            {0x3935,0x8000},{0x3936,0x817f},{0x3937,0x100},{0x3aa5,8},{0x3aa7,0x80},{0x3aa9,0},{0x5046,13},{0x39ed,0x86a10000},{0x5028,0},{0x5029,0},{0x502a,0},{0x502b,0},{0x502c,0},{0x4d01,0xd100}};
        for(auto &k:live) r[k.first]=k.second;
        dpcd[0]=0x14;dpcd[1]=0x14;dpcd[2]=0xc4;dpcd[7]=0xc0;dpcd[0x100]=0x14;dpcd[0x101]=0x84;dpcd[0x107]=0x10;dpcd[0x600]=1;
        dpcd[0x202]=dpcd[0x203]=0x77;dpcd[0x204]=1;dpcd[0x205]=5;memcpy(edid.data(),panelBytes,256);
        home(0x8000000000ull);
    }
    void home(uint64_t a){r[AddrHi]=uint32_t(a>>32);r[AddrLo]=uint32_t(a);shown=armed=a;}
    void load(){aMin=r[VMin];aMax=r[VMax];aCtl=r[VCtl];}
    uint32_t target() const {return (aCtl&3)==3&&aMax?(aMax&0x7fff):0x6a3;}
    void tickLine(){
        if(sem==AnyTime&&!(r.at(Buffer)&DbMode)) load();
        if(line==target()){                                   // equality, like a counter
            total=line+1; r[Last]=total<<16; line=0; frame=(frame+1)&CountMask; runaway=false;
            if(sem!=AnyTime||(r[Buffer]&DbMode)) load();
            if(total>VT&&!ignoreMsa()) ++blankFrames;
            const uint32_t v=picture(shown)^(glitchAt&&frame==glitchAt?0x1234567u:0); if(r[CrcCtl]&1) crc=v;
            if(glitchAt&&frame==glitchAt&&sticky) r[Input]|=0x400;
            shownLog.push_back(shown);
            if(!(r[Stream]&1)&&fault!=StreamStuck) stream=false;
            if((r[Stream]&1)&&!stream&&(r[0x5571]&0x100)&&(r[0x5551]&1)&&!(r[0x55cd]&1)&&fault!=StreamOff){stream=true;liveSince=t;}
            if(fault==Under60&&slow()) r[Input]|=0x2400;
            if(slow()){++at60;if(lit())++litSlow;}
            if(lit()&&!sinkOk()) ++litBad;
        } else if(++line>=0x8000){line=0;} else if(line>target()&&!runaway){runaway=true;++runaways;}
        if(line==2*VT)++overruns;                               // past even the longer frame: nothing ends it any more
        if(line==latchLine&&pending&&!stuckFlip){shown=armed;pending=false;}
    }
    bool settled(){
        return !pending&&!runaway&&total==VT&&target()==0x6a3&&line<VT&&stream==((r[Stream]&1)!=0)&&!(r[CrcCtl]&1)&&!glitchAt&&fault!=Under60&&fault!=Drops60;}
    void run(uint64_t ns){
        t+=ns; if(stopped) return;
        if(!stream)r[0x55d2]=0;else if(t-liveSince>240000000ull)r[0x55d2]=uint32_t(uint64_t(eff)*0x8000/540000000);dpcd[0x205]=sinkOk()?5:0;
        frac+=ns*VT*uint64_t(slow()?59888:119775);
        // A long wait in a settled state: whole frames at once, the last three line by line. Same counters as stepping.
        const uint64_t lines=frac/1000000000000ull;
        if(lines>12*VT&&settled()){const uint64_t n=lines/VT-3;frac-=n*VT*1000000000000ull;frame=uint32_t(frame+n)&CountMask;if(slow()){at60+=uint32_t(n);if(lit())litSlow+=uint32_t(n);}if(lit()&&!sinkOk())litBad+=uint32_t(n);}
        while(frac>=1000000000000ull){frac-=1000000000000ull;tickLine();}
    }
    uint32_t rd(Reg k){
        run(1300); if(onRead) onRead(*this,k);
        switch(uint32_t(k)){
        case Frame:return frame; case Position:return 0x100u<<16|line;
        case EarlyLo:return uint32_t(shown); case EarlyHi:return uint32_t(shown>>32);
        case Stream:return (r[k]&~0x10000u)|(stream?0x10000:0); case Master:case 0x5045:return (r[k]&~0x10000u)|(stopped?0:0x10000);
        case FlipCtl:return r[FlipCtl]|(pending?FlipPending:0);
        case CrcRG:return crc; case CrcB:return crc*7u;
        case Data:return idx<reply.size()?reply[idx++]<<8:UINT32_MAX;
        }
        auto i=r.find(k); assert(i!=r.end()); return i->second;
    }
    void wr(Reg k,uint32_t v){
        if(!irqOff&&preempt) run(1000ull*preempt);
        run(1300); written.insert(k); order.push_back(k); ++writes;
        switch(uint32_t(k)){
        case AddrHi:r[k]=v;return;
        case AddrLo:r[k]=v;armed=address(r[AddrHi],v);pending=true;return;
        case VCtl:{const bool hit=smiUs&&(++ctlWrites==smiAt||(smiTwice&&ctlWrites==smiAt+1));if(hit&&!smiAfter)run(1000ull*smiUs);r[k]=v;if(hit&&smiAfter)run(1000ull*smiUs);return;}
        case VMin:case VMax:r[k]=v;return;
        case Trig:r[k]=v&TrigRW;return;
        case CrcCtl:case CrcAX:case CrcAY:case CrcBX:case CrcBY:r[k]=v;return;
        case Lock:if(!scaler)break;r[k]=v?0x101:0;return;
        case Arb:r[k]=(v&0x10000)?4:0;return;
        case Int:r[Status]=0;return;
        case 0x141:unsafe+=stream||lit();++dtoWrites;if(fault==ClockLost)return;if(v!=wj::Fast.clock)slowEver=true;if((fault==Hangs&&v!=wj::Fast.clock)||(fault==HangsBack&&v==wj::Fast.clock))stopped=true;if(fault==UnderChange)r[Input]|=0x400;r[k]=v;if(fault!=NoEffect)eff=v;return;
        case Stream:unsafe+=!(v&1)&&lit()&&fault!=LampStuck;r[k]=v;return;
        case 0x55cd:case 0x5551:case 0x5571:case 0x55cb:case 0x55de:case 0x5d90:case 0x5d91:case 0x5d92:r[k]=v;return;
        case 0x63d9:if((fault==LampStuck&&!(v&0xffff))||(fault==LampOff&&(v&0xffff)))return;r[k]=v;if(slow()&&lit())lit60=true;return;
        case 0x63dc:r[k]=v&~0x100u;return;
        case Data:if(v&1)idx=0;else fifo.push_back((v>>8)&255);return;
        case Go:aux(v);return;
        }
        if(scaler&&((k>=0x41b0&&k<0x41e0)||(k>=0x3aa9&&k<=0x3ab0)||k==0x3ac7)){assert(r[Lock]==0x101);r[k]=v;return;}
        printf("unexpected write %x\n",unsigned(k)); assert(false);
    }
    void aux(uint32_t v){
        if(!(v&1)){fifo.clear();return;}
        assert(r[Arb]==4&&fifo.size()>=3); reply={0}; if(fault==AuxDead&&!lit()){r[Status]=0x201;return;}
        if(fifo.size()>=4){
            const unsigned op=fifo[0]>>4,a=((fifo[0]&15)<<16)|(fifo[1]<<8)|fifo[2],n=fifo[3]+1;
            if(op==4)offset=fifo[4]; else if(op==1)for(unsigned i=0;i<n;++i)reply.push_back(edid.at(offset++));
            else{assert(op==9);for(unsigned i=0;i<n;++i)reply.push_back(dpcd.at(a+i));}
        }
        r[Status]=1u|unsigned(reply.size())<<24;
    }
    uint64_t ns(){return t;}
    void us(unsigned n){run(1000ull*n);}
    void ms(unsigned n){run(1000000ull*n);}
    bool mask(){const bool was=!irqOff;irqOff=true;++masked;return was;}
    void unmask(bool was){if(was)irqOff=false;}
};
