// Where the flip surfaces lie and how they are scanned, as checks instead of assumptions. No IOKit.
#pragma once
#include "wj_aux.h"
namespace wj {
struct Raster { uint32_t w,h; };
constexpr Raster Rasters[3]={{2560,1600},{2880,1800},{3840,2400}};
constexpr uint64_t MiB=1ull<<20;
constexpr uint64_t SlotBytes=0x2400000, StockAt=0x10000000, FlipAt=StockAt+SlotBytes, FlipEnd=FlipAt+3*SlotBytes, TopReserve=32*MiB;
constexpr uint64_t bytesOf(Raster r){return uint64_t(r.w)*4*r.h;}
constexpr bool rasterFits(Raster r){return r.w%64==0 && bytesOf(r)<=SlotBytes && bytesOf(r)%64==0;}
static_assert(rasterFits(Rasters[0])&&rasterFits(Rasters[1])&&rasterFits(Rasters[2]),"64-pixel pitch steps, whole cache lines, inside one surface");
static_assert(bytesOf(Rasters[0])==16384000&&bytesOf(Rasters[1])==20736000&&bytesOf(Rasters[2])==36864000,"the three real frame sizes");
// Everything else this machine keeps in the carve-out: GOP frame at 0, firmware/rings/TMR below 0x5000000, the two
// external heads (phxfb2=1, phxfb3=1) 0x6000000..0xe000000, the scaled surface 0x10000000, the DMUB mailbox at the top.
struct Span { uint64_t at,end; };
constexpr Span Taken[]={{0,0x5000000},{0x6000000,0xe000000},{StockAt,StockAt+SlotBytes}};
constexpr bool apart(Span a,Span b){return a.end<=b.at||b.end<=a.at;}
constexpr bool clear(){for(auto &t:Taken)if(!apart(t,{FlipAt,FlipEnd}))return false;return bytesOf(Rasters[0])<=Taken[0].end;}
static_assert(clear(),"flip surfaces overlap something");
enum LayoutWhy : uint32_t { LOk, LSize, LAlign, LAperture, LAlias };
// size/mc/phys: what PhxBringup published. base/top/offset: DCN's own frame buffer location registers (16 MiB units),
// i.e. what HUBP0 really uses to turn an address into memory. Both views must name the same bytes.
inline LayoutWhy layout(uint64_t phys,uint64_t mc,uint64_t size,uint32_t base,uint32_t top,uint32_t offset){
    if(size<FlipEnd+TopReserve||size>(64ull<<30)) return LSize;
    if((mc&(16*MiB-1))||(phys&(16*MiB-1))||!mc||!phys) return LAlign;
    if(base==UINT32_MAX||top==UINT32_MAX||offset==UINT32_MAX||(base&0xffffff)>(top&0xffffff)) return LAperture;
    if(uint64_t(base&0xffffff)<<24!=mc||(uint64_t(top&0xffffff)+1)<<24<mc+FlipEnd) return LAperture;
    return uint64_t(offset&0xffffff)<<24==phys?LOk:LAlias;
}
// HUBP0 scans plain 32-bit pixels, linear, with the pitch of a raster we know.
template<class IO> inline bool scanFormat(IO &io,uint32_t w,uint32_t h){
    bool known=false; for(auto &r:Rasters) known|=r.w==w&&r.h==h;
    return known && (io.rd(SurfFormat)&0x7f)==8 && (io.rd(Tiling)&0x1f)==0 && (io.rd(Pitch)&0x3fff)==w-1 &&
           io.rd(ViewSize)==(h<<16|w) && io.rd(ViewStart)==0;
}
} // namespace wj
