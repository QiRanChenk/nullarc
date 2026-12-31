// DESKTOP CADENCE. The panel is always scanned 120 times a second; nothing here touches its timing. This decides on how
// many of those scans WindowServer gets a tick: every one (120) or every second one (60). It is not a 60 Hz display mode
// and must not be shown as one.
#pragma once
#include <stdint.h>
namespace wj {
// Fetching for a frame starts VSTARTUP lines before the active area (line 97 after vsync), and a new surface address is
// taken over there. The firmware of this machine uses 13, i.e. line 84; Linux uses 99, i.e. before line 0.
constexpr uint32_t ActiveLine=97;
inline uint32_t tickLine(uint32_t vstartup){
    if(vstartup==0||vstartup>200) return ActiveLine;                    // not a sane reading: right before the first active line
    const uint32_t start=vstartup>=ActiveLine?0:ActiveLine-vstartup;
    const uint32_t at=start+10;
    return at<24?24:at;
}
struct Cadence {
    enum : uint32_t { Full=1, Half=2 };
    uint32_t div=Half; bool automatic=false;
    uint32_t raises=0,drops=0;
    // policy state, counted in ticks
    uint32_t recent=0,seen=0,window=0,busy=0,quiet=0; uint64_t holdUntil=0,hold=0;
    static constexpr uint64_t Sec=1000000000ull;
    void clear(){recent=seen=window=busy=quiet=0;}
    void manual(uint32_t d){automatic=false;div=d;clear();hold=holdUntil=0;}
    void start(){automatic=true;div=Half;clear();hold=holdUntil=0;}
    // Once per tick, with the number of frames WindowServer handed over since the last one. Returns the divisor from now on.
    uint32_t tick(uint32_t frames,uint64_t now){
        if(!automatic) return div;
        const bool hit=frames!=0;
        if(div==Half){
            // Up: 10 of the last 12 half-rate ticks (0.2 s) carried a frame, the content may want more than 60.
            recent=(recent<<1|(hit?1u:0u))&0xfff; if(seen<12) ++seen;
            const uint32_t n=uint32_t(__builtin_popcount(recent));
            quiet=n<=3?quiet+1:0;
            if(quiet>=30) hold=holdUntil=0;                             // half a second of rest: whatever did not need 120 is over
            if(seen==12&&n>=10&&now>=holdUntil){div=Full;++raises;clear();}
            return div;
        }
        // Down: less than 65 % of the full-rate ticks used over half a second. 60 fps content uses half of them.
        ++window; busy+=hit;
        if(window>=60){
            if(busy*100<window*65){
                // Rest (a fifth or less) may end at any time, the next scroll gets 120 again at once. Content that keeps
                // using about half the ticks is 60 fps material: wait longer each time before asking again (2, 4 .. 32 s).
                if(busy*5<=window) hold=0; else hold=hold?(hold<16*Sec?hold*2:32*Sec):2*Sec;
                holdUntil=now+hold; div=Half; ++drops; clear();
                return div;
            }
            window=busy=0;
        }
        return div;
    }
};
// The rates macOS files under "0 Hz, unspecified" for a panel without detailed timing (CoreDisplay, IOFBBuildModeList).
// Outside of it, a mode at least 3840 wide and above 119 Hz is no longer taken as the native size and the 1x entries above
// the next smaller one disappear. The table therefore keeps the stock value; the tick does not depend on it.
constexpr bool unspecifiedRate(uint32_t milliHz){return milliHz>57500&&milliHz<=62500;}
} // namespace wj
