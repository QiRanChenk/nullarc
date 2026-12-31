# Compiles the framebuffer's real mode, scaler, DRR and present code (cut out of phxfb.cpp and the .inc files) against
# the hardware model and drives it the way IOKit, WindowServer's display pipe and the sysctls do.
from pathlib import Path
import subprocess as sp, re, sys
root=Path(__file__).resolve().parent; p=root.parent.parent/'src/phxaccel/accel'; dest=Path(sys.argv[1]); dest.mkdir(exist_ok=True); fb=(p/'phxfb.cpp').read_text()
def cut(s,a,b): i=s.index(a); return s[i:s.index(b,i)]
inc=(p/'wj_fb.inc').read_text()
inc='using WJBus=TestBus;\n'+inc[inc.index('bool fPace='):]
inc=inc.replace('return {(volatile uint32_t *)fMmio->getVirtualAddress()};','return {&sim};')
lab=(p/'wj_lab.inc').read_text()
region=cut(fb,'    static constexpr uint32_t kXW[2]','    IOItemCount getConnectionCount()').replace(' override','')
carve=cut(region,'    bool carveOut(','    enum : uint32_t { kOtg0Lock')
region=region.replace(carve,'    bool carveOut(uint64_t *a,uint64_t *b,uint64_t *c){if(!carveKnown)return false;*a=0x1000000000ull;*b=0x8000000000ull;*c=carveSize;return true;}\n')
region=region.replace('#include "wj_fb.inc"',inc).replace('#include "wj_lab.inc"',lab)
region,n=re.subn(r'volatile uint32_t \*r = \(volatile uint32_t \*\)fMmio->getVirtualAddress\(\);','RegFile r{&sim};',region)
region=region.replace('void xSave(volatile uint32_t *r)','void xSave(RegFile r)')
assert n>=3 and 'asm' in region
region=re.sub(r'__asm__ __volatile__\((?:"sfence"|"clflush %0"|"mfence")[^;]*;',';',region).replace('__builtin_nontemporal_store(','ntstore(')
assert '__asm__' not in region
(dest/'Driver.inc').write_text(region)
from concurrent.futures import ThreadPoolExecutor
def out(r):
  return r.stdout+(r.stderr[:1500]+'FAIL\n' if r.returncode else '')
def one(lab):
  o=str(dest/'driver-')+('rates' if lab else 'plain')
  f=['clang++','-std=c++17','-O2','-g','-fsanitize=address,undefined','-fno-sanitize-recover=all','-Wall','-Wextra','-Wno-unused-parameter','-Wno-unused-function','-Wno-unused-variable','-Wno-unused-but-set-variable',*(['-DWJ_RATES=1'] if lab else []),'-I'+str(p),'-I'+str(dest),'-I'+str(root),str(root/'driver.cpp'),'-o',o]
  sp.run(f,check=True); return ('== %s build\n'%('rates' if lab else 'default'))+out(sp.run([o],capture_output=True,text=True))
with ThreadPoolExecutor(2) as ex:
  for t in ex.map(one,(True,False)): print(t,end='');bad=globals().get('bad',False) or 'FAIL\n' in t
raise SystemExit(1 if bad else 0)
