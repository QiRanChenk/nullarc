#!/bin/bash
# Offline tests of PhxAMDFB's 60/120 Hz modes, about a minute. Any Mac with the command line tools; no device, no display.
set -u; cd "$(dirname "$0")"; O=${1:-$(mktemp -d)}; mkdir -p "$O"; A=../../src/phxaccel/accel; bad=0
one(){ clang++ -std=c++17 -O2 -fsanitize=address,undefined -fno-sanitize-recover=all -Wall -Wextra -Wno-parentheses -I$A -I. "$1.cpp" -o "$O/t-$1" && "$O/t-$1"; }
for t in refresh present cadence; do one $t > "$O/$t.txt" 2>&1; echo $? > "$O/$t.rc" & done
python3 -B driver.py "$O/drv" > "$O/driver.txt" 2>&1; echo $? > "$O/driver.rc"; wait
for t in refresh present cadence driver; do grep -E '^PASS|^==' "$O/$t.txt"; [ "$(cat "$O/$t.rc")" = 0 ] || { echo "FAIL $t"; tail -4 "$O/$t.txt"; bad=1; }; done
exit $bad
