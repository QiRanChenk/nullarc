# 60 and 120 Hz on the WUJIE15XA's own panel

MECHREVO WUJIE15XA, Ryzen 7 8745HS / Radeon 780M, BOE NE153QDM-NY1 (2560x1600, 120 Hz). Off unless PhxAccel is built with
`WJ_RATES=1`, and then only on this machine: PCI and subsystem IDs, revision and the firmware's surface have to match, and the
panel's timing has to be the one measured here. "A" in comments and tests is that machine.

## What it does

- System Settings offers 60 and 120 Hz for every size, from the start and for as long as the system runs. The list never
  changes: macOS remembers one scaling per list and picked another one, and 60 Hz, each time the list appeared or went away.
- A 60 Hz mode takes effect on the desktop at once. The panel follows when the checks allow it; until then it stays at 120 Hz with
  a tick on every second scan, which is what `phxvbldiv=2` does all the time.
- Both rates share one raster, so a switch writes the DP DTO's phase and nothing else of the timing: light off, stream off, clock,
  measure, stream on, link status and pixel rate checked, light on. About half a second of dark.
- Display sleep, lid, power-off and an external monitor put the panel at 120 Hz first. It returns to 60 Hz by itself eight
  seconds after the light is back, also when the link was trained again through the panel's rate table.

## What protects it

- Nothing is lit that did not pass. At 60 Hz the scan, the underflow bits, the timing and the link are checked every second; a
  fault puts the panel back at 120 Hz and ends 60 Hz until the next boot.
- A boot that offers the modes sets NVRAM `phx-rates` and clears it after a minute of running well. If it is still there at the
  next start, that boot is 120 Hz only; twice in a row switches the modes off. A restart within that first minute counts too.
- Every start is at 120 Hz. macOS brings back the mode used last, but the panel does not follow until the session says that the
  starting rate is set (`debug.phx_rates=11`). The menu-bar tool powerbar does that; without it the panel stays at 120 Hz.
- Nobody is asked whether the picture is right, so a fault only an eye can see stays. A restart always leads out of it;
  powerbar adds Control-Option-Command-1.

`debug.phx_rates`: 11 session begun, 120 panel back to 120 Hz until 60 is chosen again, 4 do not offer the modes any more, 5 offer
them again from the next boot. Boot argument `-phxratesoff` does the same as 4 for one boot. State and the last 16 events are
in PhxAMDFB's registry entry (`WJRate*`, `WJEvent*`; the format is above `labEvent` in `wj_fb.inc`).

## Build, test, go back

    WJ_RATES=1 src/phxaccel/build.sh <MacKernelSDK>
    tests/phxrates/run.sh

The kext goes into the auxiliary kernel collection like any other build. Keep the PhxAccel.kext and the
AuxiliaryKernelExtensions.kc that were in use, on the Data volume: to go back, put both back (from Recovery if the machine
does not start) and restart. `debug.phx_rates=4` or `-phxratesoff` is enough to be rid of the modes without that.

## Tried on the machine (macOS 26.7.5, with PhxBringup build 49, which is not in this branch)

- 60 Hz chosen in System Settings, 3840x2400 (1920x1200 HiDPI): 59.89 Hz by the display controller's own counter, for more than
  three minutes at a time, no underflow, scaling unchanged.
- 60 Hz after 24 minutes of dark screen and a newly trained link: 15 seconds, with the build before this one.
- Both rates still listed after 24 minutes of dark screen; a boot after 60 Hz had been in use came up at 120 Hz.

Not tried: lid, sleep and hibernation, battery, an external monitor, 60 Hz at the other two sizes with this build, the automatic
return to 60 Hz after display sleep, the keyboard shortcut, hours at 60 Hz. The desktop at 120 Hz drew about 5 W more than at 60
while scrolling. On waking after 24 minutes of dark screen three frames took the GPU longer than 100 ms and were skipped;
the cause is not known, one such timeout is on record for the unmodified driver.
