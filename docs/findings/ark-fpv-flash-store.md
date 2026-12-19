# The ARK FPV erases bank 2 without stalling the loop, and survives reading an ECC-failed word

**Measured:** 2026-12-19, ARK FPV (STM32H743, revision V: `DBGMCU_IDC.REV_ID` `0x2003`, read
by the spike) on USB to a Mac (#148).

## What was measured

A scratch firmware (`caffafc788` with a spike module) erased and programmed bank 2 sector 5 six
times while the flight loop ran from bank 1, then read words programmed twice through a guarded
read (FAULTMASK set, `SCB.CCR.BFHFNMIGN` set, `CFSR` and `FLASH_SR2` read after). Its results came
back over the link in the health report. The firmware that shipped (`9f2b154cb0`, a clean tree)
was then run through its bench check, each command logged with its time, output, and exit
status; the raw logs are on #903.

| Measured | Result |
|---|---|
| Sector erase, first after reset (PSIZE at its reset value, x64: `FLASH_CR2.PSIZE` read 3) | 0.877 s |
| Sector erase after any program (embassy's `write` leaves PSIZE at x8: read 0) | 1.93 s at most (6 erases) |
| Programming 4 KB (128 flash words, one `write` each) | 16.3 ms; longest word 0.72 ms |
| Flight loop through the 6 erases | 0 overruns, 0 slips; 251 Hz; longest run 2,033 µs |
| IMU reads through the same erases | 10,558 in about 10.5 s of erasing, on rate; `Spi(1)` 0 errors |
| Guarded read of a double-error word (all ones but the first `u32` zeroed, then all ones but the second; and `0xFFFF0000` then `0x00FFFF00`) | `PRECISERR` + `BFARVALID`, `BFAR` the word's address, `DBECCERR2` set, `FLASH_ECC_FA2R` the word's index; the board ran on |
| A word programmed `0x12345678` then `0x0F0F0F0F` | a single-bit error: read corrected to the AND of the two writes (`0x02040608`, read unguarded too), `SNECCERR2` set, no bus fault |
| A word programmed once; a word erased | read as written, no error flag |
| Shipped store: save (erase + program + verify), as `params-save` returns | 1.0–1.15 s first after boot, then 2.16–2.22 s (10 back to back) |
| Shipped store: through the 10 saves | flight loop 0 overruns, 0 slips, longest run 2,016 → 2,019 µs; IMU 1,005 Hz; `Spi(1)` 0 errors; Baro and Usb longest runs unchanged (1,901 and 1,948 µs) |
| Shipped store: erase, reboot | `params` reads `boot: empty` |
| Shipped store: 3 params set from MAVProxy, reboot | "Params saved" 2.2 s after the last set (pilot log); the boot loaded 3 stored, 3 applied; MAVProxy reads the 3 values back |
| Shipped store: 20 save + reboot cycles | each boot loaded the save before it, alternating sectors A and B |
| Shipped store: `just fw-flash` | the record survived (dfu-util erases only the sectors it writes) |
| Shipped store, armed | `params-save` refused (`RefusedArmed`, exit 1). A `PARAM_SET` 3.0 s after arming, then 15.3 s armed: no save (the last save's sequence unchanged). "Params saved" 2.08 s after the disarm acknowledged (tlog: set 20:15:37.050, disarm ack 20:15:52.445, saved 20:15:54.523) |
| Shipped store: `bench-param-fault` cuts (mid-erase, after the erase, mid-payload, before the header, the header programmed into a double error), 4 params, a 3-word payload | each boot loaded the record before the cut, `crash` read a software reset with no fault; the uncut save after each round saved |

The Baro and Usb tasks' longest runs grow with uptime and link traffic, not with saves: with no
save since boot they read 1,727 and 611 µs at 7 s up without the pilot, and 1,901 and 1,948 µs at
52 s up with it, about one flight tick (2.0 ms at priority 2) preempting a run at priority 1.

## What follows

- A save may run while the loop flies: reading bank 1 while bank 2 erases costs the loop
  nothing measurable, as RM0433 Rev 9 §4.3.7 says it shouldn't. The store saves only disarmed
  anyway (a power cut mid-save loses only the newer record, but nothing needs a save in flight).
- An ECC double error is a precise bus fault the firmware can mask and catch, so a word torn by a
  power cut makes its sector unreadable instead of faulting every boot.
- The bench's ECC fault needs a known pattern pair: not every double program fails its ECC.
- Erases run at x8 after the first program: about 2 s a sector, DS12110 Rev 11 Table 140's
  (revision V) 2 s typical.
- The `bench-param-fault` build's next cut sits in a backup register, which a reflash keeps: a
  bench round starts after a save that completes.
