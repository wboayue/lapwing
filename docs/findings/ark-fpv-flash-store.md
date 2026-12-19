# The ARK FPV erases bank 2 without stalling the loop, and survives reading an ECC-failed word

**Measured:** 2026-12-19, ARK FPV (STM32H743, revision V: `DBGMCU_IDC.REV_ID` `0x2003`) on USB
to a Mac (#148).

## What was measured

A scratch firmware erased and programmed bank 2 sector 5 while the flight loop ran from bank 1,
then read words programmed twice through a guarded read (FAULTMASK set, `SCB.CCR.BFHFNMIGN` set,
`CFSR` and `FLASH_SR2` read after). Its results came back over the link in the health report.
The firmware that shipped (`src/param_store.rs`) was then run through its bench check.

| Measured | Result |
|---|---|
| Sector erase, first after reset (PSIZE at its reset value, x64) | 0.905 s |
| Sector erase after any program (embassy's `write` leaves PSIZE at x8) | 1.94 s (16 erases) |
| Programming a 4 KB record (128 flash words) | 16.1–18.2 ms; longest word 2.0 ms |
| Flight loop through 17 erases | 0 overruns; rate 251–252 Hz; longest run 1,950 → 2,023 µs |
| IMU reads through the same erases | 32,058 in 31.9 s, on rate; `Spi(1)` 0 errors |
| Guarded read of a double-error word | `PRECISERR` + `BFARVALID`, `BFAR` the word's address, `DBECCERR2` set, `FLASH_ECC_FA2R` the word's index; the board ran on |
| A single-bit error | read corrected (the AND of the two writes), `SNECCERR2` set, no bus fault |
| A word programmed twice with complementary patterns | read clean: the two ECCs ANDed to a valid one |
| A word programmed twice, first all ones with its first `u32` zeroed, then with its second | double error, every time |
| Shipped store: save (erase + program + verify) | 1.1 s first after boot, then 2.2 s (10 back to back); loop 0 overruns, 0 slips, IMU 1006 Hz, `Spi(1)` 0 errors |
| Shipped store: 20 save + reboot cycles | each boot loaded the save before it, alternating sectors A and B |
| Shipped store: `just fw-flash` | the record survived (dfu-util erases only the sectors it writes) |
| Shipped store, armed | a save refused (`RefusedArmed`); a `PARAM_SET` while armed saved by the bridge 2.0 s after the heartbeat showed disarmed (pilot log) |
| Shipped store: `bench-param-fault` cuts (mid-erase, after the erase, mid-payload, before the header, the header programmed into a double error) | each boot loaded the record before the cut, with no fault |

## What follows

- A save may run while the loop flies: reading bank 1 while bank 2 erases costs the loop
  nothing measurable, as RM0433 Rev 9 §4.3.7 says it shouldn't. The store saves only disarmed
  anyway (a power cut mid-save loses only the newer record, but nothing needs a save in flight).
- An ECC double error is a precise bus fault the firmware can mask and catch, so a word torn by a
  power cut makes its sector unreadable instead of faulting every boot.
- The bench's ECC fault needs a known pattern pair: not every double program fails its ECC.
- Erases run at x8 after the first program: about 2 s a sector, within DS12110 Rev 11 Table 140's (revision V)
  2 s typical.
