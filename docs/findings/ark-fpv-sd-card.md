# The ARK FPV's microSD card takes the flight log's stream with room to spare, but stalls for seconds

**Measured:** 2026-12-20, ARK FPV on USB to a Mac, its bench microSD card formatted FAT32 by PX4
(no partition table), #408.

## What was measured

Two scratch firmwares on the same card, the flight loop running disarmed at 250 Hz throughout:

- **Spike** (a scratch module on `main` before #914): `embedded-sdmmc` 0.10 over
  embassy-stm32 0.6's SDMMC2 driver in 4-bit mode, writing 4 KB chunks to a FAT32 file from a
  priority-0 RTIC task for 60 s each, paced at 100 KB/s and flat out, syncing every second.
  Its results came back in repurposed health report rows.
- **Shipped writer, forced on** (the #408 firmware with two throwaway edits: the publisher's log
  tap on while disarmed, and the writer told it was armed): the real stream, a record every
  tick and the link's other frames, through the 128 KB ring and `log_store`, read with
  `fc_diag log` every 3 s. A third edit timed the writer's busy share (DWT cycles spent in polls
  that worked, over 5 s windows). Three runs: 125 s, 89 s, and 89 s (the last with the log's
  header padded to a whole block, so every chunk landed block-aligned).

| Measured | Result |
|---|---|
| Card start (`reacquire`) at 25 MHz | every try, no CRC errors |
| Block 0 | a FAT32 boot sector (`FAT32   ` at `0x52`), no MBR: `embedded-sdmmc` can't mount it alone |
| Spike: flat out, 4 KB writes | 267 KB/s sustained; longest 4 KB write 78 ms; 0 errors |
| Spike: paced at 100 KB/s | 102 KB/s; flight loop 0 overruns |
| Forced on: the stream's rate, disarmed records | about 67 KB/s (5,955,584 B in 89 s) |
| Forced on: the writer's busy share at that rate | 21–34% (run 2), 20–30% (run 3, block-aligned) |
| Forced on: longest write or sync | 68 ms (run 2), 65 ms (run 3), 153 ms (run 1) |
| Forced on: frames dropped while logging | 0 (runs 2, 3); 342 in run 1, in one stretch of about 10 s (below) |
| Forced on: flight loop | 0 overruns in every run; longest run since boot 2,147 µs at most, against 2,031 µs for `main`'s build (no log, disarmed, 655 s up) on the same board that morning |
| Forced on: files | each closed padded to 512 B; a reboot's probe numbers the next one past them |

In run 1, the writer's throughput fell to about 50 KB/s, below the stream's 67, for about 13 s
starting 60 s into the log (the bytes written per 3 s fell from 209 KB to 151–172 KB, then caught
up at 324 KB); the 128 KB ring filled and dropped frames. Runs 2 and 3,
right after, showed no such stretch. The writer's busy share puts its capacity near 200–250 KB/s
on this card when it isn't stalling, as the spike's flat-out run found.

Raw logs (`fc_diag log` every 3 s for each run) and both scratch patches:
[#408](https://github.com/wboayue/lapwing/issues/408#issuecomment-7891278154).

## What follows

- A FAT32 file through `embedded-sdmmc` keeps up with the armed stream (about 92 KB/s: a 343 B
  record every tick plus the link's other frames) about 2.5 times over, writing only in time no
  other task wants, with no measurable cost to the loop.
- The card's own stalls, not the writer, bound the log: a slow stretch of several seconds outlasts
  any ring that fits the board's RAM (at 92 KB/s, a stretch at 50 KB/s fills 128 KB in 3 s). Such
  a stretch shows as `frames dropped` in `fc_diag log` and as time gaps in the log's records.
- Aligning every chunk to a block saves about a tenth of the writer's time: not worth a format
  change on its own.
