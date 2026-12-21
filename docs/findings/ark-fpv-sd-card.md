# The ARK FPV's microSD card falls behind single-block FAT writes for minutes, but takes 16 KB multi-block writes at 200 KB/s

**Measured:** 2026-12-20, ARK FPV on USB to a Mac, its bench microSD card formatted FAT32 by PX4
(no partition table), #408.

## What was measured

Scratch and bench firmwares on the same card, the flight loop running at 250 Hz throughout:

- **Spike** (a scratch module on `main` before #914): `embedded-sdmmc` 0.10 over
  embassy-stm32 0.6's SDMMC2 driver in 4-bit mode, writing 4 KB chunks to a FAT32 file from a
  priority-0 RTIC task for 60 s each, paced at 100 KB/s and flat out, syncing every second.
- **Single-block writer** (the #408 firmware at `738a428a`: `embedded-sdmmc` writing the log
  file, one block per command): three disarmed runs forced on by throwaway edits (the
  publisher's log tap on while disarmed, the writer told it was armed: the real stream, a record
  every tick and the link's other frames, through the 128 KB ring and `log_store`); then the
  bench, armed from QGC for 10 and 35 minutes, read with `fc_diag log` and `health`, the
  35-minute file decoded with `log_to_csv`.
- **Multi-block writer** (the #408 firmware: each log a file in a run of clusters reserved at
  create, written 16 KB at a time with `CMD25`, `lapwing_drivers::fat_log`): disarmed runs of
  300 s forced on as above, read with `fc_diag log` every 3 s: the stream as it is at
  `e1909cfa`, and every logged frame queued three times at `5428a44b` (its appends and syncs
  the same; its probe, create, and close since changed). Another throwaway edit
  reported the writer's busy share (DWT cycles in polls that worked, over 5 s windows) and its
  longest poll (probes, creates, and closes included).

| Measured | Result |
|---|---|
| Card start (`reacquire`) at 25 MHz | every try, no CRC errors |
| Block 0 | a FAT32 boot sector (`FAT32   ` at `0x52`), no MBR: `embedded-sdmmc` can't mount it alone |
| Spike: flat out, 4 KB single-block writes | 267 KB/s sustained; longest 4 KB write 78 ms; 0 errors |
| Single-block, forced on (3 runs, 89–125 s, about 67 KB/s) | busy 20–34%; longest write 65–153 ms; 0 drops in two runs, 342 in the third, in one stretch of about 13 s at 50 KB/s |
| Single-block, armed 10 min (bench) | 40,067,098 B, 770 frames dropped, ring high water 131,071 of 131,071 B, longest write 215 ms; FlightLoop longest run 2,225 µs against `main`'s 2,154, 0 overruns |
| Single-block, armed 35 min (bench) | 139,115,520 B (66 KB/s), 3,663 frames dropped, 0 write errors, longest write 216 ms, closed cleanly; `log_to_csv`: 527,656 records at 249.76 Hz, 0 bad frames, 3,180 records lost in 451 gaps of 1–18 records, 114 of them under 5 (longest 76 ms), clustered in slow minutes |
| Multi-block, forced on, the stream (300 s) | 19.6 MB in 293 s of reads, 66.9 KB/s; busy 2.7–3.8% (5.6% in the first 5 s window after the create); longest write 55 ms; longest poll 109 ms through the create, 127 ms with the close; 0 frames dropped while logging; FlightLoop longest run 2,191 µs, 0 overruns |
| Multi-block, forced on, three times the stream (300 s) | 60.0 MB at 200 KB/s; busy 7.9–12.5%; longest write 60 ms; longest poll 110 ms (probe, create, and close as at `5428a44b`); 0 frames dropped while logging; FlightLoop longest run 2,318 µs (the flight task queues each frame three times), 0 overruns |
| Multi-block reads (throwaway edit at `e1909cfa`: 4 MB from block 2048 in 32-block `CMD18` reads, timed by DWT, disarmed) | 514 ms, 8.2 MB/s; 0 errors |
| Create, on the probe's run (throwaway edit at `8994dcfc`: forced on 3–13 s and 16–26 s, two logs, each created after a probe) | longest create 102 ms (`longest_create_ms`), on a card with little used ahead of the run |
| Files | each closed padded to 512 B; a reboot's probe numbers the next one past them |

In the multi-block runs the ring filled once, before the first write: the throwaway edits queue
frames from the first probe, about a second before the forced arming creates the file, where an
armed board queues none; and after the close, with the ring closed, every frame the edits queue
counts as dropped. Those drops (none before the file at 67 KB/s, 217 at 200 KB/s) are the edits';
every count above is from while the file was open. Armed, the stream ran at about 66 KB/s; 92 KB/s
is its most, a 343 B record every tick plus the link's other frames.

The single-block runs' raw logs and patches:
[#408](https://github.com/wboayue/lapwing/issues/408#issuecomment-7891278154); the bench's, and the
multi-block runs' logs and patch, in the PR that landed `fat_log`.

## Creating a log

A log's run is found by scanning the FAT from its start to the first free run long enough
(`lapwing_drivers::fat_log`), at the 8.2 MB/s read rate above. The FAT has 4 bytes a cluster,
so the scan grows with the space used ahead of the first free run:

| Card | FAT | Scan |
|---|---:|---:|
| 32 GB, 32 KB clusters (974,000 clusters) | 3.9 MB | 0.48 s whole; X% used ahead: X × 4.8 ms |
| 32 GB, 16 KB clusters | 7.8 MB | 0.95 s whole |
| 100 GB used ahead of the run, 32 KB clusters | 12.2 MB ahead | about 1.5 s |

A scan at arming would hold the writer that long while the ring fills: 1.5 s is past the 1.4 s the
ring holds at 92 KB/s. A probe repeating the scan every 2 s would do the same to an arming that
lands inside it, which on that card is most of the time. So the scan runs once and its run is kept:
the create on arming, and each later probe, read only that run's FAT entries (128 blocks, 64 KB, for
a 512 MiB run at 32 KB clusters: 8 ms at that rate) to check them still free. The create's 102 ms
above doesn't grow with the card's fill. A create spends the run, so the scan runs again at the
first probe after a disarm (a disarmed board probes as soon as a log closes if 2 s have passed since
the last probe), at first mount, and when something took part of the run (the new directory entry
growing `/LOGS` into it). What remains: an arming soon after a disarm, during that one rescan, waits
up to the scan, 0.48 s on a 32 GB card to about 1.5 s with 100 GB used ahead, and at 1.5 s the ring
can overflow. A create with no probe since the last one (an arming, disarm, and arming again within
2 s) costs the same scan on top. A log a power cut ends keeps its whole run until a disk check frees
it; trimming it at the next probe is planned
([#921](https://github.com/wboayue/lapwing/issues/921)).

## What follows

- Single-block writes are bounded by the card's slow stretches, not the writer: at 50 KB/s for
  seconds or minutes, any ring the board's RAM holds overflows (a 128 KB ring lasts 3 s at 92
  KB/s against 50). The bench dropped frames in every slow minute.
- The same card takes 16 KB multi-block writes at a busy share of about 4% per 67 KB/s, about
  1.7 MB/s of capacity, and held 200 KB/s for 5 minutes with nothing dropped: 2.2 times the
  92 KB/s worst case, its longest write (60 ms) well inside the 1.4 s the ring holds at 92 KB/s.
- The longest poll, a probe, create, or close, took 127 ms, which the ring also holds (12 KB at
  92 KB/s).
- 5 minutes is not 35: whether multi-block writes ride out the card's slow minutes is the armed
  bench's to show.
