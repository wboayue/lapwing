# On macOS, closing a USB-CDC port's last descriptor after the device rebooted can block for minutes

**Measured:** 2026-12-19, ARK FPV on USB to a Mac (`/dev/cu.usbmodem2101`), the pilot built
from 233ef065 (`serialport` 4.10.1), its FC rebooted through it every 9–10 s while `fc_diag raw`
asked through it every 20 ms. **Data:** #905.

## What was measured

At the fourth reboot the pilot's uplink stopped: the link failsafe went active and never
cleared, and sends were refused as a full queue from then on, while the reader kept receiving
the reopened port (1.4 MB more). `sample` showed the writer thread, at the hang, 3 min later,
and after a SIGTERM, in the same place: dropping the old port's descriptor at the swap to the
reopened one, in `close`. The reader had already closed its descriptor on that port, so this
was the last close. It hadn't returned after 3 min. A first SIGTERM didn't end the pilot (its
main thread joined the writer); a second ended it within 1 s, and the board then answered a
direct `fc_diag --serial health` in 0.085 s.

The kernel frame wasn't captured (that needs `spindump`, run as root). The candidates by source:
xnu `ttylclose` drains output through `ttywflush` and `ttywait` unless the descriptor is
non-blocking, and IOSerialFamily's `IOSerialBSDClient::close` waits out a connect transit
(`startConnectTransit`) and its I/O threads (`killThreads`).

On a macOS pseudo-terminal with nobody reading, through `serialport`'s write (wait for room,
then a blocking write): writes up to 1024 B never block (the wait times out), and from 2048 B
the first write blocks past 1.5 s.

## What follows

- A thread that closes, or writes, a lost USB-CDC port can stay in the kernel for minutes:
  `SerialLink` runs a writer per port and bounds its drops
  ([link design](../architecture/link.md#link)). Each such stall leaves one retired thread
  and its descriptor until the process exits.
- Which kernel wait holds the close is open, so non-blocking descriptors (which skip only
  `ttylclose`'s drain) aren't known to help.
