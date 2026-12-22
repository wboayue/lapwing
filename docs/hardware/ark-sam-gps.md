# ARK SAM GPS

GNSS and magnetometer module: [ARK SAM GPS](https://docs.arkelectron.com/products/gps/ark-sam-gps)
(also the MINI). Driver: #129.

## Identity

| Item | Value | Source |
|---|---|---|
| GNSS | u-blox SAM-M10Q, 4 concurrent GNSS, spoofing and jamming detection | ARK docs |
| Magnetometer | ST IIS2MDC | ARK docs |
| LED | one, "GPS fix" | ARK docs |
| Power | 5 V, 15 mA average, 20 mA max | ARK docs |
| Size | 36 × 36 × 8 mm, 11 g (MINI: 32.25 × 16 × 8 mm, 8 g) | ARK docs |

## Connections

6-pin JST-GH, Pixhawk standard, to the flight controller's GPS port (ARK FPV: its GPS port,
GPS 1 in PX4; [ARK FPV](ark-fpv.md)).

| Pin | Signal | Level |
|---|---|---|
| 1 | 5V | 5.0 V |
| 2 | RX (GNSS UART in; from FC TX) | 3.3 V |
| 3 | TX (GNSS UART out; to FC RX) | 3.3 V |
| 4 | SCL (IIS2MDC) | 3.3 V |
| 5 | SDA (IIS2MDC) | 3.3 V |
| 6 | GND | |

Source: [ARK SAM GPS hardware](https://docs.arkelectron.com/products/gps/ark-sam-gps/hardware).

## Configuration

| Item | Setting | Source |
|---|---|---|
| UART at power-up | 9600 baud 8N1; NMEA and UBX in, NMEA out (GGA, GLL, GSA, GSV, RMC, VTG, TXT). The module ships at 9600 though the M10 chip's default (`CFG-UART1-BAUDRATE`) is 38400 | SAM-M10Q data sheet (UBX-22013293), "Default interface settings"; M10 SPG 5.10 interface description (UBX-21035062), CFG-UART1 |
| Constellations at power-up | GPS, Galileo, GLONASS, BeiDou B1C, plus QZSS and SBAS. A combination it can't track is refused (ACK-NAK) | SAM-M10Q data sheet, "Overview"; integration manual (UBX-22020019), "Default GNSS configuration" |
| Fastest navigation rate (default clock) | 4 Hz with GPS+Galileo+BeiDou+GLONASS; 6 Hz GPS+Galileo+GLONASS; 8 Hz GPS+Galileo+BeiDou; 10 Hz GPS+Galileo; 18 Hz one system. The faster "high performance" clock needs a permanent OTP write | SAM-M10Q data sheet, "Performance"; integration manual, "High performance mode" |
| Configuration messages | UBX-CFG-VALSET keys only (no CFG-PRT, CFG-MSG, CFG-RATE, CFG-NAV5): at most 64 keys per message, one bad key refuses all of it, answered by ACK-ACK or ACK-NAK | interface description, UBX-CFG-VALSET, "Configuration interface" |
| CFG-SIGNAL change | restarts the GNSS subsystem: wait for the ACK, then 0.5 s, before sending more | interface description, CFG-SIGNAL |
| NAV-PVT | 92 bytes; `flags3` is X2 at offset 78 (bit 0 `invalidLlh`) | interface description, UBX-NAV-PVT |
| Output lag | not stated by u-blox; ArduPilot uses 0.12 s for the M10, marked unverified. Not measured here: it needs a moving board and a reference | ArduPilot `AP_GPS_UBLOX::get_lag` |
| NAV-PVT on the wire | 100 bytes (92 of payload, 8 of header and checksum) of 10 bits at 9600 baud: 104 ms from first byte to last, so a solution is about 224 ms old when its last byte arrives (the firmware rounds to 220 ms, as the 120 ms lag is itself unmeasured) | interface description, "UBX frame structure" |
| Our setup (each boot, RAM layer, 9600 baud) | NMEA out off, UBX out on, NAV-PVT every solution, `CFG-RATE-MEAS` 200 ms (5 Hz), dynamic model airborne <4 g (8), GPS+Galileo+BeiDou with GLONASS off. NAV-PVT at 5 Hz is 500 B/s, about half the link | `lapwing-drivers` `ublox_m10::Config::default`; ArduPilot `AP_GPS_UBLOX` (`config_M10`, GLONASS off for 5 Hz; `GPS_NAVFILTER` 8) |
| Magnetometer axes (Betaflight) | Betaflight's driver flips X, so connector forward is +X there | ARK docs (Betaflight notes) |

## Measured

One ARK SAM GPS on the ARK FPV, our setup above, held still under open sky for 20 minutes
(2026-12-12, #129): 5,661 NAV-PVT solutions read through `fc_diag raw` at 5 Hz, every one a 3D
fix. The error lasts about 50 s, so 20 minutes holds about 24 independent stretches per axis,
and each spread below is good to about ±15%.

| Item | Measured | Reported by the receiver (median) |
|---|---|---|
| Time to a 3D fix from power-up | about 46 s (one start, outdoors; from the solutions without a fix the health counter showed, not logged) | |
| Solution rate | 5.00 Hz (`fc_diag health`) | |
| Satellites | 13–21, median 19 | |
| Horizontal position spread (σ) | north 1.56 m, east 1.87 m; worst 7.75 m from the mean | `hAcc` 0.27 m (0.21–0.68); 0% of solutions within it of the mean, 6% within twice it |
| Height spread (σ) | 3.86 m; 8.05 m of drift first minute to last | `vAcc` 0.47 m |
| Velocity spread (σ) | north 0.030, east 0.033, down 0.057 m/s | `sAcc` 0.12 m/s |
| Error correlation time (to 1/e) | north 54 s, east 50 s, height 59 s, velocity 0.2–0.4 s | |

The receiver reports its precision, not its accuracy: about a sixth of the horizontal spread and
an eighth of the vertical. The synthetic receiver's defaults
(`lapwing::estimation::synthetic::GnssModelConfig`) take the spreads (the velocity's from its
largest axis, down, 0.06 m/s on all three, #923), the position and height correlation times,
satellites, and the reported accuracies from this table; a board held still says little of the
velocity error in flight (#856). `FusionNav` fuses each solution at the horizontal spread
(`DEFAULT_GNSS_POSITION_NOISE_M`, 1.7 m) and these correlation times
(`DEFAULT_GNSS_POSITION_CORRELATION_S`, `DEFAULT_GNSS_HEIGHT_CORRELATION_S`), not at the
accuracy the receiver reports (#862).

Indoors, the same receiver spread 1.8–2.3 m with about 5 m of drift in 10 minutes
while reporting 0.23 m.

## Open

- Velocity error and output lag in flight: a waypoint leg on the board (#856).
- Repeated solutions: `FusionNav` drops a solution that exactly repeats the last as a stuck
  receiver's (#812). Not verified: how often a held-still board repeats one (count in a
  `fc_diag raw` log held still; the velocity's 30–57 mm/s spread at NAV-PVT's 1 mm/s
  resolution suggests rarely), and the M10's static hold default (`CFG-MOT-GNSSSPEED_THRS`,
  interface description), which would freeze the position at rest.
- A wrong baud: more than 100 framing errors disable the M10's UART receiver for 1 s
  (integration manual, "UART"); the driver never changes baud, so it doesn't probe.
- IIS2MDC I2C address: ST datasheet (0x1E for the onboard part of the same family, [ARK FPV](ark-fpv.md)).
- IIS2MDC rotation for our firmware: no driver reads it yet (#129 leaves it out).
