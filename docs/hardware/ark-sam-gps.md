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
| Output lag | not stated by u-blox; ArduPilot uses 0.12 s for the M10, marked unverified | ArduPilot `AP_GPS_UBLOX::get_lag` |
| Our setup (each boot, RAM layer, 9600 baud) | NMEA out off, UBX out on, NAV-PVT every solution, `CFG-RATE-MEAS` 200 ms (5 Hz), dynamic model airborne <4 g (8), GPS+Galileo+BeiDou with GLONASS off. NAV-PVT at 5 Hz is 500 B/s, about half the link | `stable-flight-drivers` `ublox_m10::Config::default`; ArduPilot `AP_GPS_UBLOX` (`config_M10`, GLONASS off for 5 Hz; `GPS_NAVFILTER` 8) |
| Magnetometer axes (Betaflight) | Betaflight's driver flips X, so connector forward is +X there | ARK docs (Betaflight notes) |

## Open

- Bench measurements (#129): time to a 3D fix, the rate held, position and velocity noise and
  drift at rest against the reported accuracies.
- A wrong baud: more than 100 framing errors disable the M10's UART receiver for 1 s
  (integration manual, "UART"); the driver never changes baud, so it doesn't probe.
- IIS2MDC I2C address: ST datasheet (0x1E for the onboard part of the same family, [ARK FPV](ark-fpv.md)).
- IIS2MDC rotation for our firmware: no driver reads it yet (#129 leaves it out).
