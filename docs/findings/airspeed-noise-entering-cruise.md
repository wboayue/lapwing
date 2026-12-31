# Airspeed noise sinks the sim Alia entering cruise from about 10 Pa RMS, ten times a sensor's own

**Measured:** 2026-12-30, `lapwing-sim`, `alia250()` on `FusionNav`, the forward transition begun
at 85 m on the climb to 100 m, then cruise at 45 or 50 m/s for 120 s in all. **Data:** #1103 (the
sweep patch and its outputs). No simulator flight or real pitot backs it.

## The cause

Total energy control takes the airspeed's rate as the airspeed's gap to its low-pass over
`PGUID_ASPD_RT_TC` (0.5 s), times the airspeed. A 0.5 m/s error in one tick reads as 1 m/s², and at
50 m/s as 50 m²/s³ of kinetic energy rate, where the Alia's thrust from least to full spans 52.
With an airspeed error of +0.5, −0.5, +0.2, −0.3 m/s, a new one each 4 ms tick (0.40 m/s RMS, about
24 Pa at 50 m/s), thrust jumps by up to 0.8 between ticks and the pitch setpoint by up to 7°. Both
clip at a limit, so the swings don't average out (50 m/s, seed 0):

| | No error | The error |
|---|---|---|
| Thrust asked, 68–71 s, mean | 1.00 | 0.79 |
| Thrust flown then (it falls at once, but rises at `TRAN_PSH_SLEW`) | 1.00 | 0.50 |
| Airspeed entering plane flight | 43.3 m/s | 39.6 m/s |
| At 74 s | 8.0° nose up, sinking 3.6 m/s | 7.6° nose up, sinking 7.9 m/s: past the stall |
| Lowest | 72 m | 1 m |

Lowest height in m, 50 m/s, seeds 0 and 3, by which use of the airspeed sees the error:

| Use | Only this one sees it | All but this one see it |
|---|---|---|
| **Total energy control's airspeed rate** | **1.9, 4.7** | **71.8, 73.3** |
| Its airspeed error | 72.8, 73.8 | 2.2, 5.0 |
| Its airspeed gain | 72.8, 73.7 | 0.9, 3.8 |
| Its underspeed latch | 72.7, 74.1 | 0.9, 0.0 |
| Turn distance | 72.8, 73.7 | 0.9, 3.8 |
| Surface scaling | 72.8, 74.0 | 1.0, 3.9 |
| Rate integral's airspeed gate | 72.9, 73.8 | 0.0, 3.0 |
| Transition's airspeed gate | 71.7, 73.2 | never reaches 40 m/s and stays a copter, at 85 |
| None, or all | 72.8, 73.7 | 0.9, 3.8 |

It isn't the estimator: flown on the true state with the error it falls to 3.7 m.

## A sensor's own noise

| Source | Noise |
|---|---|
| PX4's simulated pitot, `SensorAirspeedSim` | 1 Pa RMS |
| ArduPilot's simulated pitot, `SIM_ARSPD_RND` | uniform within ±2 Pa: 1.15 Pa RMS |
| MS4525DO datasheet, 1 psi differential part | 14 bits, 1.05 Pa a count; no noise figure |
| MS5525DSO datasheet; Sensirion SDP33 | no noise figure found |

**1 Pa RMS is two simulators' choice and a count's size, not a pitot's measured noise.** It is
0.016 m/s at 50 m/s, 0.033 at 25, and 0.054 at 15.

White noise on the pressure, read at 100 Hz with no filter, 5 seeds. Most height lost against the
same seed without noise, in m (at 10 Pa 3 of the 10 Alia flights fall below 10 m and the rest lose
6–17):

| Pa RMS | 0.5 | 1 | 2 | 4 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|
| `alia250()`, 50 m/s | 0.1 | 0.1 | 0.2 | 0.7 | 2.0 | 2.9 | 4.3 | 8.5 | 69 |
| `alia250()`, 45 m/s | 0.1 | 0.1 | 0.2 | 1.4 | 3.8 | 5.1 | 6.5 | 8.5 | 77 |
| `quadplane()`, 15 m/s | 0.1 | 0.1 | 0.2 | 0.4 | | | 1.0 | | |

Other rates, the worse of 45 and 50 m/s:

- **50 Hz:** 4.3 m at 8 Pa, and falls at 16. Behind ArduPilot's low-pass on the pressure
  (`AP_Airspeed`, 0.7 of the last and 0.3 of the new) 4.8 m at 24 Pa, and some seeds fall at 32.
- **200 Hz:** 2.3 m at 4 Pa, 7.4 at 8, and falls at 16.
- **An MS4525DO's counts**, at 100 Hz with 0.5 to 2 counts RMS of noise before rounding: 0.2 m.

ArduPilot and PX4 filter the airspeed again in total energy control: ArduPilot in
`AP_TECS::_update_speed` (`TECS_SPD_OMEGA`), PX4 in `TECSAirspeedFilter`.

## What it leaves out

Propwash over the pitot, resonance in its tubes, and electrical noise in the airframe are
unmeasured, and any of them could pass 1 Pa. Turbulence isn't sensor noise and does stall the sim
Alia here with an exact airspeed ([#1105](https://github.com/wboayue/lapwing/issues/1105)).

**So:** a sensor's own noise isn't why an Alia would sink here, and total energy control keeps its
filter (`crates/lapwing-sim/tests/noisy_airspeed.rs`). A noisier pitot raises `PGUID_ASPD_RT_TC`
([quadplane tuning](../tuning/quadplane.md#plane-altitude-and-airspeed-total-energy-control)).
An airspeed driver low-passes the pressure, and a bench log of a real pitot, at rest and with the
prop running, replaces the 1 Pa.
