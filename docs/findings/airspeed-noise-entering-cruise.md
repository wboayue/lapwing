# Airspeed noise at cited levels costs the sim Alia at most 3 m entering cruise in still air, but 0.5% of reading can stall it in turbulence

**Measured:** 2026-12-30, `lapwing-sim`, `alia250()` on `FusionNav`, the forward transition begun
at 85 m on the climb to 100 m, then cruise at 45 or 50 m/s for 120 s in all, in still air unless
said. **Data:** #1103 (the sweep patch and its outputs). No flight on another simulator and no real
pitot backs the noise levels or what they cost.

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

## What sensors and simulators cite

| Source | Noise |
|---|---|
| PX4's simulated pitot, `SensorAirspeedSim` | 1 Pa RMS |
| ArduPilot's simulated pitot, `SIM_ARSPD_RND` | uniform within ±2 Pa: 1.15 Pa RMS |
| MS4525DO datasheet, 1 psi differential part | 14 bits, 1.05 Pa a count; no noise figure |
| MS5525DSO datasheet | no noise figure |
| Sensirion SDP3x-Digital datasheet, version 1.1 (SDP31, SDP32) | repeatability 0.03 Pa (SDP32 0.025) and 0.5% of the reading |

None is a pitot's noise measured in an airframe. 1 Pa is 0.016 m/s at 50 m/s, 0.033 at 25, and
0.054 at 15. 0.5% of the reading is 7.7 Pa at 50 m/s (of 1,531) and 6.2 at 45 (of 1,240). It is the
harshest level here, with two caveats:

- **Repeatability isn't noise per sample.** Taking it as one standard deviation of white noise is a
  reading of the datasheet, and likely a harsh one.
- **Neither part reads those speeds.** The SDP31 stops at 500 Pa (28.6 m/s at sea level) and the
  SDP32 at 125 (14.3 m/s). The family's 1,500 Pa part, the SDP33, has its own sheet, which wasn't
  read, and also stops just short of 50 m/s.

## Still air

White noise on the pressure, read at 100 Hz with no filter. Most height lost against the same seed
without noise, in m, 5 seeds (at 10 Pa 3 of the 10 Alia flights fall below 10 m and the rest lose
6–17):

| Pa RMS | 0.5 | 1 | 2 | 4 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|
| `alia250()`, 50 m/s | 0.1 | 0.1 | 0.2 | 0.7 | 2.0 | 2.9 | 4.3 | 8.5 | 69 |
| `alia250()`, 45 m/s | 0.1 | 0.1 | 0.2 | 1.4 | 3.8 | 5.1 | 6.5 | 8.5 | 77 |
| `quadplane()`, 15 m/s | 0.1 | 0.1 | 0.2 | 0.4 | | | 1.0 | | |

As a share of the reading, 20 seeds:

| Share of reading | 0.25% | 0.5% | 0.75% | 1% |
|---|---|---|---|---|
| `alia250()`, 50 m/s | 0.2 | 1.5 | 3.4 | 18.0 |
| `alia250()`, 45 m/s | 0.4 | 3.0 | 6.0 (8 of 20 past 5 m) | 12.1 |

So #1103's 5 m bound holds at 0.5% with a margin of about 1.5. Other rates, the worse of 45 and
50 m/s, 5 seeds:

- **50 Hz:** 4.3 m at 8 Pa, and falls at 16.
- **50 Hz behind a 0.7/0.3 low-pass on the pressure:** 4.8 m at 24 Pa, and some seeds fall at 32;
  0.2 m at 0.5% of the reading (20 seeds). The coefficients are ArduPilot's `AP_Airspeed`'s, but it
  runs them at 10 Hz (`AP_Vehicle`'s scheduler) on averaged samples, which wasn't flown.
- **200 Hz:** 2.3 m at 4 Pa, 7.4 at 8, and falls at 16.
- **An MS4525DO's counts**, at 100 Hz with 0.5 to 2 counts RMS of noise before rounding: 0.2 m.

## Moving air

Here the 5 m bound fails at 0.5% of the reading. The Alia also sinks in this air with an exact
airspeed, and both are [#1105](https://github.com/wboayue/lapwing/issues/1105)'s. The turbulence and
the gust are the probe's. X-Plane's Alia stalls entering cruise in turbulence too, but in gusts 3 to
4 times as strong as the light case here (#1105), so that doesn't confirm these numbers.

Light turbulence (MIL-F-8785C at 100 m: σ 1.06 m/s along, 0.77 vertical), 60 seeds, at 100 Hz:

| Noise | Under 30 m, 45 m/s | Under 30 m, 50 m/s | Most lost to noise |
|---|---|---|---|
| None | 4 | 4 | |
| 1 Pa | 3 | 3 | 2.3 m |
| 0.5% of reading | 13 | 7 | 68 m |

At 0.5% two flights that hold 62–63 m without noise reach the ground. At 4 Pa, over 5 seeds, one
flight at 50 m/s loses 59 m.

An 8 m/s gust with 2.4 m/s of downdraft, on a 4 m/s headwind, at 50 m/s, 5 seeds, where it sinks to
31–63 m without noise. Most height lost to the noise, in m:

| Pa RMS | 0.5 | 1 | 2 | 4 | 8 |
|---|---|---|---|---|---|
| 100 Hz | 0.2 | 2.3 | 8.8 | 34.9 | 53.1 |
| 200 Hz | 0.9 | 3.1 | 14.8 | 48.9 | 55.6 |

At 0.5% of the reading and 100 Hz, 19 of 20 seeds lose more than 5 m in it, 46 at most. At 45 m/s
the gust alone sinks it to 11–13 m, so noise has little left to cost. In a gust half as strong 0.5%
costs 2.9 m at most (45 and 50 m/s, 5 seeds).

## Other autopilots

ArduPilot doesn't have this path: `AP_TECS::_update_speed` takes the airspeed's rate from the
accelerometer along the body. PX4 takes it from `TECSAirspeedFilter`, a two-state filter on the
airspeed, whose own rate input the fixed-wing controller holds at 0.

## What it leaves out

Propwash over the pitot, resonance in its tubes, and electrical noise in the airframe are
unmeasured, and any of them could pass these levels.

**So:** in still air, noise at the cited levels isn't why the Alia would sink here, and total energy
control's filter keeps it so (`crates/lapwing-sim/tests/noisy_airspeed.rs`). In moving air
0.5% of the reading does add stalls, which
[#1105](https://github.com/wboayue/lapwing/issues/1105) covers. A noisier pitot raises
`PGUID_ASPD_RT_TC`
([quadplane tuning](../tuning/quadplane.md#plane-altitude-and-airspeed-total-energy-control)). An
airspeed driver low-passes the pressure, and a bench log of a real pitot, at rest and with the prop
running, replaces these levels.
