# The eXplora's hover pitch cycles at 2.5 Hz when the drag feedforward leans on the wind estimate

**Measured:** 2026-12-22–23, RealFlight, eXplora VTOL, Eli Field, calm, on the committed hover
gains (`explora_vtol()`: pitch rate P 1.42, pitch angle P 9): five `copter-autotune-realflight
--airframe explora --step-test --record` runs (two on `fdf5267e`, three on `9e1c2507`) and three
60 s hovers on `85e9c68b` (`tailsitter-auto-realflight flights/explora_hover.csv --record`);
then `lapwing-sim` with the push along the belly and belly drag added (`BellyForces`). **Data:** #949.

Over armed ticks above 5 m from 15 s on (recorder columns; belly speed is the horizontal
velocity along body `z`, its ratio and phase to `pitch_rate` from their spectra at the peak;
the target step is `sp_pitch`'s change across each `wind_*` update):

| Run | Hover s | Pitch rate rms | Peak | Pitch moment clipped | Belly speed per pitch rate (phase) | Pitch target step per update, rms |
|---|---|---|---|---|---|---|
| autotune 1 (`fdf5267e`) | 221 | 0.27 rad/s | 2.46 Hz | 3% | 0.41 m/s per rad/s (+27°) | 1.6° |
| autotune 2 (`fdf5267e`) | 57 | 0.70 | 2.45 | 20% | 0.41 (+27°) | 4.7° |
| autotune 3 (`9e1c2507`) | 123 | 0.62 | 2.49 | 14% | 0.43 (+26°) | 3.7° |
| autotune 4 (`9e1c2507`) | 59 | 0.69 | 2.48 | 18% | 0.41 (+28°) | 4.3° |
| autotune 5 (`9e1c2507`) | 62 | 0.67 | 2.48 | 16% | 0.41 (+27°) | 4.3° |
| hover, as is | 45 | 0.67 | 2.48 | 16% | 0.41 (+27°) | 4.6° |

The hovers on `85e9c68b`, 60 s each, read over 15–60 s:

| Hover | Params | Pitch rate rms | Peak | Pitch moment clipped | Ground speed rms / max | Speed under 0.2 m/s |
|---|---|---|---|---|---|---|
| 1 | as is | 0.672 rad/s | 2.46 Hz | 15.9% | 0.31 / 1.54 m/s | 45% |
| 2 | `GUID_WND_MCOEF_X=0 GUID_WND_MCOEF_Y=0` (no wind estimate) | 0.001 | — | 0.0% | 0.01 / 0.02 | 100% |
| 3 | `GUID_WND_P_NSE=0.01` (a slow estimate) | 0.000 | — | 0.0% | 0.00 / 0.01 | 100% |

- **The loop:** the elevons push the eXplora along its belly as they pitch it. Its belly
  speed runs 0.41–0.43 m/s per rad/s of pitch rate, leading it by 26–28°. The hover wind
  estimator reads that motion as wind, and the drag feedforward leans the hover into the
  estimate: each 0.2 s update steps the pitch target 1.6–4.7° rms (3.7–4.7° in the five runs
  cycling at 0.6–0.7 rad/s). Two updates a cycle make the 2.5 Hz (peaks 2.45–2.49 Hz).
- **A force, not an offset:** a force on the center of mass `a` m/s² per rad/s² of pitch
  acceleration, through the belly's 4.76/s linear drag (#473), moves the body at `0.96·a` m/s
  per rad/s at 2.48 Hz, leading by 17°: 0.41 m/s per rad/s is a 0.43 m force arm. A reported
  position off the center of mass would move in phase with the rate. The other 10° of lead
  isn't explained; a pitch-rate term in the calm belly force is a candidate
  ([belly forces](explora-belly-forces.md)).
- **What fails the autotune:** its holds' ground speed limit (`Settle::max_speed_mps`, 0.2
  m/s). Over the nine unsettled roll-rate holds, roll tilt and rate were in band 97–100% of
  ticks but the speed was under 0.2 m/s 33–53% of them (#949).
- **Removing the estimate from the loop ends the cycle:** with no estimate (hover 2) or one
  too slow to follow the push (hover 3), the pitch holds still and the speed stays under 0.02
  m/s.
- **The sim reproduces it from the fitted push:** `lapwing-sim`'s eXplora on the committed
  gains, flown on RealFlight's wind model (`explora_vtol()`'s, 4.76/s and 0.24/s), with
  `BellyForces { pitch_force_arm_m, drag_per_s: 4.76 }`, kicked 5° nose up for 0.5 s, pitch
  rate rms 5–15 s after (`tests/explora.rs`), the push on the elevators' moment alone as #949
  flew it:

  | Force arm | Feedforward through the wind estimate | Commanded leg only |
  |---|---|---|
  | 0.37 m | 0.014 rad/s | 0.011 |
  | 0.40 m | 0.088 | 0.011 |
  | 0.43 m (RealFlight's) | 0.86 | 0.012 |
  | 0.46 m | 0.87 | 0.012 |
  | 0.50 m | 0.65 | 0.013 |
  | 0.52 m | — | 0.021 |
  | 0.54 m | — | 0.11 |
  | 0.60 m | — | 1.24 |

  The design search from the committed gains fails its first stage, roll rate, unsettled at
  0.43 and 0.46 m through the estimate; on the commanded leg alone it runs all nine stages at
  0.43, 0.46, and 0.50 m, and fails pitch rate's search unsettled at 0.54 m.

  With the push on the body's whole pitch moment, where the sim's push is its arm's (#962,
  #966), the commanded leg alone reads 0.012 rad/s at 0.43 m, 0.015 at 0.50, 0.023 at 0.51,
  0.055 at 0.52, 0.16 at 0.53, 0.45 at 0.54, and 1.25 at 0.60.

**So:** the drag feedforward leaves the wind estimate out, and a hold in wind is the lateral
loop's I term's (#949). The margin left is thin: the committed pitch gains cycle on their own
from about 25% past RealFlight's push on the sim. Without the estimate in the feedforward, a
1 m/s gust over 4 s pushes the sim eXplora (0.43 m force arm) up to 1.03 m off its hold,
against 0.42 m with it. A 3 m/s hover leg through a 1.5 m/s span wind overshoots 0.33 m
against 0.09 m, the lateral I term trimming the wind the estimate no longer carries
(`tests/hover_legs.rs`).
