# A little gyro noise costs the least squares a long motor lag: it reads the Quail X4's 60 ms as delay, and the design rings

**Measured:** 2026-12-28, RealFlight, Quail X4, Eli Field, `copter-autotune-realflight
--airframe quail-x4`: two runs on `main` a0ba26b6 (the second with `--rate-p-scale 1.43`), three
on d831379a, the lag check at a limit of 0.06. On the limit of 0.03: the
Titan Cobra once (e5516764 with docs uncommitted), the eXplora three times, QuadCopterX once, and the Quail X4 once
more (9d690007). `lapwing-sim`'s `quail_x4()` with a delay and white gyro noise added.
The grid's lag and the margins: 2026-12-29, `lapwing-sim` and the recorded windows.
**Data:** #959, #1055. Core's fixtures `realflight_quail_x4_windows.csv` and
`realflight_titan_cobra_windows.csv` (the Cobra's from #781's autotune) in
`crates/lapwing/src/tuning/identify/`.

On `main` the first run's pitch rate fit read 10 ticks of delay, a 3 ms lag, and 10 rad/s² per
unit moment, and its design (P 1.04, D 0.003) didn't settle; the refit's window read noisy, took
the integrated fit (8 ticks, 49 ms, 20 rad/s²), and its design held. The second run's pitch rate
fits read 9–10 ticks and 3–4 ms three times over and the stage failed `NotSettled`.

**The least squares is biased by noise its gates don't flag.** It fits the rate's change one
tick ahead with the measured rate among its terms. A 60 ms lag moves the rate about 0.007 rad/s
a tick per unit moment, the size of the noise, so a model with no lag predicts a tick as well as
the right one. On the sim at 20 ms of delay:

| Gyro noise (rad/s) | 0 | 0.0005 | 0.001 | 0.002 | 0.005 |
|---|---|---|---|---|---|
| Lag read (ms), true 60 | 58.2 | 44.6 | 19.6 | 4.1 | 0 |

The acceleration falls with it, 27 to 9 rad/s², while the residual (0.004 rad/s) and the share
of a tick's change left (0.29) stay under the noise gates. The design then flies P 1.02 with D
near 0 on three times the acceleration it was given and an unmodeled lag, and limit-cycles at
3.2 Hz with the moment at ±1 for 70% of the hold.

**Run on the recorded moments alone, the misread shows.** Each window below was found in the
recording to the tick, by matching the logged weights. *Free run* is the share of the integrated
rate change the least squares' model leaves (RMS), *lag grid* what the best plain lag and delay
leaves, and *excess* the difference of their squares: the variance the lag explains and the
least squares doesn't.

| RealFlight window | Least squares | Free run | Lag grid | Excess |
|---|---|---|---|---|
| Quail X4 pitch rate, 3 s | 10 ticks, 3.0 ms, 9.5 rad/s² | 0.58 | 0.35 (6 ticks, 51 ms, 28) | 0.218 |
| roll angle stage, 3 s | 10, 3.2, 17.4 | 0.36 | 0.16 (5½, 51, 34) | 0.106 |
| pitch angle stage, 3 s | 10, 3.7, 16.8 | 0.44 | 0.28 (8, 38, 27) | 0.112 |
| P × 1.43, roll rate, 8 s | 10, 4.9, 9.0 | 0.54 | 0.38 (7, 51, 21) | 0.149 |
| P × 1.43, pitch rate, 8 s, ×3 | 9–10, 3.3–4.1, 8.9–9.2 | 0.58–0.61 | 0.42–0.45 (7–7½, 42–56, 18–21) | 0.136–0.175 |
| on the check, pitch rate, 3 s | 9, 3.5, 9.1 | 0.61 | 0.56 (8, 25, 14) | 0.050 |
| Titan Cobra, 3 s and 8 s, ×8 | 9–10, 0–1.7, 23–31 | 0.14–0.25 | 0.10–0.24 (6½–9, 0–8, 23–30) | 0.005–0.023 |

On core's other fixtures the excess is over 0.10 for the eXplora's roll (3 windows), which reads
a 113 ms lag as 7–10 ticks ([explora-roll-lag.md](explora-roll-lag.md)), and at most 0.013 for
QuadCopterX, the eXplora's pitch, and HIL's true rates (11 windows; the 12th reads noisy). Of the
board estimate's three quiet HIL windows, one leaves 0.007 and two, 0.033 and 0.061, are sent on:
their least squares read the acceleration 1.5× the integrated fit's. The Cobra's motors are nearly
all delay, and its least squares reads them right.

The ratio of the two shares doesn't tell them apart: 1.08–2.24 on the Quail's misreads, up to
1.54 on the Cobra. Nor does the delay ceiling: one misread sits at 9 ticks, as two of the Cobra's
right fits do.

**The limit is 0.03** (`LagCheck`): between the right fits' 0.023 and the misreads' 0.050. A right
fit sent on costs 5 s of excitation, and about 16 s of integrated fit on a board; a misread kept flies a design that rings. On the check at
0.06 the three Quail X4 autotunes completed, one after a refit: run 3's first pitch rate fit is the
0.050 above.

| Run | Start P | Rate fits, roll and pitch (delay, lag, accel) | Tuned rate P, roll / pitch | Rate step rise | Overshoot |
|---|---|---|---|---|---|
| 1 | ×1 | 6–7 ticks, 46–65 ms, 25–28 rad/s² | 0.76 / 0.79 | 88 / 87 ms | 0.00 / 0.01 |
| 2 | ×1.43 | 6–8, 40–67, 20–25 | 0.83 / 0.71 | 85 / 93 ms | 0.00 / 0.04 |
| 3 | ×1 | 6–8, 35–58, 17–26, and the misread | 0.78 / 0.83 | 85 / 89 ms | 0.00 / 0.01 |
| 4, limit 0.03 | ×1 | 6–7, 45–69, 23–29 | 0.67 / 0.78 | 98 / 86 ms | 0.00 / 0.05 |

Run 2 averaged 246.5 Hz with 41 s slow, the others 248.1 Hz and up.

On the limit of 0.03 every other airframe's autotune completed too:

- Titan Cobra: all four least squares kept, tuned within 5% of #781's autotune (rate P 0.467 /
  0.421).
- QuadCopterX: all four kept (excess at most 0.003); rate P 0.78 / 0.97, steps rising in 34–37 ms.
- eXplora, three runs: all six roll fits read the lag (89–119 ms, 3–7 ticks), and five of six
  pitch fits kept the least squares (excess at most 0.013). Roll rate designed P 0.63–0.67, D
  0.038–0.040, whose steps end at 0.76–0.79 without rising; the search raised it to
  P 0.90–0.96: rise 152–159 ms, final 0.96–0.99, no overshoot. Before, P 0.67–0.70 rose in 156–168 ms
  ([explora-roll-lag.md](explora-roll-lag.md)).

**RealFlight's Quail X4 has about 20–24 ms of delay before its motor lag,** not the 40 ms the
least squares' ceiling suggested: the integrated fits read 6–8 ticks, the hold's one included.
On the sim the airframe's P 1.08 hovers quietly through 20 ms, as RealFlight's does, and
limit-cycles from 24 ms.

**Comparing the variance alone lets some misreads through (sim).** The check asks whether the
grid explains more, and a short lag read as delay explains nearly as much. The sim QuadCopterX's 15 ms
lag under 0.0005–0.005 rad/s of noise leaves a median excess of −0.0005 to 0.006, inside the right
fits' range, so no limit on the excess separates them. The 60 ms Quail's partly read lags leave
0.016–0.022. Kept, they design a cautious tune: rate P 0.71–1.61 on the QuadCopterX against 2.70 on
a quiet gyro, 0.33–0.41 on the Quail against 2.55
([#1055](https://github.com/wboayue/lapwing/issues/1055)). On the Quail's 34-part inertia
([quail-x4-parts-inertia.md](quail-x4-parts-inertia.md)) with 16–24 ms of delay some ring or leave
the angle design a rate loop it finds unstable, and the run fails
([#1061](https://github.com/wboayue/lapwing/issues/1061)).

**The grid's own lag does separate them.** It is fitted to recorded moments only, so noise in the
rate doesn't bend it: in 1,656 sim checks the excess missed, it read 11.25 ms or more in all, and
on the 86 right fits checked with noise it read 0. Recorded windows (core's fixtures):

| Windows | Least squares | Grid lag | Excess |
|---|---|---|---|
| RealFlight's QuadCopterX ×4, eXplora pitch, Titan Cobra ×3, HIL's true rates | right | 0–7.5 ms | at most 0.021 |
| RealFlight's Quail X4 ×5, eXplora roll ×3 | lost the lag | 25–128 ms | 0.05 or more |

So the lag also counts as lost when the grid's is over 10 ms, unless the least squares is exact:
0.0005 rad/s a tick or less left, which a sim with no noise leaves and a real gyro isn't expected
to. The grid has no lag between 7.5 and 11.25 ms, so a true lag near 9 ms goes either way by the
noise's seed: over 80 autotunes of the QuadCopterX at 9 ms, rate P ends at 0.97–2.70, and every one
meets the step spec. At 8 ms it ends at 2.55–2.70, at 10 ms at 2.70.

On the sim, the design search with 0–0.01 rad/s of white gyro noise, `main` (9e9b8d8f) against the
rule:

| Sweep | Before | With the rule |
|---|---|---|
| Quail X4: 7 plants (both inertias and start gains, 16–24 ms), 8 noise levels, 20 seeds: completed | 933 / 1,120 | 1,120 / 1,120 |
| 14 plants of five airframes, 6 noise levels: completed | 417 / 434 | 434 / 434 |
| The same: tuned loops' steps that miss the spec | 650 | 0 |
| Largest tilt | 18° | 16° |

| Plant | Rate P, no noise | Before, 0.0005–0.005 rad/s | With the rule |
|---|---|---|---|
| `quadcopter_x` | 2.70 | 0.71–1.61 | 2.70 |
| `quadcopter_x`, 8 ms of delay | 1.16 | 0.52–0.85 | 1.20 |
| `quadcopter_x` at RealFlight's lag and delay | 1.25 | 0.82–1.09 | 0.82–1.25 |
| `quad_x` | 2.70 | 0.47–0.58 | 2.70 |
| `heavy_quad` | 2.46 | 0.20–0.45 | 1.87–1.88 |
| `racer` | 1.16 | 0.20–0.80 | 0.79–0.84 |
| `quail_x4` | 2.55 | 0.33–0.41 | 2.19–2.70 |

**Colored noise can tune hotter than no noise.** With white noise no tune ends over 6% above its
noise-free one. With noise through a one-pole low-pass (pole 0.9 or 0.98) or a 35 or 90 Hz tone,
`quadcopter_x` with 8 ms of delay ends up to 25% over at 0.01 rad/s of low-passed noise and up to
36% over under a 35 Hz tone, as its RealFlight-shaped plant does; `quad_x` at 10 ms up to 21%.
Under that tone `main` tunes the same: its fits read noisy there. All 540 colored runs complete
and meet the step spec (`main`: 520, with 690 steps missed), but the 36% leaves less margin: 3.0 dB and 37° on the
RealFlight shape, which 1.5 times the authority uses up.

**The faster tune has less margin.** Gain and phase margin of the tuned roll loops, broken at the
moment, on each sim airframe's true plant (the lower of the seeds; a negative margin is unstable):

| Airframe and gyro noise | Rate P | Nominal | +4 ms delay | +8 ms | Authority ×1.5 | ×2 |
|---|---|---|---|---|---|---|
| `quadcopter_x`, none | 2.70 | 6.0 dB, 37° | 2.3, 17 | −0.3, −3 | 2.5, 18 | 0.0, 0 |
| 0.003–0.005 rad/s, before | 0.72–0.76 | 13.9, 42 | 9.9, 36 | 7.3, 30 | 10.3, 35 | 7.8, 28 |
| the same, with the rule | 2.70 | 5.5, 38 | 2.0, 17 | −0.5, −5 | 2.0, 16 | −0.5, −4 |
| `heavy_quad`, none | 2.46 | 8.9, 36 | 4.9, 22 | 1.7, 8 | 5.3, 28 | 2.8, 17 |
| 0.003–0.005, before | 0.20–0.21 | 21.2, 37 | 17.2, 35 | 14.4, 32 | 17.7, 34 | 15.2, 30 |
| the same, with the rule | 1.87–1.88 | 10.7, 41 | 6.9, 30 | 3.9, 18 | 7.2, 35 | 4.7, 27 |
| `quail_x4`, none | 2.55 | 10.4, 52 | 6.9, 40 | 4.4, 28 | 6.8, 42 | 4.3, 30 |
| 0.003–0.005, before | 0.33–0.35 | 20.8, 34 | 16.8, 32 | 14.0, 30 | 17.3, 31 | 14.8, 27 |
| the same, with the rule | 2.19–2.70 | 10.1, 50 | 6.6, 39 | 4.0, 26 | 6.6, 41 | 4.1, 29 |

The QuadCopterX's 2.70 isn't the design's: it is the step search's ceiling, its largest rate P
(3.0) less its back-off (0.9), reached with or without noise. The step spec judges the response,
not the margin, so about 6 dB is what the search leaves on this airframe
([#1077](https://github.com/wboayue/lapwing/issues/1077)). Before, the misread lag left it
14 dB by accident.

This is the sim's: RealFlight's Quail X4 hasn't flown the rule. Its QuadCopterX has, once each way
(2026-12-29, Eli Field, `main` 0c815e34 and bc8d5421): the rule fired in none of the 8 fits, and
rate P tuned to 0.82 / 0.82 before and 0.72 / 0.83 after. The core fixtures' four QuadCopterX windows
read a grid lag of 0. Replaying that flight's first roll window from 303 start ticks around its own,
2 read 11.25 ms and would have fired the rule on a right fit, which costs only the longer path.

**Under about 0.0003 rad/s the least squares counts as exact and is still biased (sim).** At
0.0001–0.0002 rad/s `heavy_quad` tunes to rate P 1.35–2.51 against 2.46 without noise, and
`quail_x4` to 1.30–2.52 against 2.55, all within the step spec, as before the rule.

**On a weak axis a right fit can tune worse than the misread (sim).** The design search from core's
defaults, with `quail_x4`'s roll and pitch inertia raised, 15 runs a row at 0.0005–0.005 rad/s:

| Inertia | Before: completed, rate P, steps missed | With the rule | No noise, both |
|---|---|---|---|
| ×1 | 15, 0.33–0.41, 60 | 15, 2.19–2.70, 0 | 2.55 |
| ×1.25 | 15, 0.39–2.24, 48 | 15, 2.10–2.24, 0 | 2.51 |
| ×1.35 | 15, 0.43–2.32, 50 | 15, 2.11–2.48, 6 | 2.45, 4 missed |
| ×1.5 | 15, 0.49–2.53, 60 | 15, 2.37–2.53, 60 | 2.31, 4 missed |
| ×1.75 | 15, 0.56–2.08, 60 | 15, 2.08, 60 | 2.37, 4 missed |
| ×1.8 | 15, 0.57–2.08, 60 | 14, 2.08, 64 | 2.37, 4 missed |
| ×1.85 | 13, 0.59–2.08, 68 | 9, 2.08, 84 | fails |
| ×2 | 9, 0.63–0.69, 84 | 0 | fails |

A failed run is back on its start gains (P 0.15) and hovers quietly; every tune, completed or not,
hovers at the noise's own rate rms with 10 dB of gain margin or more. The steps a completed run
misses are too slow, not ringing. A failed run's 8 are its start gains': four slow rate steps, and
four angle steps that overshoot by about 23% and don't settle. The failing runs ring on the way, to
22° of tilt, inside the envelope. At ×1.3 one run in 15 misses 2 steps. The fault
was the design and search's, as it failed with no noise too: the search lowered P and held the
design's D. With D falling with P from a design above the search's maximum
([#1084](https://github.com/wboayue/lapwing/issues/1084)), 13 runs a row (no noise, and
0.0005–0.005 rad/s at 3 seeds) all complete at the table's scales but ×1.8, which wasn't run, and
miss 8 steps at ×1.35, 4 at ×1.5, and none at the others
([design search](../architecture/autotune-design-search.md#search)). Between and past those scales that
rule alone isn't clean. At ×1.6 every design's P is under 3, so it holds D there still; a second
search with D falling with P, when clipping stops P and the steps still rise late, clears those
([#1100](https://github.com/wboayue/lapwing/issues/1100)). In 4 runs a row (no noise, 0.001 rad/s
at 2 seeds, and 0.003 rad/s at one) every run with D falling completes, and of 32 steps these miss.
A completed run's are all slow rate steps:

| Inertia | D held | D falling with P from above 3 | and searched twice from under 3 |
|---|---|---|---|
| ×1.3 | 0 | 0 | 0 |
| ×1.4 | 12 | 8 | 0 |
| ×1.45 | 16 | 6 | 0 |
| ×1.55 | 16 | 6 | 0 |
| ×1.6 | 16 | 16 | 0 |
| ×1.9, ×2.1, ×2.2 | 32, every run fails | 0 | 0 |
| ×2.3 | 32, every run fails | 16 | 16 |

With D held, `quadcopter_x` passes to ×2.25; at ×2.5 it
ends at P 2.70 with four slow steps a run, against P 1.17–1.24 with none at up to 0.003 rad/s before.
The Quail's own inertia estimates are 0.55–0.66 times the sim's.
