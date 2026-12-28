# The Titan Cobra rolls into its sideways drift late in a hover angle step

**Measured:** 2026-12-07, RealFlight, Titan Cobra VTOL, Eli Field, hovering at heading 38°,
`copter-autotune-realflight --airframe titan-cobra --stages none --step-test --record`, build
`1429b582`, 245–250 ticks/s. **Data:**
[#569](https://github.com/wboayue/lapwing/issues/569) (runs `cb569-1` to `cb569-4`). The same steps
cut to shorter windows, and two step tests and an autotune flown at 1 s on 2026-12-28 (build
`2f6e2a53`, 246–249 ticks/s): [#781](https://github.com/wboayue/lapwing/issues/781) (`cb781-1`,
`cb781-2`, `cb781-at`).

Held for core's 1.5 s (`COPTER_TILT_STEP`), a roll angle step tilts the hover 5° and the Cobra
accelerates sideways the whole time and ends at 0.6–1.5 m/s. Every step rises in 152–212 ms and
reads 0.966–1.021 at 1.0 s, but for one of the restarted steps below. Past about 0.7 m/s sideways
a roll moment into the motion builds, 0.02–0.03 of full moment, and the response creeps on in the
step's direction in the last half second. The angle P holds that moment with an offset of moment /
(rate P × angle P) = 0.026 / (0.485 × 7.13) = 0.0075 rad, 0.086 of the step, as the steps
measured. The rate I (0.2 of P) takes it out over about 5 s (P / I), so it barely moves inside the
window.

The hover holds no steady roll trim: its roll moment in a quiet hover has a median of −0.002 to
−0.003 in all four runs, with 90% of ticks within ±0.02, far inside the rate I limit of 0.29.

Each valid roll step on #538's gains (`main`): the response as a fraction of the step, the
sideways speed at 1.45 s (positive right), and the roll moment the loop commands over the step's
last 0.2 s (against the step's direction when it holds a roll-in back):

| Run | Step | At 1.0 s | At 1.49 s | Sideways m/s | Moment held |
|---|---|---|---|---|---|
| cb569-1 | + | 1.021 | 1.079 | +0.86 | −0.019 |
| cb569-1 | − | 0.986 | 0.992 | −0.63 | −0.002 |
| cb569-1 | + | 0.997 | 1.006 | +0.71 | −0.005 |
| cb569-1 | − | 0.992 | 1.001 | −0.68 | −0.002 |
| cb569-1 | + | 0.997 | 1.026 | +0.69 | −0.016 |
| cb569-1 | − (restarted after a host stall, from a roll on its own side: 7° of tilt) | 1.071 | 1.101 | −1.47 | +0.026 |
| cb569-4 | + | 1.014 | 1.078 | +0.85 | −0.026 |
| cb569-4 | − | 0.993 | 0.999 | −0.63 | −0.002 |
| cb569-4 | + (restarted after host stalls, from a roll on its own side: 6.5° of tilt) | 1.008 | 1.087 | +1.28 | −0.029 |
| cb569-4 | − | 0.966 | 0.974 | −0.56 | +0.013 |
| cb569-4 | + | 1.005 | 1.056 | +0.74 | −0.021 |
| cb569-4 | − | 0.993 | 1.029 | −0.66 | +0.009 |

The creep goes either way: the restarted − step, at 1.47 m/s, ended at 1.10. Of the steps that
started near level, the + steps travelled faster sideways (0.69–0.86 m/s against 0.56–0.68 m/s)
and crept further (0.009–0.064 against 0.006–0.036), so the + steps end past the step and some −
steps still end short of it (0.974, 0.992). Overshoot is judged at the peak, here the end of the
window, so on the same gains the + side read 0.11 (cb538-st, #538), 0.041 (cb569-1), and 0.073
(cb569-4; 0.066 without its restarted step).

No hover gain tried keeps both sides within 0.05 without a cost elsewhere (step tests, overshoot
per side as means):

| Gains | Roll overshoot + / − | Unsettled | Roll rate overshoot | Run |
|---|---|---|---|---|
| #538's | 0.041 / 0.034 | 1 of 6 | 0.013 | cb569-1 |
| #538's | 0.073 / 0.009 | 0 of 6 | 0.003 | cb569-4 |
| roll rate I = P (0.4847) | 0.056 / 0.027 | 0 of 6 | 0.062 (max 0.099) | cb569-2, 245 ticks/s |
| roll angle P 9 | 0.076 / 0.055: every step peaks at 0.28–0.31 s and bounces 0.065–0.107 | 0 of 6 | 0.001 | cb569-3 |

Rate I = P left the roll steps within the spread of the runs on #538's gains while the rate steps'
overshoot rose about fivefold, and angle P 9 rang. An angle I is worse on the sim with a moment
into the drift (`heavy_quad`, a roll moment proportional to sideways speed, sized to read as
cb569-1): I 0.5–2 raised the largest overshoot from 0.079 to 0.10–0.17, against 0.045 for rate I =
P and 0.060 for angle P 9.

## A shorter window

The recorded steps, measured again as the step probe does but ended earlier (overshoot + / − as
means, 6 steps a run):

| Loop, run | 1.5 s | 1.25 s | 1.0 s | 0.75 s |
|---|---|---|---|---|
| Roll, cb569-1 | 0.041 / 0.034, 1 unsettled | 0.021 / 0.030 | 0.007 / 0.022 | 0.007 / 0.009 |
| Roll, cb569-4 | 0.072 / 0.009 | 0.043 / 0.000 | 0.016 / 0.000 | 0.016 / 0.000 |
| Roll, cb569-3 (angle P 9, rings) | 0.076 / 0.055 | 0.076 / 0.055 | 0.076 / 0.055 | 0.076 / 0.055 |
| Pitch, cb569-1 | 0.060 / 0.023, 1 unsettled | 0.050 / 0.019 | 0.041 / 0.017 | 0.033 / 0.012 |
| Pitch, cb569-4 | 0.052 / 0.027 | 0.040 / 0.023 | 0.030 / 0.021 | 0.020 / 0.017 |

At 1.0 s the roll-in is out of the steps that started near level (the largest − step in cb569-1,
0.067, is the restarted one) and a ringing loop still fails. Pitch creeps from 0.5 s on, so a
shorter window reads less of its creep but not none.

Flown at 1.0 s on the same gains, every step rose and settled:

| Run | Roll overshoot + / −, max | Pitch overshoot + / −, max |
|---|---|---|
| cb781-1 | 0.009 / 0.007, 0.011 | 0.023 / 0.024, 0.039 |
| cb781-2 | 0.012 / 0.006, 0.029 | 0.019 / 0.025, 0.037 |

A design search at 1.0 s (cb781-at) tuned every loop, its roll angle P to 7.01 and pitch to 7.17,
against #538's 7.13 and 6.51; it failed every roll angle P from 8.3 up, whose steps overshoot or
bounce back past 0.05.

**So:** judge the Cobra's angle steps on their first second, not on the drift after it: its
run-to-run overshoot past that (0.04–0.11) isn't a gain to tune away. `copter-autotune-realflight
--airframe titan-cobra` holds its roll and pitch angle steps, searched and step-tested, for 1.0 s.
