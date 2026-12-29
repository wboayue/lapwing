# A little gyro noise costs the least squares a long motor lag: it reads the Quail X4's 60 ms as delay, and the design rings

**Measured:** 2026-12-28, RealFlight, Quail X4, Eli Field, `copter-autotune-realflight
--airframe quail-x4`: two runs on `main` a0ba26b6 (the second with `--rate-p-scale 1.43`), three
on d831379a, the lag check at a limit of 0.06. On the limit of 0.03: the
Titan Cobra once (e5516764 with docs uncommitted), the eXplora three times, QuadCopterX once, and the Quail X4 once
more (9d690007). `lapwing-sim`'s `quail_x4()` with a delay and white gyro noise added.
**Data:** #959. Core's fixtures `realflight_quail_x4_windows.csv` and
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
  0.038–0.040, whose steps end at 0.76–0.79 without rising; the search, which accepts such steps
  ([#1056](https://github.com/wboayue/lapwing/issues/1056)), raised it to P 0.90–0.96: rise
  152–159 ms, final 0.96–0.99, no overshoot. Before, P 0.67–0.70 rose in 156–168 ms
  ([explora-roll-lag.md](explora-roll-lag.md)).

**RealFlight's Quail X4 has about 20–24 ms of delay before its motor lag,** not the 40 ms the
least squares' ceiling suggested: the integrated fits read 6–8 ticks, the hold's one included.
On the sim the airframe's P 1.08 hovers quietly through 20 ms, as RealFlight's does, and
limit-cycles from 24 ms.

**What it leaves (sim).** Of 121 autotunes at 0–24 ms of delay and 0–0.02 rad/s of noise, `main`
completes 84 and the check 119 (115 at a limit of 0.06). The two it doesn't have the Quail's
lighter 34-part inertia ([quail-x4-parts-inertia.md](quail-x4-parts-inertia.md)) at 20 ms and
0.002 rad/s. From P 0.756 it completes 55 of 57 (`main` 18, 49 at 0.06); the two are the 34-part
inertia at 16 ms and 0.001 rad/s ([#1061](https://github.com/wboayue/lapwing/issues/1061)).

Completing isn't reading the lag. From core's defaults with no delay and 0.002–0.005 rad/s of
noise, the sim's Quail X4 completes, but its 8 s windows read the 60 ms lag as 1.0–1.5 ms behind
7–8 ticks, leave 0.016–0.022, and are kept: rate P ends at 0.34 with D near 0, against 2.55 and
0.1075 on the clean plant. Cautious, not ringing, as the sim QuadCopterX's are
([#1055](https://github.com/wboayue/lapwing/issues/1055)). No RealFlight window has done this.
