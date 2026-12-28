# The eXplora's roll fits a 110 ms motor lag; cancelling it whole stops its rate steps short

**Measured:** 2026-12-27, RealFlight, eXplora VTOL, Eli Field, two `copter-autotune-realflight
--airframe explora` runs from its committed hover gains: `main` 6621f48b and PR #1051's fe14666b.
**Data:** #1051; the roll rate windows are the core fixture
`crates/lapwing/src/tuning/identify/realflight_explora_roll_windows.csv`.

Roll in the hover view is differential thrust. `main`'s 3 s identify window left 0.46 of the
rate's change unexplained and the least squares read 10 ticks of delay, the fit's ceiling
(`MAX_DELAY_TICKS`), with a 6 ms lag. The PR's 3 s window left 0.69, past its noisy gate
(0.68), so it was excited to 8 s, and the integrated fit read 5 ticks and a 113 ms lag,
15.5 rad/s² per unit moment.

**The lag is the better model.** Each fit held fixed, with only a trim constant refitted, then
predicted the rate from the moments of the five recorded roll windows: main's and the PR's
first stage, each run's angle-stage refit, and #539's run 3. The table gives the share of the
integrated rate change each fit leaves unexplained:

| Fit | main 3 s | PR 8 s | main refit | PR refit | #539 run 3 |
|---|---|---|---|---|---|
| integrated: 5 ticks, 113 ms | 0.10 | 0.23 | 0.13 | 0.36 | 0.14 |
| least squares: 10 ticks, 6 ms | 0.45 | 0.51 | 0.47 | 0.50 | 0.38 |

The lag model also reproduces the flown rate steps (0.25 s of 1 rad/s). Each row below gives
the gains flown, then the step's rise and final value: as measured, on the lag model, and on
the delay model.

| Gains flown | RealFlight | lag model | delay model |
|---|---|---|---|
| main's design, P 1.01, D 0.0063 | 123 ms, 1.20 | 112 ms, 1.33 | 128 ms, 0.99 |
| main's tune, P 0.70 | 163 ms, 0.95 | 148 ms, 1.06 | not risen, 0.85 |
| the PR's design, P 1.19, D 0.135 | not risen, 0.78 | not risen, 0.83 | not risen, 0.57 |
| #539's tune, P 0.65, D 0.0017 | 161–173 ms, 0.88–0.96 | 152 ms, 1.04 | not risen, 0.83 |

**Cancelling the lag whole stops the steps short.** The rate design sets D/P to the fitted
lag, so the PD's zero cancels the motor's pole. D acts on the measured rate and not on the
setpoint, so the setpoint meets that pole: a 113 ms lag on a 0.25 s step. The PR's design, D
0.135, ended its steps at 0.78 and the search's at 0.77, none risen. The step search passed
them anyway, since it reads only overshoot and bounce-back (#1056).

The same step on the lag model, per D/P, each at the P that keeps the 65° margin, as designed
and before the step search moves P:

| D/P (s) | 0 | 0.03 | 0.06 | 0.075 | 0.09 | 0.113 |
|---|---|---|---|---|---|---|
| P | 0.23 | 0.33 | 0.56 | 0.83 | 1.10 | 1.22 |
| final | 0.45 | 0.58 | 0.79 | 0.90 | 0.91 | 0.84 |

On the sim eXplora with its motors refitted to this lag (110 ms after 8 ms;
`tests/explora.rs`'s `realflight_lagged`) at 0.01 rad/s of gyro noise, the design search's
tuned roll rate steps rise within 176 ms and end at 0.93–0.94 with D/P capped at 60 ms, the
search raising P from 0.83 to 0.97 (3 seeds). Uncapped, and capped at 90 or 75 ms, none rise,
and they end at 0.69–0.72, 0.71–0.77, and 0.82–0.84, the search lowering P from each design. The sim eXplora's own motors (a 28 ms delay, no lag) fit RealFlight's 3 s window, not
this one (#1057).

**So:** a copter's rate design cancels at most 60 ms of a fitted lag
(`COPTER_MAX_CANCELLED_LAG_S`), the longest motor spin-up of a copter in the repository
(Quail X4's 42–68 ms, median 60: [quail-x4-thrust.md](quail-x4-thrust.md)).
