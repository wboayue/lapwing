# The eXplora's roll can fit a 110 ms motor lag; cancelling it whole stops its rate steps short

**Measured:** 2026-12-27, RealFlight, eXplora VTOL, Eli Field, `copter-autotune-realflight
--airframe explora` runs from its committed hover gains: `main` 6621f48b, PR #1051's fe14666b,
and three on its head 93c91c1f.
**Data:** #1051; the roll rate windows are the core fixture
`crates/lapwing/src/tuning/identify/realflight_explora_roll_windows.csv`.

Roll in the hover view is differential thrust. `main`'s 3 s identify window left 0.46 of the
rate's change unexplained and the least squares read 10 ticks of delay, the fit's ceiling
(`MAX_DELAY_TICKS`), with a 6 ms lag. The PR's 3 s window left 0.69, past its noisy gate
(0.68), so it was excited to 8 s, and the integrated fit read 5 ticks and a 113 ms lag,
15.5 rad/s² per unit moment.

The 8 s window doesn't read the lag every time. Of five recorded 8 s roll windows, one did:
fe14666b's angle-stage refit (0.612 unexplained at 8 s) and all three of 93c91c1f's first
roll windows read 10 ticks and a 2–6 ms lag on the least squares, and those three runs tuned
roll rate P 0.67–0.68, steps ending at 0.89–0.95 and rising in 156–168 ms (one of 12 not
risen), as `main`'s did.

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
0.135, ended its steps at 0.78 and the search's at 0.77, none risen. That build's step search
judged overshoot and bounce-back alone, which such steps pass; a roll or pitch rate search
keeps no result whose steps mostly don't rise (`SearchPlan::must_rise`, #1056).

The same step on the lag model, per D/P, each at the P that keeps the 65° margin, as designed
and before the step search moves P:

| D/P (s) | 0 | 0.03 | 0.06 | 0.075 | 0.09 | 0.113 |
|---|---|---|---|---|---|---|
| P | 0.23 | 0.33 | 0.56 | 0.83 | 1.10 | 1.22 |
| final | 0.45 | 0.58 | 0.79 | 0.90 | 0.91 | 0.84 |

On the sim eXplora with its motors refitted to this lag (110 ms after 8 ms;
`tests/explora.rs`'s `realflight_lagged`) at 0.01 rad/s of gyro noise, the design search's
tuned roll rate steps per cap on the lag D cancels, 3 seeds, by a search that didn't ask its
steps to rise:

| cap (ms) | 30 | 50 | 60 | 65 | 70 | 75 | 90 | none |
|---|---|---|---|---|---|---|---|---|
| designed P | 0.45 | 0.65 | 0.83 | 0.95–0.96 | 1.10–1.11 | 1.26–1.27 | 1.60 | 1.69 |
| tuned P | 0.78 | 0.92 | 0.97 | 0.98–1.05 | kept, `Kept(Worse)` | 1.07 | 1.11–1.19 | 1.25 |
| seeds risen | 3 | 3 | 3 | 1 | 0 | 0 | 0 | 0 |
| final | 0.93–0.94 | 0.96–0.98 | 0.93–0.94 | 0.89–0.93 | 0.87–0.89 | 0.82–0.84 | 0.71–0.77 | 0.69–0.72 |
| slowest rise (ms) | 172 | 168 | 176 | 176 | | | | |

60 ms sits near the edge: the search raises P from 0.83 to 0.97 there and its steps rise, at
65 ms two seeds of three don't, and at 70 ms the stage ends `Kept(Worse)`. A search that asks
them to rise (`SearchPlan::must_rise`, #1056) still tunes all three seeds at 30, 50, and 60 ms,
and one at 65 ms; the other two there, and all three from 70 ms up, end `Kept(Worse)`. At 65
and 70 ms the largest pass rises (P 1.08 and 1.17), but the verify at 0.9 times it can stop
short. On RealFlight's own
fit, the design capped at 60 ms ends its step at 0.79 (the table above), so its steps reach
the target only if the step search raises P about 1.3 times, as it does on the sim.

**Flown (2026-12-28, #1053).** In the three autotunes that kept their tick rate, all six roll
windows read the lag: 4–5 ticks and 107–114 ms, 14–15 rad/s². The capped design gave P 0.67–0.69 and
D 0.040–0.041, whose steps ended at 0.78–0.80, none risen. The search raised P 1.33–1.42 times, to
0.92–0.96, and the step tests ended at 0.94–0.98, all risen, in 154–162 ms.

The sim eXplora's own motors (a 28 ms delay, no lag) fit RealFlight's 3 s window, not this one
(#1057).

**So:** a copter's rate design cancels at most 60 ms of a fitted lag
(`COPTER_MAX_CANCELLED_LAG_S`), the Quail X4's median spin-up (42–68 ms:
[quail-x4-thrust.md](quail-x4-thrust.md)); a fit at or under 60 ms is cancelled whole.
