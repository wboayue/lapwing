# A quiet least-squares fit reads a short motor lag beside a drag torque as a long lag its moment weights cancel

**Measured:** 2026-12-27, `lapwing-sim`, the sim QuadCopterX (drag center 5.2 cm above the CG,
[quadcopterx-fall-rights.md](quadcopterx-fall-rights.md)) yaw-trimmed and shaped as RealFlight's
fits read it (8 ms actuator delay, 3 ms motor lag), flown as a board flies the copter autotune:
core's defaults (rate P 0.15, angle D 0.1) on the `FusionNav` estimate of synthesized
readings, the fit and design spread at 1,400 rows a tick, the autotune started after a 12 s
hover, 10 seeds a cell, no gyro noise unless said. **Data:** #1039 (the sweep patch and its
outputs).

The least squares fits the rate's change to the last two rates and three moments at each delay.
With no gyro noise the first roll rate window is quiet (residual 0.00008–0.00015 rad/s,
0.02–0.05 of the rate's change unexplained) and keeps that fit. It reads the delay (3 ticks)
and about the acceleration (~35 rad/s² against ~31), but the 3 ms lag as 57 ms (angle D 1.0)
or 0.5–33 s, a pole at or past 1 (angle D 0.1), with moment weights like
`[0.068, −0.022, −0.037]`, whose zero sits on the lag's pole (0.912 against 0.9325): the fit
hardly depends on the pole. The share of the weights left at the pole,
`|m₀ + m₁/p + m₂/p²| / Σ|mᵢ|`, is under 0.23 on those fits.

The term it has no column for is the drag torque, which follows sideways speed, slow and
correlated with the rate's history. The estimate isn't the cause: it equals the true rate to
about 1e-6 rad/s, and an `f64` least squares on the recorded window reads the same.

| Plant (main, angle D 0.1) | Autotunes completed of 10 |
|---|---|
| RealFlight-shaped | 0 |
| without the yaw trim | 0 |
| without the actuator delay | 0 |
| without the drag torque | 10 |
| at a 10 ms motor lag | 1 |
| at a 20 ms motor lag | 10 |
| the sim QuadCopterX (15 ms lag) with the 8 ms delay | 10 |

A standalone model of the axis (3 ms lag, the delay, the drag torque) fits the lag as 3.4 s
with 0.007 of the weights left at its pole, and 3.0 ms exactly with the drag torque off.

The share on every quiet least-squares fit, the sim's at no noise and the recorded windows:

| Windows | Under 0.25 | 0.25–1 |
|---|---|---|
| RealFlight-shaped, angle D 0.1 | 32 of 34 (to 0.126; the other 2 at 7.0 or more) | 0 |
| RealFlight-shaped, angle D 1.0 | 33 (to 0.227) | 4 |
| RealFlight-shaped, `initial_gains` start | 25 (to 0.212) | 14 |
| at a 10 ms motor lag | 21 (to 0.217) | 3 |
| the sim QuadCopterX | 1 (0.224; 46 ms read for 15) | 20 (from 0.26) |
| at a 20 ms motor lag | 0 | 20 (0.33–1) |
| RealFlight's QuadCopterX ×4 and eXplora ×2 (core's fixtures) | 0 | 0 (40.9 or more, or no lag pole) |
| HIL's true rates ×12 (core's fixture) | 0 | 0 (8.9 or more, or no lag pole) |
| any sim window at 0.005 rad/s of gyro noise or more | 0 | 0 |

The misread lags design loops that fail: at angle D 1.0 rate P 0.63 and D 0.036, which
limit-cycles at the ±1 moment at 0.25 rad/s and leaves the yaw rate search unsettled
(`YawRate NotSettled`); at angle D 0.1 a pole past 1 (`Design(NotALag)`), or a design that
diverges in its hold and tilts to 48° (`RollRate Tilt`). Through 0.01 rad/s of gyro noise the
same windows leave 0.77–0.78 unexplained, read noisy, and take the 8 s extension and the
integrated fit, which reads the lag as 2.6–3.1 ms. The integrated fit on the unextended 3 s
window reads 56 ms: the extension matters, not only the fit.

**So:** a quiet window whose weights leave under half their weight at the lag's pole takes the
noisy window's extension, then the integrated fit if its lag still reads cancelled at the end
(`CANCELLED_LAG_SHARE` in core
`tuning/identify.rs`; [autotune design search](../architecture/autotune-design-search.md),
*Noisy windows*). The sim's shares spread from 0.005 to 1 with no gap, up to 0.494 and from
0.523 on the sim QuadCopterX at its 15 ms lag, so the threshold has no margin on the sim; the
recorded windows fit a lag under 3.2 ms or none, where the share is large whatever the
weights, so they don't test it.
