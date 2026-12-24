# Quail X4's thrust goes as motor command^1.50

**Measured:** 2026-12-24, RealFlight, Quail X4 (`rfx/quail_x4.RFX` from
[quail-x4-model](https://github.com/wboayue/quail-x4-model)), Evergreen, six open-loop
`channel-sweep-realflight --script` runs read by `thrust_curve --motors 0,1,2,3`. **Data:** #956.

Each run spun all four motors to 0.3 on the ground for 1 s, then stepped them together to a
command c and lifted off; `thrust_curve` fits each liftoff window to static thrust, spin-up and
inflow ([quadcopterx-thrust.md](quadcopterx-thrust.md) has the method). A 0.5 spin-up, the
QuadCopterX's, already lifts Quail X4 off.

| Motor command | 0.55 | 0.60 | 0.65 | 0.70 | 0.80 | 0.90 |
|---|---|---|---|---|---|---|
| Static T/W | 1.342 | 1.555 | 1.822 | 2.057 | 2.424 | 2.811 |
| Spin-up τ (s) | 0.057 | 0.055 | 0.068 | 0.065 | 0.042 | 0.060 |

The free log-log fit is T/W = (c / 0.443)^1.50, rms log residual 0.025; quadratic and linear
fits leave 0.087. At full command that is T/W 3.39. The two highest commands' windows are the
shortest (47–51 rows) and fit worst (rms 0.034, 0.089).

Open loop, every run pitched nose up, 6–20° 0.35 s after the step, with under 1° of roll.

**So:** Quail X4's `thrust_curve_exponent` is 1/1.50 and its hover motor command 0.443
(`lapwing-sitl-realflight`'s `airframes::quail_x4`); `lapwing-sim`'s `airframes::quail_x4`
takes the exponent, T/W 3.39 and a 0.06 s motor lag from these runs. Its props are much
stronger for its weight than the QuadCopterX's (hover at 0.594, T/W 2.79).
