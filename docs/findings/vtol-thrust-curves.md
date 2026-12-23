# The eXplora's and the Titan Cobra's thrust go as motor command^1.8

**Measured:** 2026-12-22, RealFlight, eXplora VTOL and Titan Cobra VTOL, Eli Field, calm,
seven and six open-loop `channel-sweep-realflight --script` runs, read with `thrust_curve`
(`lapwing-tools`). **Data:** [#759](https://github.com/wboayue/lapwing/issues/759#issuecomment-7965446803).

Each run spun the motors to 0.5 on the ground for 1 s, then stepped them together to a command c
for 1.2 s; the Cobra's front lift rotors ran 0.035 above its rear ones, which keeps its nose-heavy
hover level (#438). Body-z specific force over g is the thrust-to-weight ratio at any tilt, as on
the QuadCopterX ([quadcopterx-thrust.md](quadcopterx-thrust.md)), but its 40 ms skip and
zero-climb read don't carry over:

- **Spin-up:** the eXplora's motors reach 63% of a step in 0.10–0.14 s, so a window opened
  early catches them still rising. The Cobra's take 0.02–0.03 s, but it climbs at up to 1.7 g
  meanwhile, so spin-up and inflow overlap.
- **Inflow:** thrust falls by 0.044–0.074 T/W per m/s up the thrust axis on the eXplora,
  0.09–0.17 on the Cobra, more at higher command.

So each window, from liftoff to 15–20° of tilt or 3–4 m/s along the thrust axis, is fitted to
both at once: T/W(t) = T − B·e^(−t/τ) − k·v, with T the static thrust at zero inflow. Each
eXplora fit leaves 0.0004–0.008 T/W rms; the Cobra's, 0.001–0.045 (worst at the highest
commands, which climb fastest).

| Airframe | n (T/W = (c / c_hover)^n) | Hover command | RMS log residual: free, quadratic, linear |
|---|---|---|---|
| eXplora | 1.77 | 0.729 | 0.003, 0.020, 0.066 |
| Titan Cobra | 1.83 | 0.555 | 0.008, 0.027, 0.125 |

The hovers agree with flight: the Cobra's 0.555 against 0.562 from a steady descent (#433) and
ArduPilot's √`Q_M_THST_HOVER` = 0.567; the eXplora's 0.729 within its closed-loop hovers' motors,
0.70–0.80 ([explora-thrust.md](explora-thrust.md)).

**So:** RealFlight's props on all three airframes measured read n 1.77–1.85, near quadratic, and
`thrust_curve_exponent` 0.5 linearizes them to within setpoint^0.89–0.92, as it does the
QuadCopterX's; a backend or sim model of these airframes takes quadratic motors.
