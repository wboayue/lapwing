# The QuadCopterX's thrust goes as motor command^1.85

**Measured:** 2026-12-07, RealFlight, QuadCopterX, Evergreen, six open-loop
`channel-sweep-realflight --script` runs. **Data:** #360.

Each run spun all four motors to 0.5 on the ground for 1 s, then stepped them together to a
command c and lifted off. In the air the body-z specific force (`-acceleration_body_z`) is
thrust/mass whatever the tilt. Open loop, the quad tips within about 0.3 s, so only the liftoff
window counts: from 40 ms after the step (spin-up) while tilt < 3° and climb < 2 m/s. Thrust falls
with climb (inflow, up to 0.11 g per m/s), so each window's straight-line fit against climb is
read at zero climb.

| Motor command | 0.65 | 0.70 | 0.75 | 0.80 | 0.90 | 1.00 |
|---|---|---|---|---|---|---|
| T/W | 1.233 | 1.416 | 1.627 | 1.823 | 2.186 | 2.791 |

The log-log fit is T/W = (c / 0.580)^1.85. A quadratic fits with an rms log residual of 0.027
(hover at 0.594), a linear one 0.125 (hover at 0.445). The quadratic hover agrees with the
closed-loop ones: mean motor 0.606 (`airframes::quadcopter_x`) and 0.584 over #736's runs.

The eXplora and the Titan Cobra read 1.77 and 1.83 ([vtol-thrust-curves.md](vtol-thrust-curves.md)).

**So:** the QuadCopterX's props are quadratic, and the `thrust_curve_exponent` that linearizes
them is 0.5
([`DEFAULT_THRUST_CURVE_EXPONENT`](../../crates/lapwing/src/stabilizers/copter.rs)). A
model whose motors spin up slower, or which climbs hard in its spin-up, needs both fitted at once
(`thrust_curve`, [vtol-thrust-curves.md](vtol-thrust-curves.md)).
