# The QuadCopterX is righted by its own fall: drag acts 4.3 cm above its center of mass

**Measured:** 2026-12-19, RealFlight, QuadCopterX, Evergreen, calm, twelve
`copter-companion-realflight --record` runs, each flown from `link_pilot`: a hover at 70 m, then
a roll streamed at a body rate (170, 360, or 720°/s, the full-scale roll rate raised to pass it),
stopped; the last rates fly 0.18–0.20 s until the rate-stream timeout hands over to
`HoldCommander`. Eight on main (`m*`, a1ca2fe1), four on #902's head (`b*`, d16e7ac2, a
thrust floor while inverted). **Data:** #892.

**The fall rights it.** RealFlight rolls the QuadCopterX toward upright in proportion to the air
crossing it sideways: 1.90 rad/s² of roll per m/s of air along body y, the top pushed downwind.
That is drag acting above the center of mass, 4.3 cm on the fitted inertia and drag (the `.RFX`
puts the props 10 cm above it). A vehicle falling tilted meets air from below its low side, so
the fall turns it upright; with the motors near idle, inverted, nothing else does. Pitch isn't
fitted (the runs roll), and is taken as the same.

## The fit

Planar roll and vertical models, each motor's command through a first-order lag, thrust
`command^1.85` ([quadcopterx-thrust.md](quadcopterx-thrust.md)), `f` that thrust over one
motor's full thrust:

- Roll: `ṗ = K · (f₀ + f₂ − f₁ − f₃) − d · p − A · v_y`, `v_y` the air's velocity along body y.
- Vertical: specific force `G · Σf · cos(tilt) − k · v`.

Roll is fitted by replaying each run open loop from its recorded motor commands (from 0.05 s
before the roll to 0.7 s after the handover) and minimizing the roll rate's error (Nelder–Mead);
the vertical by least squares on the recorded vertical acceleration, through the same lag.

| Quantity | RealFlight, 12 runs | 8 runs (m360, m360b, m360c, m720a, b\*) | `airframes::quad_x` |
|---|---|---|---|
| Roll acceleration per unit differential `K` | 69.3 rad/s² | 70.5 | 53 (on `command²`) |
| Motor lag | 26 ms | 17 ms | 30 ms |
| Rotational damping `d` | 0.58 /s | 0.64 | 0.2 |
| Roll per m/s along body y `A` | 1.90 rad/s² | 1.99 | none |
| Thrust-to-weight at full command | 2.56 | 2.59 | 2.4 |
| Linear drag `k` | 0.62 /s | 0.50 | 0.3 |

`airframes::quadcopter_x()` takes the twelve-run fit, with the `.RFX`'s mass (1.67 kg) and prop
hubs (0.154 m from each axis) setting the inertia and drag center: inertia
`= 0.154 m · max thrust / K`, height `= A · inertia / (k · mass)`. Only the ratios matter: another
arm scales inertia and height together.

The thrust-to-weight reads 2.56 here against 2.79 in the liftoff windows of
[quadcopterx-thrust.md](quadcopterx-thrust.md): thrust falls with climb, and the liftoff fit is
read at zero climb, where these windows span climbs and falls up to 7 m/s. Neither run shows idle
thrust or a spin-down effect beyond the lag.

**Residuals**, without and with `A` (the others refitted without it):

| | Without `A` | With `A` |
|---|---|---|
| Roll acceleration rms, least squares, all ticks (12 runs) | 6.77 rad/s² | 4.79 |
| The same, motors near idle (Σf < 0.1) | 11.6 rad/s² | 4.4 |
| Open-loop replay, roll rate rms (12 runs) | 110 °/s | 38.7 |
| Open-loop replay, roll rate rms (8 runs) | 84 °/s | 22.9 |

With `A`, each replay's altitude stays within 0.34 m of RealFlight's but the 170°/s runs'
(0.23–1.49 m: they replay 1.8–2.1 s against the others' 1.0–1.3 s). The worst roll-rate replay is a 170°/s
run (70 °/s rms); by run, 9–52 °/s for the rest.

## Closed loop against RealFlight

`tests/quadcopter_x.rs` flies `quadcopter_x()` the runs' way: under RealFlight's steady yaw
torque and its yaw trim (`tests/common/yaw.rs`), the full-scale rate raised, each run's stream
length, the last rates for 0.2 s, then `HoldCommander`. Main's runs:

| Run | Rate | Tilt at hold RF / sim | Lost RF / sim | Level < 10° RF / sim | Sim lost, drag through the center |
|---|---|---|---|---|---|
| m170a | 170°/s | 168° / 167° | 10.3 / 11.0 m | 1.60 / 1.15 s | 19.9 m |
| m170b | 170°/s | 165° / 163° | 11.6 / 12.1 m | 1.55 / 0.97 s | 17.6 m |
| m170c | 170°/s | 123° / 123° | 12.8 / 13.8 m | 0.32 / 0.64 s | 17.6 m |
| m360b | 360°/s | 64° / 62° | 1.1 / 3.8 m | 2.65 / 2.50 s | 6.7 m |
| m360d | 360°/s | 74° / 72° | 7.5 / 5.2 m | 3.12 / 2.17 s | 6.3 m |
| m360c | 360°/s | 114° / 113° | 6.0 / 5.6 m | 1.00 / 1.03 s | 7.7 m |
| m360 | 360°/s | 164° / 166° | 5.4 / 4.9 m | 0.82 / 0.83 s | 6.4 m |
| m720a | 720°/s | 164° / 169° | 2.5 / 2.0 m | 2.08 / 1.75 s | 2.1 m |

Handed over past 110°, the sim loses within 1.0 m of RealFlight's height and comes level within
0.6 s of it; with the drag through the center of mass the 170°/s runs lose 4–9 m more. Between 60° and 75° the height lost jumps from about
1 m to 5–8 m in both, with a few degrees of handover: the sim's jump falls near 60°, RealFlight's
near 70°. At 720°/s the time to level jumps with the handover angle: 0.4–1.8 s here over 98–176°, and
RealFlight's two runs took 2.08 s (m720a, 164°) and 0.32 s (b720a, 169°).

Peak roll rates after the handover reach 458–508°/s in RealFlight's 170°/s runs: the fall spins
the vehicle up past the rate it was rolled at.

**So:** a hold's recovery from upside down on the QuadCopterX is tested on
`airframes::quadcopter_x()`, which carries the drag's torque
([`lapwing-sim` README](../../crates/lapwing-sim/README.md#limits)); `quad_x` and the other
airframes keep the drag through their center of mass.
