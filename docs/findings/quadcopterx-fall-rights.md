# The QuadCopterX is righted by its own fall: drag acts 5.2 cm above its center of mass

**Measured:** 2026-12-19, RealFlight, QuadCopterX, Evergreen, calm, twelve
`copter-companion-realflight --record` runs, each flown from `link_pilot`: a hover at 70 m, then
a roll streamed at a body rate (170, 360, or 720°/s, the full-scale roll rate raised to pass it),
stopped; the last rates fly 0.18–0.20 s until the rate-stream timeout hands over to
`HoldCommander`. Eight on main (`m*`, a1ca2fe1), four on #902's head (`b*`, d16e7ac2, a
thrust floor while inverted). **Data:** [#892's run table](https://github.com/wboayue/lapwing/issues/892#issuecomment-7875010793).

**Tick-rate screen** (flight-check's comparable runs: a run below ~245 Hz around its event is
dropped): three runs fail around their roll and are left out of the fit and of the sim's
asserted rows. m170c ran 239 Hz over the roll's second with 12 ticks past 6 ms; m720a logged 37
of 50 rows in the fit window's last 0.2 s; b720a ran 236 Hz at the roll and 154–186 Hz through
the recovery. Both 720°/s runs are among them, so the fit spans 170 and 360°/s rolls.

**The fall rights it.** RealFlight rolls the QuadCopterX toward upright in proportion to the air
crossing it sideways: 2.04 rad/s² of roll per m/s of air along body y, the top pushed downwind.
That is drag acting above the center of mass, 5.2 cm on the fitted inertia and drag (the `.RFX`
puts the props 10 cm above it). A vehicle falling tilted meets air from below its low side, so
the fall turns it upright; with the motors near idle, inverted, nothing else does. Pitch isn't
fitted: the rolls barely excite it, and a least-squares fit of the pitch axis reads 22–26
rad/s² per unit of differential and 0.19–0.27 rad/s² per m/s, neither trustworthy on so little
pitch motion.

## The fit

Planar roll and vertical models, each motor's command through a first-order lag, thrust
`command^1.85` ([quadcopterx-thrust.md](quadcopterx-thrust.md)), `f` that thrust over one
motor's full thrust:

- Vertical: specific force `G · Σf · cos(tilt) − k · v`, by least squares on the recorded
  vertical acceleration.
- Roll: `ṗ = K · (f₀ + f₂ − f₁ − f₃) − d · p − A · v_y`, `v_y` the air's velocity along body y,
  fitted by replaying each run open loop from its recorded motor commands (from 0.05 s before
  the roll to 0.7 s after the handover), the vertical fit's `G` and `k` driving the fall, and
  minimizing the roll rate's error (Nelder–Mead).

| Quantity | 9 runs, screened (shipped) | All 12 runs | `airframes::quad_x` |
|---|---|---|---|
| Roll acceleration per unit differential `K` | 66.5 rad/s² | 69.4 | 53 (on `command²`) |
| Motor lag | 15 ms | 26 ms | 30 ms |
| Rotational damping `d` | 0.51 /s | 0.55 | 0.2 |
| Roll per m/s along body y `A` | 2.04 rad/s² | 1.93 | none |
| Thrust-to-weight at full command (`4G/g`) | 2.57 | 2.56 | 2.4 |
| Linear drag `k` | 0.57 /s | 0.62 | 0.3 |

`A` holds across the run sets (1.90–2.04 rad/s² with any of the slow runs in or out); the motor
lag doesn't (26 ms with them, 14–15 ms without), so the lag is the fit's weakest number.

`airframes::quadcopter_x()` takes the screened fit, with the `.RFX`'s mass (1.67 kg) and prop
hubs (0.154 m from each axis) setting the inertia and drag center: inertia
`= 0.154 m · max thrust / K`, height `= A · inertia / (k · mass)`. Only the ratios matter: another
arm scales inertia and height together.

The thrust-to-weight reads 2.57 here against 2.79 in the liftoff windows of
[quadcopterx-thrust.md](quadcopterx-thrust.md): thrust falls with climb, and the liftoff fit is
read at zero climb, where these windows span climbs and falls up to 10 m/s. None of the runs
shows idle thrust or a spin-down effect beyond the lag.

**Residuals** on the nine runs, without and with `A` (the others refitted without it):

| | Without `A` | With `A` |
|---|---|---|
| Roll acceleration rms, least squares, all ticks | 6.39 rad/s² | 4.67 |
| The same, motors near idle (Σf < 0.1) | 10.1 rad/s² | 4.4 |
| Open-loop replay, roll rate rms | 92 °/s | 26.8 |

With `A`, each replay's altitude stays within 0.44 m of RealFlight's; by run, the replay's roll
rate is 11–38 °/s rms.

## Closed loop against RealFlight

`tests/quadcopter_x.rs` flies `quadcopter_x()` the runs' way: under RealFlight's steady yaw
torque and its yaw trim (`tests/common/yaw.rs`), the full-scale rate raised, each run's stream
length, the last rates for 0.2 s, then `HoldCommander`. Main's runs:

| Run | Rate | Tilt at hold RF / sim | Lost RF / sim | Level < 10° RF / sim | Sim lost, drag through the center |
|---|---|---|---|---|---|
| m170a | 170°/s | 168° / 167° | 10.3 / 10.8 m | 1.60 / 1.19 s | 19.7 m |
| m170b | 170°/s | 165° / 163° | 11.6 / 12.1 m | 1.55 / 1.04 s | 18.0 m |
| m170c (slow) | 170°/s | 123° / 121° | 12.8 / 13.9 m | 0.32 / 0.61 s | 18.1 m |
| m360b | 360°/s | 64° / 63° | 1.1 / 2.9 m | 2.65 / 2.50 s | 8.6 m |
| m360d | 360°/s | 74° / 73° | 7.5 / 5.3 m | 3.12 / 2.18 s | 6.6 m |
| m360c | 360°/s | 114° / 115° | 6.0 / 5.5 m | 1.00 / 0.99 s | 7.6 m |
| m360 | 360°/s | 164° / 168° | 5.4 / 4.8 m | 0.82 / 0.79 s | 6.3 m |
| m720a (slow) | 720°/s | 164° / 168° | 2.5 / 2.0 m | 2.08 / 1.77 s | 2.0 m |

Every run here is in the fit's set or was screened out of it: none is held out, so this checks
the closed loop against the runs the plant was fitted to, not a prediction.

Handed over past 110°, the screened runs lose within 0.6 m of RealFlight's height and come level
within 0.51 s of it; with the drag through the center of mass the 170°/s runs lose 6–9 m more.
Between 60° and 75° the height lost jumps from about 1 m to 5–8 m in both, with a few degrees of
handover: the sim's jump falls near 60°, RealFlight's near 70°. At 720°/s the time to level
jumps with the handover angle: 0.4–1.8 s here over 96–177°, and RealFlight's two runs took
2.08 s (m720a, 164°) and 0.32 s (b720a, 169°), both slow runs.

Peak roll rates after the handover reach 484–508°/s in RealFlight's screened 170°/s runs: the
fall spins the vehicle up past the rate it was rolled at.

**So:** a hold's recovery from upside down on the QuadCopterX is tested on
`airframes::quadcopter_x()`, which carries the drag's torque
([`lapwing-sim` README](../../crates/lapwing-sim/README.md#limits)); `quad_x` and the other
airframes keep the drag through their center of mass.
