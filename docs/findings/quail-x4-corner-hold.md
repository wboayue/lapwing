# RealFlight holds a corner of the Quail X4's box down while the rest of it lifts

**Measured:** 2026-12-27, RealFlight, the Quail X4 box model (`quail-x4-model`, its only ground
contact a 310 × 310 × 100 mm box, bottom 72.6 mm below the center of mass), Eli Field;
open-loop captures (`channel-sweep-realflight`, all four motors stepped from 0.30 to 0.55) and
`main`'s scripted liftoffs (`copter-auto-realflight --airframe quail-x4 flights/figure_eight.csv
--end land --record`), read by [`quail-x4-corner-hold.py`](quail-x4-corner-hold.py).
**Data:** #985, #1028.

## Open loop: the same command, two kinds of liftoff

All four motors at 0.55 (1.21 times the weight on the Quail's thrust curve, `2.96 · 0.55^1.50`).
"Touching" runs from the step until RealFlight's `is_touching_ground` stays 0 for 50 ms:

| Capture | Touching, s | CG rise then, mm | Roll then, ° | Pitch then, ° | Pitch acceleration over the next 0.2 s, rad/s² |
|---|---|---|---|---|---|
| arm1a-1 | 0.190 | 1 | 0.3 | 0.3 | 4.5 |
| arm1a-4 | 0.200 | 9 | 0.3 | 1.0 | 3.6 |
| arm1a-5 | 0.160 | 5 | 0.3 | 0.4 | 3.8 |
| arm1a-2 | 0.540 | 154 | −30.4 | 50.3 | 0.5 |
| arm1a-3 | 0.400 | 45 | 6.4 | 10.9 | 6.4 |

- Three lift off pitching nose up with roll under 0.3°, as a rigid box on push-only corners
  does. Their nose-up acceleration free of the ground, 3.6–4.5 rad/s² (median 3.8), is
  RealFlight's pitch trim: 0.10–0.13 N·m on the sim Quail's pitch inertia, 0.0283 kg·m². The
  sim's box corners under the same step and a 0.10 N·m trim (#1028's diagnostic) leave the
  ground at 0.15 s, pitching up at 60°/s at 0.4 s, where these read 62–79°/s.
- Two keep a rear corner on the ground for 0.40–0.54 s while the center of mass rises 45–154 mm,
  and roll ±6–30° with all four commands equal: arm1a-2 rolls left on its rear-left corner,
  arm1a-3 right on its rear-right.
- A corner that only pushes can't do that. About the center of mass, a rear-left corner's push
  rolls the body right, toward its other rear corner. About a corner held fast, thrust over the
  weight rolls and pitches the body equally, away from the other corners
  (`(T − m·g)·a` about each axis, `a` the half side). So RealFlight's ground holds a touching
  corner, against more than a newton of thrust over the weight, in some liftoffs and not others
  from the same state.

## Closed loop: `main`'s 50 liftoffs

From first motion (roll and pitch rates summing over 0.5°/s), how long the lowest bottom corner
stays within 5 mm of its rest height (until it stays clear for 10 ticks), on the recorder's wall
clock, which RealFlight's physics follows
([realflight-physics-follows-the-wall](realflight-physics-follows-the-wall.md)). The corners'
heights come from the recorded altitude (1 mm resolution) and attitude. The thrust's upward part
over the weight is estimated from the motor commands, each lagged 60 ms, on the Quail's curve:

| Liftoffs | Count | Corner down past first motion, s | CG rise then, mm | Tilt then, ° | Lift/weight at first motion | Peak lift/weight while down |
|---|---|---|---|---|---|---|
| Clean (peak tilt ≤ 10°) | 45 | 0.108–0.245 (median 0.137) | 6–16 (median 7) | 0.1–2.9 | 0.94–1.07 | 1.13–1.26 |
| Upsets | 5 | 0.186–0.361 (median 0.308) | 19–97 (median 41) | 4.2–27.3 | 0.97–1.02 | 1.14–1.25 |

The upsets, with three of #985's other upsets on later builds:

| Recording | Corner down past first motion, s | CG rise, mm | Roll, ° | Pitch, ° | Tilt, ° | Peak tilt, ° | Peak lift/weight while down |
|---|---|---|---|---|---|---|---|
| armr0-1 | 0.186 | 19 | −1.1 | 4.1 | 4.2 | 71.0 | 1.18 |
| armr0-3 | 0.298 | 34 | 4.9 | 5.7 | 7.5 | 10.1 | 1.25 |
| armr0-4 | 0.335 | 78 | 22.4 | 7.4 | 23.5 | 179.6 | 1.14 |
| armpmain-2 | 0.361 | 97 | −17.5 | 21.3 | 27.3 | 74.1 | 1.15 |
| armpmain-7 | 0.308 | 41 | −6.2 | 7.5 | 9.7 | 53.1 | 1.23 |
| armold-7 | 0.281 | 41 | −3.6 | 10.2 | 10.8 | 37.1 | 1.20 |
| armr2-13 | 0.294 | 41 | 7.5 | 6.1 | 9.7 | 46.7 | 1.24 |
| f8-main-0756-3 | 0.372 | 75 | 10.3 | 17.9 | 20.6 | 71.5 | 1.21 |

- In every upset one corner stays down while the center of mass rises 19–97 mm, the box
  turning about that corner: rolling left on a left one, right on a right one, and pitching nose
  up. In the clean liftoffs the corners leave together, the center of mass up 6–16 mm when the
  last one clears.
- First motion comes as the thrust reaches the weight (0.94–1.07 times it). While the corner is
  down the thrust peaks at 1.13–1.26 times the weight, in clean liftoffs and upsets alike, and in
  the longest upsets falls to 0.79–0.85 by the time the corner clears as the loop cuts motors: the
  hold ends on no thrust ratio.
- Up to first motion (0.15–0.18 s) the loop's motor commands and moments in an upset match the
  sim's on the same tick schedule within 0.01 and 0.07; they part at first motion, where
  RealFlight's box starts turning about a corner and the sim's pitches up on its rear edge
  (#1028's diagnostic, armpmain-7 and armr0-4). From there RealFlight drives a motor to 0.02–0.04,
  where the sim's least stays at 0.48 and 0.37.

**So:** the sim's contact points push and never hold, so they leave out this hold; a test
stresses a liftoff with a corner pinned instead, for a set time past the thrust passing the
weight (`SimCopter::with_pinned_contact_point`, the sim README's **Limits**). A liftoff that tips
is disarmed by the [liftoff guard](../architecture/flight-loop.md#liftoff-guard).
