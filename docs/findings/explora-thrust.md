# The eXplora's hover needs thrust 0.79–0.94 by condition and cruises at 0.86; its prop loses thrust faster at part throttle

**Measured:** 2026-11-03, RealFlight, eXplora VTOL, Eli Field, calm,
`flights/explora_back_ramp.csv` runs 1–5 (#399), and `flights/explora_loops.csv` runs 2–3
(#630). **Data:** #651.

Thrust setpoints (`sp_thrust`) flown on `thrust_curve_exponent` 2, the median over each steady
leg (|climb| < 0.3 m/s); the motor command is 0.9 · sp². The recorder's `thrust` column is after
that squared curve, `sp²`: 0.863 cruise reads 0.745 there, which is where an earlier "level thrust 0.76" came from (#342).

| Leg | Setpoint |
|---|---|
| Slow hover leg, belly first at the tilt cap (1.1 m/s), 30 and 80 m | 0.88 (0.879 → 0.893 over 60 s) |
| Hover leg along the span at 3 m/s, 30 m | 0.91 |
| Level plane flight, 14.0–14.2 m/s, 80 m | 0.863 (0.875 → 0.859 over the leg) |

**Before the tilt boost** (#662): the altitude loop's thrust is the setpoint times cos(view
roll) · cos(view pitch). The 1.1 m/s legs fly belly first at the 27° tilt cap (boost 1.12),
where the wing's face, pushed back at 4.4 m/s², lifts the vehicle by about 2 m/s². Runs 1, 2,
and 5, medians over each stretch:

| Hover | Speed, climb | View tilt | Setpoint | Loop thrust | Motors |
|---|---|---|---|---|---|
| Belly first, 80 m | 1.07 m/s, 0 | 27° | 0.881–0.882 | 0.785–0.787 | 0.70 |
| Descent 80 → 30 m | 0.07 m/s, −3.0 m/s | 5–6° | 0.897 | 0.892–0.893 | 0.72 |
| Along the span, 30 m | 3.0 m/s, 0 | 5–6° | 0.912–0.916 | 0.906–0.911 | 0.75 |
| Land descent, 28 → 3 m | 0.3 m/s, −0.7 m/s | 3–4° | 0.942–0.943 | 0.940–0.941 | 0.80 |

A level hover needs more the slower it moves through the air: the land descent, the nearest to
a still hover, needs 0.94.

Two runs on 2026-12-09 (same script, Eli Field, calm, #662) read the same loop thrusts (belly
0.785, descent 0.891, span leg 0.905–0.908, land 0.940), and what the altitude integral held:

| `hover_thrust` | Belly first, 80 m | Span leg, 30 m |
|---|---|---|
| 0.84 | −0.054 (−0.63 m/s²) | +0.068 (+0.79 m/s²) |
| 0.88 | −0.095 (−1.05 m/s²) | +0.024 (+0.27 m/s²) |

#123's joystick hops hovered at 0.88–0.89 too.

**Takeoff** at setpoint 1.0 (motors 0.9) climbs at 3.0 m/s² over its first 0.8 s, T/W 1.31,
which includes the motors' 0.1 s spin-up and the climb's inflow: the static curve is near
quadratic ([vtol-thrust-curves.md](vtol-thrust-curves.md)).

**Back ramps** (sink guard on, from 14 m/s at 80 m), height gained by the handover, its speed
and climb, the most elevon:

| `TRAN_VT_THR` | Gain | Handover | Climb | Elevons |
|---|---|---|---|---|
| 0.75 | +8.9 m | 2.5 m/s | +1.9 m/s | 0.23 |
| 0.70 | +7.4 m | 1.4 m/s | −0.4 m/s | 0.53 |
| 0.65 | stalled: nose stops at 59°, falls to 45° | | | 1.0 |
| 0.60 | stalled at 54° for 9.4 s | | | 1.0 |

The 0.75 ramp loses about 1 m of total energy (height plus speed) by the handover. Its pitch
and speed follow a prop that loses thrust with airspeed at the same rate at any throttle until
30° of pitch; past it, at part throttle and 5–10 m/s, the climb falls off sooner (peak
4.6 m/s against 5.3 m/s on that model). A fixed-pitch prop whose zero-thrust speed scales
with its rpm reproduces it.

**Centered rate sticks** at cruise thrust 0.85, stepped down from the line: 0.010 loses
0.30 m/s in 10 s, 0.018 loses 0.58 m/s, about 31 m/s per unit of setpoint.

**So:** the sim eXplora's hover and cruise are matched to these setpoints, and its prop's
zero-thrust speed falls with rpm (`ThrustFalloff::PitchSpeed`), in
`crates/lapwing-sim/src/airframes/explora.rs`; compare thrust in setpoints, not the
recorder's `thrust` column.
