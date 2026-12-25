# The eXplora's hover moves along its belly with its pitch acceleration; its belly drag acts on the whole belly air, behind the center of mass

**Measured:** 2026-12-24, RealFlight, eXplora VTOL, Eli Field, wind off, on `3ad7c6bc`:
six `tailsitter-auto-realflight flights/explora_descent.csv --param GUID_DESC_MAX=<sink>
--record` runs (60 → 20 m over the start), on the autotuned hover and on the soft pitch tune
(`STAB_RATE_PIT_P=0.3`, `STAB_RATE_PIT_I=0.5`, `STAB_RATE_PIT_D=0`, `STAB_ATT_PIT_P=4`), at
249–250 Hz; with #949's calm hovers and legs. **Data:** #962. Then on `46b1cd67` (#966): six
diagonal descents (`flights/explora_descent_diagonal.csv` and `_back.csv`, 60 → 20 m while
flying 25 m belly first or back first at 3 m/s cruise) on the autotuned hover at
`GUID_DESC_MAX` 1.5, 2, and 2.5, and `flights/explora_descent.csv` on the soft tune at 2.25 m/s,
at 2 m/s again, and at 3 m/s with `STAB_RATE_PIT_P` 0.45 and 0.6, every run at 248–250 Hz.
**Data:** #966.

The belly force is `view_force_x_mps2` (specific force out the belly, hover view), fitted by
least squares over ticks under 6 ms, every signal low-passed at 8 Hz with zero phase, against
the pitch acceleration (`pitch_rate`'s derivative) and the belly's air speed (velocity less
wind along the view's `x`). The push is in m/s² per rad/s² of pitch acceleration, the drag in
1/s. The descents are read from 57.5 to 22.5 m.

| Run | Sink | View pitch sd | Push | Drag | Residual / force sd (m/s²) |
|---|---|---|---|---|---|
| autotuned | 1.5 m/s | 0.30° | (too still to fit) | | 0.087 / 0.095 |
| autotuned | 3 m/s | 0.04° | (too still to fit) | | 0.094 / 0.099 |
| soft pitch | 1.5 m/s | 0.40° | (too still to fit) | | 0.088 / 0.096 |
| soft pitch | 2 m/s | 3.09° | 0.42 | 6.70 | 0.114 / 0.312 |
| soft pitch | 2.5 m/s | 6.63° | 0.39 | 7.82 | 0.165 / 0.611 |
| soft pitch | 3 m/s | 9.05° | 0.41 | 9.46 | 0.184 / 0.816 |
| #949 hovers, cycling (calm) | 0 | | 0.41–0.42; 0.37–0.39 with a pitch-rate term | 7.0–7.4; 4.1–4.45 with a pitch-rate term | |
| #949 legs (calm, 3 m/s) | 0 | | 0.39–0.40 | 4.3–4.6 | |

- **The push follows the pitch acceleration, not the elevons alone:** fitted as above, 0.39–0.42
  in the calm hovers, legs, and swinging descents. Adding the pitch rate, the elevon command,
  or the pitch angle to the fit moves it to 0.37–0.47. On `main` (`4211787b`), a sim push on
  the elevators' moment alone (a 0.44 m arm, with 3.4/s of drag) follows their steady trim
  against the wash's pitch moment too, and leans the sim's descents 7.7° nose up at 1.5 m/s and
  15–16° at 2.5–3 m/s.
- **On the horizontal air alone the drag doubles in a sink:** with the pitch-rate term in the
  fit, 4.1–4.45/s in the cycling hovers against 6.7–10.1/s sinking 2–3 m/s; the legs, pitching
  little, fit 4.3–4.6/s. Splitting the belly's air into the horizontal part and the sink's
  projection onto the belly gives the projection −0.4 to +0.5/s against 7.4–8.9/s for the
  horizontal part. The diagonal descents below rule that reading out: on the whole belly air
  the drag falls slightly with the sink.
- **The soft tune swings from 2 m/s:** 0.40° at 1.5 m/s, 3.09° at 2 m/s. At 2.5 and 3 m/s it
  spreads 6.63° and 9.05°, against #647's 6.2° and 8.4° on its code
  ([descent swing](explora-descent-swing.md)).
- **Calm hovers leave a pitch-rate term:** about −1.3 m/s² per rad/s (−0.9 to −1.4). Drag on a
  point about 0.3 m behind the center of mass fits it, and so does a reported position about
  0.3 m ahead of it; these data don't separate the two. A term with the rate adds lead, a
  candidate for the 10° the push alone leaves unexplained over the 2.5 Hz cycle
  ([hover pitch cycle](explora-hover-pitch-cycle.md)).
- **Legs on the tilt cap drag 3.6–4.2/s, about 0.2 m behind the center of mass:** #949's two
  25 m legs at 3 m/s sit on the 27° tilt cap, belly first at 1.07 m/s (−4.45 m/s² out the
  belly, elevons 0.225) and back first at 1.25 m/s (+4.46 m/s², elevons −0.032), against the
  hover's elevons at 0.113: 4.45/1.07 and 4.46/1.25 are 4.2 and 3.6/s (3.7 and 3.9/s less
  the hover's −0.47 m/s² offset). The elevons' shift that flips with the direction, 0.128,
  trims the drag's moment if it acts about 0.2 m behind the center of mass: on the sim's hover
  elevon authority (17.7 rad/s² per unit of elevon, fitted to RealFlight's hover rate steps,
  #539) and 0.235 kg·m² of pitch inertia it is 0.54 N·m against 2.8 N of drag, 0.19 m (#966).
- **The elevons trim nose up harder the faster it sinks:** their mean through each descent,
  0.146 at 1.5 m/s (0.145 on the soft tune), 0.155 at 2, 0.169 at 2.5, and 0.198 at 3 (0.225
  on the soft tune), against 0.079 climbing to the top.

## Diagonal descents: the drag is on the whole belly air

On the diagonals every run rode the 27° tilt cap through its whole steady sink (read from 52
to 25 m while sinking), so the belly's specific force is fixed and its air reads the drag.
Belly air is the horizontal air along the belly axis (positive belly first); the whole belly
air adds the sink's projection onto it, sink × sin(view pitch).

| Run | Steady s | Belly air m/s | Whole belly air m/s | Belly force m/s² | Drag on the whole air /s | Elevons | Sink m/s | View pitch sd |
|---|---|---|---|---|---|---|---|---|
| belly first, 1.5 | 18 | +0.55 | 1.25 | −4.51 | 3.61 | 0.370 | 1.52 | 0.02° |
| back first, 1.5 | 18 | −0.61 | 1.30 | +4.46 | 3.42 | −0.119 | 1.52 | 0.09° |
| belly first, 2 | 13 | +0.46 | 1.41 | −4.58 | 3.25 | 0.477 | 2.03 | 0.02° |
| back first, 2 | 13 | −0.46 | 1.39 | +4.48 | 3.23 | −0.197 | 2.03 | 0.16° |
| belly first, 2.5 | 11 | +0.44 | 1.66 | −4.69 | 2.83 | 0.643 | 2.54 | 0.05° |
| back first, 2.5 | 11 | −0.34 | 1.51 | +4.50 | 2.98 | −0.306 | 2.54 | 0.26° |

- **The drag falls slightly with the sink:** 3.4–3.6/s at 1.5 m/s, 3.2/s at 2, 2.8–3.0/s at
  2.5, against about 4.3/s level (the legs above). Divided by the horizontal air alone, the
  same runs read 7.3–13.2/s.
- **Its moment grows faster:** the elevons' half that flips with the direction is 0.128
  level, 0.244 at 1.5 m/s, 0.337 at 2, and 0.475 at 2.5. At the sim's no-sink elevon
  authority that is a drag 0.19, 0.36, and 0.49 m behind the center of mass at 0–2 m/s; the
  elevons losing authority as the sink thins the wash would read the same, and these flights
  don't tell the two apart.
- **The half that doesn't flip** (0.126, 0.140, and 0.169 at 1.5, 2, and 2.5 m/s) sits up to
  0.02 under the straight descents' trims (0.146, 0.155, 0.169).
- **The swinging descents fit the whole air better too:** with the push fixed at 0.40, the
  belly force less the push against the whole belly air and the pitch rate fits 2.2–3.0/s with
  the drag 0.35–0.50 m behind the center of mass, on a smaller residual in every run than the
  horizontal air with the pitch rate (0.032–0.173 against 0.045–0.218 m/s²):

| Soft-tune descent | Drag on the whole air /s | Its arm m | Residual m/s² | Horizontal only: drag /s, residual m/s² |
|---|---|---|---|---|
| 2 m/s | 3.01 | 0.35 | 0.032 | 6.63, 0.045 |
| 2.25 m/s | 3.00 | 0.35 | 0.082 | 7.35, 0.107 |
| 2.5 m/s | 2.91 | 0.36 | 0.095 | 7.99, 0.135 |
| 3 m/s | 2.78 | 0.38 | 0.173 | 9.89, 0.192 |
| 3 m/s, `STAB_RATE_PIT_P` 0.45 | 2.49 | 0.42 | 0.124 | 7.94, 0.218 |
| 3 m/s, `STAB_RATE_PIT_P` 0.6 | 2.22 | 0.50 | 0.095 | 6.32, 0.149 |

## The soft tune's swing onset

`flights/explora_descent.csv`, view pitch sd over 57.5 → 22.5 m:

| Soft tune | RealFlight sd | Range | Mean elevon |
|---|---|---|---|
| 2 m/s (#962) | 3.09° | −8.9…+2.3° | 0.155 |
| 2 m/s, again | 3.10° | −8.9…+2.3° | 0.155 |
| 2.25 m/s | 5.22° | −13.0…+5.8° | 0.154 |
| 3 m/s (#962) | 9.05° | −20.5…+13.4° | 0.225 |
| 3 m/s, `STAB_RATE_PIT_P` 0.45 | 5.40° | −14.3…+7.1° | 0.190 |
| 3 m/s, `STAB_RATE_PIT_P` 0.6 | 3.12° | −8.9…+3.5° | 0.192 |

RealFlight flies the script deterministically: the 2 m/s swing repeats to 0.01°.

## The sim before the drag

On `lapwing-sim`, on `46d339ea` (`explora()`: a 0.32 m arm on the body's whole pitch
moment, both terms scaled by the wash's share of the surfaces' pressure, and the whole zero-α
pitch moment tail first), view pitch sd and the #661 back ramps (`tests/explora.rs`,
`tests/tailsitter_transition.rs`), against drag on the belly's horizontal air and
`PropWash::sink_loss`. RealFlight's 0.60 and 0.65 ramps stall at full elevon, its 0.70 and
0.75 fly clean; its 3 m/s belly-first hover leg overshoots 0.16 m and settles in 27.6 s
(`tests/hover_legs.rs` holds the sim under 0.5 m):

| Drag, sink loss | Soft 1.5 | Soft 2 | Soft 2.5 | Soft 3 | Autotuned 3 | 0.65 ramp's elevon | Belly-first leg |
|---|---|---|---|---|---|---|---|
| RealFlight | 0.40° | 3.09° | 6.63° | 9.05° | 0.04° | 1.00, stalls | 0.16 m |
| 0, 1.4 (`46d339ea`'s `explora()`) | 0.79° | 4.80° | 5.39° | 12.07° | 0.52° | 1.00, stalls | passes |
| 0, 1.8 | 6.19° | 8.41° | 4.03° | 12.93° | 12.90° | 1.00, stalls | passes |
| 0, 2.2 | 10.28° | 8.55° | 5.50° | 13.14° | 13.64° | 1.00, stalls | passes |
| 1.5, 1.4 | 0.13° | 1.19° | 3.38° | 11.80° | 0.50° | 0.57 | 0.56 m |
| 1.5, 2.2 | 6.31° | 6.14° | 5.95° | 13.56° | 14.23° | 0.59 | 0.56 m |
| 3.4, 1.4 | 0.06° | 0.38° | 2.05° | 10.65° | 0.52° | 0.34 | 0.87 m |
| 3.4, 2.2 | 0.93° | 3.16° | 6.53° | 13.89° | 14.92° | 0.34 | 0.87 m |
| 6, 1.4 | 0.05° | 0.32° | 1.17° | 9.96° | 0.56° | 0.28 | 1.13 m |

#962 holds the whole grid (drag 1.5–6 at 1.8 too). The sim's drag damps the swing that
RealFlight's soft tune keeps at twice the drag, so no pair fits: drag from 1.5/s keeps the
0.65 back ramp from stalling and overshoots the belly-first leg, and a sink loss past 1.4
swings the autotuned hover at 3 m/s.

**The sim's push is its arm's:** fitted as RealFlight's was, through a 5° kick on the autotuned
hover, with the belly axis and the translation axes in one frame (body `z` out the belly), the
sim's push is 0.000 m/s² per rad/s² with no arm, 0.318 at 0.32, 0.397 at 0.40, and 0.417 at
0.42 (#966). The wing's surface forces add nothing: #962's 0.10 with no arm was a fit dotting
the belly axis in NED (`z` down) with the velocity and force on north-east-up axes.

**Tail first, the zero-α pitch moment sets the descent's trim:** sinking, the free stream comes
up from the tail, and the sim's `c_pitch_0` (with the trim knee's low-speed boost) pitches the
wing at full size, −0.112·V² rad/s² (−1.01 at 3 m/s; 0.25 of it at the shipped share), so its trim grows with the sink far faster than
RealFlight's. Mean elevon through the descents (#966's sweep; autotuned at 1.5 and 3 m/s, soft
at 2 and 2.5), with view pitch sd and the back ramps:

| Arm, tail-first share | Trim 1.5 / 2 / 2.5 / 3 | Tuned 1.5 | Tuned 3 | Soft 1.5 | Soft 2 | Soft 2.5 | Soft 3 | 0.65 ramp |
|---|---|---|---|---|---|---|---|---|
| RealFlight | 0.146 / 0.155 / 0.169 / 0.198 | 0.30° | 0.04° | 0.40° | 3.09° | 6.63° | 9.05° | stalls |
| 0.32, 1 (`46d339ea`) | 0.125 / 0.165 / 0.249 / — | 0.02° | 0.52° | 0.79° | 4.80° | 5.39° | 12.07° | stalls |
| 0.41, 1 | 0.125 / 0.165 / 0.250 / — | 0.02° | 0.53° | 2.07° | 5.82° | — | — | stalls |
| 0.41, 0.2 | 0.105 / 0.118 / 0.143 / 0.178 | 0.02° | 0.12° | 0.94° | 3.55° | 6.82° | 7.84° | no stall |
| 0.41, 0.25 | 0.107 / 0.121 / 0.150 / 0.198 | 0.02° | 0.14° | 0.94° | 3.77° | 6.97° | 7.52° | stalls |
| 0.41, 0.353 | 0.109 / 0.127 / 0.164 / 0.238 | 0.02° | 0.20° | 1.04° | 4.26° | — | — | stalls |
| 0.42, 0.25 | 0.107 / 0.121 / 0.150 / 0.198 | 0.02° | 0.14° | 1.07° | 3.92° | — | — | stalls |
| 0.40, 1 | 0.125 / 0.165 / 0.250 / — | 0.02° | 0.53° | 1.89° | 5.72° | — | — | stalls |
| 0.40, 0.2 | 0.105 / 0.117 / 0.143 / 0.178 | 0.02° | 0.12° | 0.82° | 3.39° | 6.77° | 7.83° | elevon 0.96, sinks 3.05 m/s |
| 0.40, 0.21 | 0.106 / 0.118 / 0.144 / 0.182 | 0.02° | 0.12° | 0.82° | 3.43° | 6.80° | 7.77° | stalls |
| 0.40, 0.22 | 0.106 / 0.119 / 0.145 / 0.186 | 0.02° | 0.13° | 0.82° | 3.47° | 6.84° | 7.71° | stalls |
| 0.40, 0.24 | 0.106 / 0.120 / 0.148 / 0.194 | 0.02° | 0.14° | 0.82° | 3.57° | 6.89° | 7.58° | stalls |
| **0.40, 0.25 (`explora()`)** | 0.107 / 0.121 / 0.150 / 0.198 | 0.02° | 0.14° | 0.83° | 3.62° | 6.92° | 7.51° | stalls |
| 0.40, 0.26 | 0.107 / 0.121 / 0.151 / 0.202 | 0.02° | 0.15° | 0.83° | 3.67° | 6.95° | 7.45° | stalls |
| 0.40, 0.3 | 0.108 / 0.124 / 0.157 / 0.218 | 0.02° | 0.17° | 0.86° | 3.87° | 7.03° | 7.18° | stalls |
| 0.40, 0.35 | 0.109 / 0.127 / 0.163 / 0.237 | 0.02° | 0.20° | 0.92° | 4.11° | 7.05° | 6.84° | stalls |
| 0.40, 0.4 | 0.110 / 0.130 / 0.170 / 0.257 | 0.02° | 0.23° | 0.99° | 4.33° | 7.05° | 6.56° | stalls |
| 0.40, 0.5 | 0.113 / 0.135 / 0.184 / 0.296 | 0.02° | 0.28° | 1.16° | 4.70° | — | — | stalls |

A dash is a row the descent test stopped before. Every row's 0.60 ramp stalls and its 0.70
and 0.75 ramps fly clean; the hover legs pass on all. A share of 0.353 is the knee's boost
left out tail first (`(14/7)^1.5` is 2.83). Climbing to the top the sim's elevons hold 0.128,
RealFlight's 0.079, so the sim trims a slow sink less nose up than its climb, where
RealFlight's trims it more: the residual, 0.039 at 1.5 m/s.

Those runs fitted the sim with no belly drag: a 0.40 m arm, a quarter of the zero-α pitch
moment tail first, and `PropWash::sink_loss` 1.4 on momentum theory's linear loss.

## The sim's belly drag

`explora()`'s `BellyForces` drag acts on the whole belly air (body `z`) at a point
`drag_arm_m` behind the center of mass, so it reads the pitch rate's air there too, and its
moment joins the pitch moment the push follows. Force and moment fade as the wash's share of
the surfaces' pressure times the square root of the wash pressure a sink leaves (the wash's
speed), so the drag falls with the sink as RealFlight's does. The sink takes the wash on an
exponential curve (`SinkLossCurve::Exponential`): momentum theory's linear loss at 1.4 thins
the wash too little to swing the soft tune once the drag damps it, and past about 1.6 its
loss reaches the autotuned hover at 3 m/s. The hover's drag feedforward flies the wind model
`explora_vtol()` flies (#473), as the RealFlight eXplora's does.

Every candidate on `lapwing-sim` (#966's sweep, on this model's code; the soft tune's view
pitch sd, its swing at 3 m/s on pitch rate P 0.45 and 0.6, the diagonals' belly air as the
pair's mean size with the elevons split into the half that flips with direction and the half
that doesn't, the 0.65 back ramp, the worst hover leg, and the descent, diagonal, and back-ramp
tests failing; `*`: the nose swings past 2° sd):

- **A:** `main`, no drag.
- **B:** 3.4/s at 0.18 m, fading with the sink as `explora()`'s does, on the linear loss at 1.4.
- **B2:** B at 0.17 m with the moment not fading in a sink.
- **C:** 3.4/s at 0.18 m on the exponential loss at 3.2, three tenths of the zero-α moment tail
  first.
- **D:** the drag on the horizontal air alone, growing 2.6/s per m/s of sink, at 0.19 m growing
  0.15 m per m/s, not fading, on the linear loss at 1.4.
- **E:** 4.3/s through the center of mass, not fading, on the linear loss at 1.4.
- **C2:** `explora()`: 3.8/s at 0.17 m on the exponential loss at 3.2, three tenths tail first.

| Option | Soft sd° 2 / 2.25 / 2.5 / 3 | Onset sd° P 0.45 / 0.6 | Soft 1.5 sd° | Diagonal belly air 1.5 / 2 / 2.5 | Odd half 1.5 / 2 / 2.5 | Even half 2.5 | 0.65 ramp | Legs: overshoot, settle | Rows failing |
|---|---|---|---|---|---|---|---|---|---|
| RealFlight | 3.09 / 5.22 / 6.63 / 9.05 | 5.40 / 3.12 | 0.40 | 0.58 / 0.46 / 0.39 | 0.244 / 0.337 / 0.475 | 0.169 | stalls | 0.16 m, 27.6 s | |
| A (main: no drag) | 3.62 / 5.84 / 6.92 / 7.51 | 5.15 / 3.28 | 0.83 | 0.84* / 1.18* / 0.95 | 0.047 / 0.126 / 0.215 | 0.167 | stalls | 0.34 m, 25.8 s | diagonal_descents_drag_and_trim_as_realflights |
| B | 0.15 / 0.44 / 2.42 / 7.83 | 4.06 / 2.07 | 0.04 | 0.51 / 0.41 / 0.36 | 0.186 / 0.247 / 0.357 | 0.161 | neither (0.94) | 0.19 m, 38.1 s | diagonal_descents_drag_and_trim_as_realflights, explora_back_ramp_stalls_at_realflights_run_3_thrust, hover_descents_swing_as_in_realflight, soft_pitch_descent_swings_as_realflights_at_2_mps |
| B2 | 0.22 / 1.22 / 5.35 / 11.09 | 6.34 / 3.40 | 0.04 | 0.51 / 0.41 / 0.36 | 0.208 / 0.301 / 0.468 | 0.164 | stalls | 0.19 m, 38.1 s | belly_drag_pitches_from_behind_the_center_of_mass_and_thins_in_a_sink, hover_descents_swing_as_in_realflight, soft_pitch_descent_swings_as_realflights_at_2_mps |
| C | 4.32 / 5.92 / 6.74 / 10.19 | 3.70 / 1.84 | 0.25 | 0.64 / 0.57 / 0.52 | 0.245 / 0.350 / 0.505 | 0.210 | stalls | 0.19 m, 38.1 s | diagonal_descents_drag_and_trim_as_realflights |
| D | 4.41 / 6.86 / 12.16 / 19.83 | 17.68 / 17.61 | 0.10 | 0.51 / 0.41 / 0.35 | 0.324 / 0.476 / 0.704 | 0.158 | stalls | 0.22 m, 40.1 s | belly_drag_pitches_from_behind_the_center_of_mass_and_thins_in_a_sink, belly_forces_push_with_the_pitch_and_drag_along_the_belly, diagonal_descents_drag_and_trim_as_realflights, hover_descents_swing_as_in_realflight, soft_pitch_swing_shrinks_with_rate_p_as_realflights, transitions_back_into_a_hover |
| E | 0.11 / 0.17 / 0.32 / 2.83 | 1.20 / 0.78 | 0.08 | 0.23 / 0.07 / 0.00 | 0.032 / 0.055 / 0.119 | 0.155 | clean | 0.24 m, 43.4 s | belly_drag_pitches_from_behind_the_center_of_mass_and_thins_in_a_sink, diagonal_descents_drag_and_trim_as_realflights, explora_back_ramp_stalls_at_realflights_run_3_thrust, explora_back_ramp_stalls_where_realflights_does, hover_descents_swing_as_in_realflight, soft_pitch_descent_swings_as_realflights_at_2_mps, soft_pitch_swing_shrinks_with_rate_p_as_realflights |
| **C2 (`explora()`)** | 3.75 / 5.64 / 6.50 / 9.80 | 3.55 / 1.71 | 0.20 | 0.57 / 0.52 / 0.47 | 0.245 / 0.351 / 0.507 | 0.210 | stalls | 0.22 m, 40.0 s | none |

B and E damp the soft tune's swing out at 2 m/s; B2 swings it 0.3 m/s of sink later than
RealFlight's (1.22° at 2.25 m/s against 5.22°); D's growing arm swings the onset map at 17°;
C runs the diagonals' belly air 33% fast at 2.5 m/s. Around C2, one knob at a time:

| Option | Soft sd° 2 / 2.25 / 2.5 / 3 | Onset sd° P 0.45 / 0.6 | Soft 1.5 sd° | Diagonal belly air 1.5 / 2 / 2.5 | Odd half 1.5 / 2 / 2.5 | Even half 2.5 | 0.65 ramp | Legs: overshoot, settle | Rows failing |
|---|---|---|---|---|---|---|---|---|---|
| RealFlight | 3.09 / 5.22 / 6.63 / 9.05 | 5.40 / 3.12 | 0.40 | 0.58 / 0.46 / 0.39 | 0.244 / 0.337 / 0.475 | 0.169 | stalls | 0.16 m, 27.6 s | |
| drag 3.4 | 4.10 / 5.90 / 6.64 / 9.83 | 3.66 / 1.80 | 0.23 | 0.64 / 0.57 / 0.52 | 0.235 / 0.338 / 0.493 | 0.210 | stalls | 0.19 m, 38.1 s | diagonal_descents_drag_and_trim_as_realflights |
| **3.8** | 3.75 / 5.64 / 6.50 / 9.80 | 3.55 / 1.71 | 0.20 | 0.57 / 0.52 / 0.47 | 0.245 / 0.351 / 0.507 | 0.210 | stalls | 0.22 m, 40.0 s | none |
| drag 4.2 | 3.40 / 5.44 / 6.40 / 9.73 | 3.43 / 1.64 | 0.18 | 0.51 / 0.47 / 0.43 | 0.254 / 0.362 / 0.521 | 0.211 | stalls | 0.24 m, 43.1 s | none |
| drag 0 | 8.66 / 8.69 / 8.96 / 9.91 | 4.91 / 2.92 | 9.29 | 0.76* / 1.17* / 0.95 | 0.053 / 0.176 / 0.341 | 0.213 | stalls | 0.05 m, 32.8 s | diagonal_descents_drag_and_trim_as_realflights, hover_descents_swing_as_in_realflight, soft_pitch_descent_swings_as_realflights_at_2_mps |
| arm 0.15 | 3.18 / 5.47 / 6.34 / 8.11 | 3.47 / 1.64 | 0.17 | 0.57 / 0.52 / 0.47 | 0.224 / 0.326 / 0.480 | 0.209 | neither (0.86) | 0.21 m, 39.9 s | explora_back_ramp_stalls_at_realflights_run_3_thrust |
| arm 0.19 | 4.35 / 5.84 / 6.89 / 10.44 | 3.61 / 1.79 | 0.24 | 0.57 / 0.52 / 0.47 | 0.266 / 0.376 / 0.534 | 0.211 | stalls | 0.22 m, 40.1 s | diagonal_descents_drag_and_trim_as_realflights |
| sink loss 3.0 | 1.88 / 4.64 / 5.82 / 6.74 | 3.10 / 1.06 | 0.12 | 0.55 / 0.49 / 0.45 | 0.236 / 0.333 / 0.473 | 0.200 | stalls | 0.22 m, 40.0 s | soft_pitch_swing_shrinks_with_rate_p_as_realflights |
| sink loss 3.1 | 2.69 / 5.22 / 6.27 / 7.40 | 3.40 / 1.34 | 0.15 | 0.56 / 0.50 / 0.46 | 0.241 / 0.342 / 0.490 | 0.205 | stalls | 0.22 m, 40.0 s | soft_pitch_swing_shrinks_with_rate_p_as_realflights |
| sink loss 3.3 | 4.67 / 6.02 / 7.07 / 10.39 | 3.61 / 2.10 | 0.27 | 0.58 / 0.53 / 0.48 | 0.249 / 0.359 / 0.526 | 0.216 | stalls | 0.22 m, 40.0 s | diagonal_descents_drag_and_trim_as_realflights, soft_pitch_descent_swings_as_realflights_at_2_mps |
| sink loss 3.4 | 5.24 / 6.63 / 7.57 / 11.42 | 3.77 / 2.26 | 0.38 | 0.59 / 0.54 / 0.51 | 0.254 / 0.369 / 0.544 | 0.222 | stalls | 0.22 m, 40.0 s | diagonal_descents_drag_and_trim_as_realflights, soft_pitch_descent_swings_as_realflights_at_2_mps |
| linear, 1.4 | 0.17 / 0.45 / 2.32 / 7.32 | 3.62 / 2.11 | 0.05 | 0.44 / 0.35 / 0.33 | 0.184 / 0.246 / 0.358 | 0.167 | neither (0.84) | 0.22 m, 40.0 s | diagonal_descents_drag_and_trim_as_realflights, explora_back_ramp_stalls_at_realflights_run_3_thrust, hover_descents_swing_as_in_realflight, soft_pitch_descent_swings_as_realflights_at_2_mps |
| tail-first share 0.25 | 3.26 / 5.46 / 6.60 / 10.15 | 3.79 / 1.48 | 0.17 | 0.57 / 0.52 / 0.47 | 0.245 / 0.351 / 0.507 | 0.201 | stalls | 0.22 m, 40.0 s | soft_pitch_swing_shrinks_with_rate_p_as_realflights |
| share 0.35 | 4.04 / 5.64 / 6.37 / 8.83 | 3.09 / 1.82 | 0.22 | 0.57 / 0.52 / 0.47 | 0.245 / 0.351 / 0.508 | 0.219 | stalls | 0.22 m, 40.0 s | diagonal_descents_drag_and_trim_as_realflights |
| no wind model | 3.75 / 5.64 / 6.50 / 7.86 | 3.55 / 1.71 | 0.20 | 0.57 / 0.52 / 0.47 | 0.245 / 0.351 / 0.507 | 0.210 | stalls | 0.93 m, 43.9 s (first eXplora leg only) | hover_legs_stop_on_the_waypoint |

So `explora()` flies C2: drag 3.8/s at 0.17 m on the exponential loss at 3.2, and three tenths
of the zero-α moment tail first. Its residuals: the onset map at 3 m/s runs 34% and 45% under
RealFlight's (3.55° and 1.71° against 5.40° and 3.12°: the sim's swing damps faster with the
pitch rate P); the sink loss holds the onset on a narrow window, 3.2, where 3.0–3.1 fail the
onset map and 3.3 the 2 m/s swing; the diagonals' belly air at 2.5 m/s runs 22% over
RealFlight's pair (whose own two directions split 0.44 and 0.34), and their half that doesn't
flip with direction 0.041 over; the slow descents trim 0.034 under RealFlight's (0.112 against
0.146 at 1.5 m/s) and the trim grows 0.108 from 1.5 to 3 m/s against 0.052; the 3 m/s
diagonal, unflown, departs belly first; and the hover legs settle in 40.0 s against
RealFlight's 27.6 s. Drag 4.2 passes every row too (its legs settle in 43.1 s).

With the drag's moment in the pitch moment the push follows, the kick fits the push at 0.413
on the 0.40 m arm (0.362 at 0.35, 0.393 at 0.38, 0.434 at 0.42, 0.516 at 0.50, against
RealFlight's 0.39–0.42); a longer arm swings the soft tune harder at 2 m/s (3.42° at 0.35,
4.25° at 0.50) and leaves the onset map and the diagonals within 0.08° and 0.01 m/s. With
the pitch rate added to the kick's fit, as #962 fitted the calm hovers, the sim's rate term is
−0.70 m/s² per rad/s (push 0.404, drag 3.99/s), against RealFlight's −0.9 to −1.4 (push
0.37–0.39, drag 4.1–4.45/s); with the drag through the center of mass it is −0.05.
