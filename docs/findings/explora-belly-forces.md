# The eXplora's hover moves along its belly with its pitch acceleration; its belly drag doubles in a sink

**Measured:** 2026-12-24, RealFlight, eXplora VTOL, Eli Field, wind off, on `3ad7c6bc`:
six `tailsitter-auto-realflight flights/explora_descent.csv --param GUID_DESC_MAX=<sink>
--record` runs (60 → 20 m over the start), on the autotuned hover and on the soft pitch tune
(`STAB_RATE_PIT_P=0.3`, `STAB_RATE_PIT_I=0.5`, `STAB_RATE_PIT_D=0`, `STAB_ATT_PIT_P=4`), at
249–250 Hz; with #949's calm hovers and legs. **Data:** #962.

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
- **The drag doubles in a sink, on the horizontal air only:** with the pitch-rate term in the
  fit, 4.1–4.45/s in the cycling hovers against 6.7–10.1/s sinking 2–3 m/s; the legs, pitching
  little, fit 4.3–4.6/s. Splitting the belly's air into the horizontal part and the sink's
  projection onto the belly gives the projection −0.4 to +0.5/s against 7.4–8.9/s for the
  horizontal part.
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

**So:** `explora()` flies a 0.40 m arm, its push 0.397 against RealFlight's 0.39–0.42, and
keeps a quarter of its zero-α pitch moment tail first, so its descent trim sits within 0.039
of RealFlight's at each sink and lands on its 0.198 at 3 m/s, though it grows faster with the
sink (0.091 from 1.5 to 3 m/s against 0.052), and the soft tune swings 3.62° at 2 m/s against
3.09°. The belly
drag stays out (#966).
