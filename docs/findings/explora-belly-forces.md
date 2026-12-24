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

On `lapwing-sim` (`explora()`: a 0.32 m arm on the body's whole pitch moment, both terms
scaled by the wash's share of the surfaces' pressure), view pitch sd and the #661 back ramps
(`tests/explora.rs`, `tests/tailsitter_transition.rs`), against drag on the belly's horizontal
air and `PropWash::sink_loss`. RealFlight's 0.60 and 0.65 ramps stall at full elevon, its 0.70
and 0.75 fly clean; its 3 m/s belly-first hover leg overshoots 0.16 m and settles in 27.6 s
(`tests/hover_legs.rs` holds the sim under 0.5 m):

| Drag, sink loss | Soft 1.5 | Soft 2 | Soft 2.5 | Soft 3 | Autotuned 3 | 0.65 ramp's elevon | Belly-first leg |
|---|---|---|---|---|---|---|---|
| RealFlight | 0.40° | 3.09° | 6.63° | 9.05° | 0.04° | 1.00, stalls | 0.16 m |
| 0, 1.4 (`explora()`) | 0.79° | 4.80° | 5.39° | 12.07° | 0.52° | 1.00, stalls | passes |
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

Fitted as RealFlight's was, through a 5° kick on the autotuned hover, the sim's push is
0.10 m/s² per rad/s² with no arm (the wing's own surface forces), 0.395 at a 0.30 m arm,
0.415 at 0.32, 0.425 at 0.33, and 0.494 at 0.40. The soft tune's 2 m/s descent moves with the
arm as much as with the drag: 1.36° with no arm, 4.54° at 0.30, 4.80° at 0.32, 5.72° at
0.40.

**So:** `explora()` flies the push, a 0.32 m arm on its whole pitch moment, and no belly drag.
Its soft tune swings harder than RealFlight's at 2 m/s (4.80° against 3.09°); the drag and the
swing's onset wait on #966.
