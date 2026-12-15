# X-Plane's Alia 250 moves in pitch in calm air; level at 50 m/s, its pusher, pitch, and frame timing don't drive it

**Measured:** 2026-12-08, X-Plane 12, Alia 250, Oceano (L52), `quadplane-auto-xplane` on the
transition lap with a hold over home, flown twice: once in X-Plane's weather, which had no wind
(true airspeed matched ground speed), and once with wind, gusts, turbulence, and thermals set
to 0. Also four laps on `main`, two on #789's branch, a `capture-state-xplane` capture beside
a descent lap, and six laps on `main` at `ac800b01`: two at the defaults, one at
`PGUID_ASPD_RT_TC` 1, two at `PGUID_SPDWEIGHT` 0.8, and one with both. **Data:** #582.

Pitch peak to peak, 0.1 s smoothed:

| Leg | No wind | Weather at 0 |
|---|---|---|
| Copter, 10 m/s at 65 m | 1.24° | 1.26° |
| Hover over home, the steady 30 s hold | 1.09° | 1.11° |
| Plane, level at 50 m/s | 1.33° | 1.24° |
| Plane, 45 m/s | 1.32° | 1.46° |

With every weather source at 0 the motion stays, so X-Plane's air isn't its source. The still
hold moves nearly as much as the 10 m/s leg, so the source isn't a moment that grows with
forward speed.

**Level leg, 50 m/s.** X-Plane's speed along the flight path swings about ±0.1 m/s² at
periods of 0.6 s and about 1 s, in its own acceleration dataref and over simulator time. The
pitch setpoint follows it through total energy control's airspeed rate (in phase, at
0.56–0.66 s in every lap), and the attitude loops track that setpoint within 0.15–0.30° RMS.
At 0.6 s, none of these drives the acceleration:

- **Pusher:** it reacts to the acceleration, at −0.5 throttle per m/s² of the filtered
  airspeed rate. Driving ±0.1 m/s² at 0.6 s would take about 10 m/s² per unit of throttle; it
  has about 2. On a 100 s climbing turn with the pusher pinned at full, about ⅔ of the 0.6 s
  acceleration stays.
- **Pitch through gravity:** 12–25 times too small.
- **Frame timing:** averaged around X-Plane's long frames
  ([xplane-long-frames-step-ahead](xplane-long-frames-step-ahead.md)), the acceleration moves
  ±0.01 m/s² against a 0.12 m/s² spread, and the copter legs' pitch acceleration ±0.01 °/s²
  against 1.9.
- **Elevator:** with the airspeed rate filtered harder (`PGUID_ASPD_RT_TC` 1, alone and with
  the speed weight below), the setpoint's motion at 0.5–0.75 s fell about 40%, and the
  acceleration's there stayed within 17% of the mean of the two laps at the defaults, which
  differ from each other by 15%.

**Slow leg, 45 m/s.** The motion sits at 2–2.5 s instead, and the 0.6 s acceleration is under
0.01 m/s². At 2–2.5 s, airspeed moves in phase with pitch, and gravity through pitch carries
about 40% of the airspeed motion. The pusher would need about twice its authority to drive it.
Total energy control and the pitch loop amplify an excitation from X-Plane in a loop of their
own. Forced along its path, the sim's Alia peaks at 2 s at 45 m/s too, and less at 50 m/s.
With pitch weighting airspeed 0.8 instead of 1 (`PGUID_SPDWEIGHT`), two X-Plane laps moved
0.97–1.05° on this leg, just below the 1.06–1.31° of three laps on 1; the 0.01–0.09° gap is
smaller than those laps' own 0.25° spread, so it doesn't separate. Their pitch tracking error
RMS over the lap does: 0.46–0.49° against 0.55–0.56°.

**Frame timing in the loop.** The test flew `lapwing-sim`'s Alia with X-Plane's gains and
replayed the captured X-Plane frames as held samples. The plant stepped only at each recorded
frame, by that frame's simulator step, and took commands only on the first tick after a frame,
as `XPlaneVehicle` writes them. Pitch peak to peak stayed at 0.011° on the copter leg, 0.011°
level, and 0.10° at 45 m/s, against 0.012°, 0.012°, and 0.029° in lockstep.

**So:** in calm air, X-Plane's Alia moves in pitch from its own plant, which the sim's model
leaves out (`lapwing-sim` README, **Limits**). A setting judged on that motion needs an
X-Plane flight ([flight-check, Sim model gaps](../../.claude/skills/flight-check/SKILL.md#rules)).
