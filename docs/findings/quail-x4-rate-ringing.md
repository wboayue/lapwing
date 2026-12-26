# Quail X4's rate loop rings at 9 Hz in fast turns on rate P 1.08; P 0.756 calms it, less D makes it worse

**Measured:** 2026-12-25, RealFlight, Quail X4 (`exports/rfx/quail_x4.RFX` from
[quail-x4-model](https://github.com/wboayue/quail-x4-model)), Eli Field.
- Figure-eights: `copter-auto-realflight --airframe quail-x4 flights/figure_eight.csv --end land`, roll and pitch rate P set by `--param`.
- Straight legs: `flights/copter_legs.csv` at P 1.08.
- Every run kept time: 248.9–250 Hz, at most 132 ticks skipped.
- Sim sweeps on `lapwing-sim`'s `airframes::quail_x4`.

**Data:** #979.

**On rate P 1.08 the roll and pitch rates oscillate at 9.2 Hz.**
- In hover the oscillation is small. In the figure-eight's turns at 3–7 m/s it is large: the moments above 5 Hz have an SD of 0.37–0.38, against 0.07–0.16 in hover.
- The rate itself moves too, so this is the loop ringing, not noise in the command. The moments' D share (D 0.0981 × the measured angular acceleration) carries almost all of it.
- With a turn's yaw moment of 0.7–0.8 on top, the lowest motor reaches 0. The mixer clips nothing there, and its outputs fit [0, 1].
- On the same script the QuadCopterX (D 0.004) shows 0.01 above 5 Hz.

**Straight flight at speed doesn't ring.** On `copter_legs.csv`'s steady 7 m/s leg, the roll and pitch rate SD is 1.7/4.8°/s, about the hover's 1.1/4.5°/s. The ringing comes with maneuvering at speed: accelerating, braking, and turns.

**Figure-eight by rate P** (D 0.0981 and I 0.54 kept):

| Rate P | Moments > 5 Hz, roll/pitch, fast | same, hover | Hover rate rms roll/pitch (rad/s) | Ticks with a motor at 0 |
|---|---|---|---|---|
| 1.08 | 0.37 / 0.38 | 0.07 / 0.16 | 0.073 / 0.061 | 26, in 3 groups |
| 0.756 | 0.26 / 0.28 | 0.03 / 0.03 | 0.064 / 0.048 | 19, in 1 group |
| 0.648 | 0.25 / 0.26 | 0.03 / 0.03 | 0.064 / 0.048 | 34, in 1 group |

- "Fast" means above 3 m/s; "hover" means under 0.3 m/s and more than 2 m up.
- At P 0.756 the two groups the ringing drove (31.3 s and 32.5 s) are gone.
- The group left, at 21.9 s, is a guidance event:
  - The roll setpoint ramps from −11° to −26° in 0.15 s.
  - Roll, then pitch, pin at ±1 for about 0.2 s, while yaw rises to +0.8 and thrust drops from 0.50 to 0.36.
  - At P 1.08 it left one tick at 0. A softer rate loop holds the pin longer, so the count grows as P falls (#973).
- P 0.648 cuts no more ringing than 0.756.

**In the sim, delay is what makes this loop ring, and D is its damping.**
- The sweep flew the sim's own Quail X4 tune (rate P 2.553, D 0.1074), in hover under 0.05 rad/s of gyro noise.
- With no actuator delay the roll rate step overshoots 0% and the hover rate SD is 3°/s.
- With 10–15 ms of delay the hover rings at 8–10 Hz, 3.8–8.0°/s, like RealFlight's 9.2 Hz.
- At 15 ms delay, each knob against that 8.0°/s:
  - D ×0.5 gives 20.6°/s; D ×0.25 gives 31.1°/s.
  - P ×0.7 gives 4.3°/s.
  - A gyro low-pass at 20 Hz instead of 40 Hz, with P ×0.7, gives 10.4°/s.
- So neither less D nor more filtering is a cure: both take phase margin from a delayed loop.

The sim has no prop thrust falloff with airspeed (`lapwing-sim` README **Limits**), so it can't show why maneuvering at speed rings harder than hovering.
