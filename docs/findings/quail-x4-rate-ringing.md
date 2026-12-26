# Quail X4's rate loop rings at 9 Hz in fast turns on rate P 1.08; P 0.756 calms it, less D makes it worse

**Measured:** 2026-12-25, RealFlight, Quail X4 (`exports/rfx/quail_x4.RFX` from
[quail-x4-model](https://github.com/wboayue/quail-x4-model)), Eli Field.
- Figure-eights: `copter-auto-realflight --airframe quail-x4 flights/figure_eight.csv --end land`, roll and pitch rate P set by `--param`, and twice more at P 0.756 built in.
- Straight legs: `flights/copter_legs.csv` at P 1.08.
- Tick rate: 248.9–250 Hz on average, at most 132 ticks skipped. The figure-eights had 5–9 slow stretches (1.5–3.6 s); at P 0.756 and 0.648, 1–3 of the 38 fast seconds (wall-clock seconds averaging above 3 m/s) fell under 245 Hz. Leaving those seconds out moves the fast-band figures by under 0.01.
- Three runs at P 0.756, one at each other gain. A fourth P 0.756 attempt upset at liftoff (71° tilt, inverted) and flew no figure-eight, so it isn't in the figures; the liftoff upset is #985.
- Sim sweeps on `lapwing-sim`'s `airframes::quail_x4`.

**Data:** #979.

**On rate P 1.08 the roll and pitch rates oscillate at 9.2 Hz.**
- In hover the oscillation is small. In the figure-eight's turns at 3–7 m/s it is large: the moments above 5 Hz have an SD of 0.37–0.38, against 0.07–0.16 in hover.
- The rate itself moves too, so this is the loop ringing, not noise in the command. The moments' D share (D 0.0981 × the measured angular acceleration) carries almost all of it.
- With a turn's yaw moment of 0.7–0.8 on top, the lowest motor reaches 0. The mixer clips nothing there, and its outputs fit [0, 1].
- On the same script the QuadCopterX (D 0.004) shows 0.01 above 5 Hz.

**The ringing is strongest in fast turns, but comes and goes in pitch elsewhere.** On `copter_legs.csv` at P 1.08 (250 Hz, no slow seconds in the leg):
- On the steady 7 m/s leg (28–36 s) the pitch moments above 5 Hz have an SD of 0.29, peaking at 9.0 Hz. Roll stays quiet at 0.05. The figure-eight's fast band reads 0.38.
- In hover and climbs, pitch rings too: 4 s windows reach 0.41, and 21% of them exceed 0.2.
- The steady leg's rate SD is 0.4/2.7°/s roll/pitch.

**Figure-eight by rate P** (D 0.0981 and I 0.54 kept):

| Rate P | Moments > 5 Hz, roll/pitch, fast | same, hover | Hover rate rms roll/pitch (rad/s) | Ticks with a motor ≤ 0.005 (exactly 0) |
|---|---|---|---|---|
| 1.08 | 0.37 / 0.38 | 0.07 / 0.16 | 0.073 / 0.061 | 26 (19), in 3 groups |
| 0.756 | 0.26 / 0.28 | 0.03 / 0.03 | 0.064 / 0.048 | 19 (13), in 1 group |
| 0.756, repeat | 0.29 / 0.30 | 0.03 / 0.03 | 0.064 / 0.047 | 4 (2), in 1 group |
| 0.756, repeat | 0.28 / 0.30 | 0.03 / 0.03 | 0.066 / 0.049 | 0 (least motor 0.028) |
| 0.648 | 0.25 / 0.26 | 0.03 / 0.03 | 0.064 / 0.048 | 34 (28), in 1 group |

- "Fast" means above 3 m/s; "hover" means under 0.3 m/s and more than 2 m up.
- From P 1.08, P 0.756 cuts the fast-band moments 21–29% and the hover band 62–83%. The three P 0.756 runs span 0.02 in the fast band, as much as P 0.756 and 0.648 differ.
- On all three P 0.756 runs the two groups the ringing drove (31.3 s and 32.5 s) are gone.
- The group left, starting 21.9–22.2 s after arming (none on the third P 0.756 run), is a guidance event:
  - The roll setpoint ramps from −11° to −26° in 0.15 s.
  - Roll, then pitch, pin at ±1 for about 0.2 s, while yaw rises to +0.8 and thrust drops from 0.50 to 0.36.
  - At P 1.08 it left one tick at or under 0.005 (least motor 0.0004); at P 0.756, 19, 4 and 0 on the three runs; at P 0.648, 34. With 0–19 at one gain, a single run at each other gain can't show a trend with P. The ticks with roll or pitch moment pinned at ±1 in 21.6–22.6 s (59 at P 1.08; 54, 42 and 34 at P 0.756; 54 at P 0.648) don't follow P either: the P 0.756 runs differ more than the gains do (#973).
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
