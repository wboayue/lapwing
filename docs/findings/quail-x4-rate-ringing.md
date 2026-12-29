# Quail X4's rate loop rings at 10 Hz in fast turns on much rate D or P; D 0.06 halves it, and less D wobbles at 2–7 Hz

**Measured:** 2026-12-25 and 2026-12-28 (the D runs, last section but one), RealFlight, Quail X4 (`exports/rfx/quail_x4.RFX` from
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

**Figure-eight by tune** (2026-12-28, the same script and build, gains set by `--param`; fast turns, roll/pitch, mean
of the runs). The autotune's gains are the median of four RealFlight autotunes (#959): P
0.773/0.786, I 0.155/0.157, D 0.034/0.035. Each other row changes what it names from them; the
hand tune is P 0.756, I 0.54, D 0.0981.

| Tune | Runs | Moments > 5 Hz | Rates 7–12 Hz (°/s) | Rates 2–7 Hz (°/s) | Tilt error rms | Least motor, by run |
|---|---|---|---|---|---|---|
| Hand | 3 | 0.26 / 0.27 | 2.2 / 2.3 | 4.0 / 4.3 | 2.1° / 2.1° | 0, 0.072, 0.013 |
| Autotune | 3 | 0.12 / 0.14 | 1.1 / 1.2 | 7.2 / 7.4 | 1.9° / 1.8° | 0.009, 0, 0 |
| D 0.06 | 3 | 0.13 / 0.14 | 1.3 / 1.3 | 5.1 / 5.5 | 2.0° / 1.9° | 0.052, 0.024, 0.047 |
| Angle P 7 | 1 | 0.12 / 0.14 | 1.1 / 1.3 | 6.4 / 6.8 | 1.9° / 2.0° | 0 |
| Angle P 5 | 1 | 0.11 / 0.13 | 1.0 / 1.1 | 5.4 / 6.2 | 2.1° / 2.4° | 0 |

- The rates' bands are over 2 s Hann windows averaging above 3 m/s. The hand tune's leave out its
  first run, which upset at liftoff (68°, #985), recovered, and averaged 246.1 Hz; the others
  averaged 248.2 Hz and up. That run's 0 on a motor is the upset, not a turn; the 0s on the
  autotune's gains and at angle P 7 and 5 are in turns.
- **The 10 Hz ringing falls with D and I:** the autotune's gains halve it at the same P. Between
  them and D 0.06 only D changes, and it rises again (moments at 7–12 Hz 0.06/0.07 to 0.09/0.10).
- **Less D wobbles slower.** At 2–7 Hz the autotune's rates move about 75% more than the hand
  tune's, on tilt setpoints no larger there. In the third of the windows with the quietest
  setpoints they still move more, so it isn't steering. D 0.06 brings it down to
  about 28%, or 20–24% against four hand runs, counting two clean ones from 2026-12-25.
- Hover shows none of it: moments above 5 Hz read at most 0.02 and the rates 0.02–0.04 rad/s rms on
  every tune.
- Angle P 5 calms the wobble as D 0.06 does, but tracks the tilt worst.

**Hover step tests, one run per tune** (`copter-autotune-realflight --airframe quail-x4 --stages
none --step-test`, 249.8–250 Hz, 6 steps a loop, roll/pitch means):

| Tune | Rate rise (ms) | Rate final | Rate overshoot | Rate steps not settled | Angle rise (ms) | Angle overshoot |
|---|---|---|---|---|---|---|
| Hand | never / 184 | 0.83 / 0.84 | 0 / 0 | 6 / 5 | 314 / 284 | 0.8% / 2.8% |
| Autotune | 87 / 83 | 0.97 / 0.98 | 0.2% / 3.7% | 0 / 0 | 393 / 390 | 0 / 0.5% |
| D 0.06 | 186 / 181 | 0.92 / 0.92 | 0 / 0 | 0 / 2 | 362 / 343 | 0 / 0.2% |

D 0.06 costs the rate steps half their speed; in the fast turns its tilt error is within 0.1° of the
autotune's.

**In the sim, delay is what makes this loop ring, and D is its damping.**
- The sweep flew the sim's own Quail X4 tune (rate P 2.553, D 0.1074), in hover under 0.05 rad/s of gyro noise.
- With no actuator delay the roll rate step overshoots 0% and the hover rate SD is 3°/s.
- With 10–15 ms of delay the hover rings at 8–10 Hz, 3.8–8.0°/s, like RealFlight's 9.2 Hz.
- At 15 ms delay, each knob against that 8.0°/s:
  - D ×0.5 gives 20.6°/s; D ×0.25 gives 31.1°/s.
  - P ×0.7 gives 4.3°/s.
  - A gyro low-pass at 20 Hz instead of 40 Hz, with P ×0.7, gives 10.4°/s.
- So on that tune neither less D nor more filtering is a cure: both take phase margin from a
  delayed loop. RealFlight's tune, at a third of that P, does ring less on less D (above): the
  sim's sweep doesn't carry over to it.

The sim has no prop thrust falloff with airspeed (`lapwing-sim` README **Limits**), so it can't show why maneuvering at speed rings harder than hovering.
