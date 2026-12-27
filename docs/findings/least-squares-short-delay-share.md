# The least squares reads a 3-tick delay as 1 from 0.60 of the rate's change unexplained on a 3 s window, from 0.71 on an 8 s one

**Measured:** 2026-12-27, `lapwing-sim` with a board's wiring: core's default configs on the
`FusionNav` estimate over synthesized sensors, the fit spread at 1,400 rows a tick, the sim
QuadCopterX shaped as RealFlight's fits (8 ms actuator delay, 3 ms motor lag: 3 ticks with the
hold). Each roll and pitch rate identify (`COPTER_IDENTIFY`) flown after a 20 s hover, at angle D
0.1, 1.0, and 0, gyro noise 0–0.03 rad/s in 15 levels, seeds 0–39 (3,600 fits). **Data:** #1038;
the sweep is the throwaway `probe_board_fit_delays` in #1038's sweep patch (linked from its PR).

"Unexplained" is the least squares' residual RMS over the RMS of the rate's change per tick
about its mean (`IdentifyProbe`). Every window the least squares classified, on `main` (the
noise gate at 0.75, no extension gate), by its share; a 3 s window is the first, an 8 s one a
window extended because it read noisy at 3 s. A read of 2 is the same model as 3 on this plant:
the 3 ms lag puts only a small tail on the fourth tick, which both 2 and 3 cover.

| unexplained | 3 s windows: n | reads of 1 | 8 s windows: n | reads of 1 |
|---|---|---|---|---|
| under 0.55 | 155 | 0 | 143 | 0 |
| 0.55–0.60 | 34 | 0 | 225 | 0 |
| 0.60–0.65 | 210 | 1.0% | 157 | 0 |
| 0.65–0.70 | 253 | 6.7% | 407 | 0 |
| 0.70–0.72 | 167 | 20% | 193 | 0.5% |
| 0.72–0.75 | 309 | 31% | 240 | 2.9% |
| 0.75–0.80 | 626 | 55% | 289 | 45% |
| 0.80 and over | 1,606 | 91% | 577 | 96% |

- The lowest share a read of 1 came from: 0.614 on a 3 s window on `main`, 0.599 among the
  3 s windows extended once the 0.55 gate was in; 0.711 on an 8 s window.
- Why the shortest wins: the least squares fits three moment taps per delay. This plant's
  response sits on `u[k−3]`, with a small tail on `u[k−4]`; delay 1 (`u[k−1..k−3]`) misses only
  that tail. Once the gyro noise fills the residual, delay 1 sits within the 1% tie of the
  least (0–1% over it on all 156 of `main`'s least-squares reads of 1), and the tie takes the
  shortest. Its two leading taps fit the controller's answer to the noise: those reads design
  rate P 0.89–1.40, against 0.68–0.96 from the least squares' reads of 2 or 3.
- On `main`, at core's angle D 0.1, 60 of 1,040 fits at 0.002–0.02 rad/s read 1 (at 0.0045,
  25 of 80); at angle D 0, 96; at 1.0, none: less angle D damps the hover less, and the quieter
  excitation sits closer to the noise.
- With 3 s windows past 0.55 extended and windows past 0.68 noisy, none of the 3,120 fits at
  0.002–0.02 rad/s reads 1, at any of the three angle D.

**So:** a window leaving more than 0.55 of the rate's change unexplained is excited longer
before the least squares is trusted with it, and one leaving more than 0.68 is noisy
(`EXTEND_UNEXPLAINED_SHARE` and `NOISY_UNEXPLAINED_SHARE` in core's `tuning::identify`;
[design search](../architecture/autotune-design-search.md), *Noisy windows*). The shares rest on
one simulated plant's shape: a real airframe's windows past 0.55 are worth replaying the same
way.
