# Under HIL at rate P 0.15 the gyro noise moves the rate more than the excitation: the least squares leaves 0.82–0.87 of its change unexplained and reads 1–2 ticks for 3–4

**Measured:** 2026-12-26, the two HIL autotune runs of #1000's check: RealFlight's QuadCopterX
on Evergreen flown by the ARK FPV's `hil` firmware on core's default configs (rate P 0.15,
angle D 1.0), the board's `FusionNav` estimate on readings synthesized with 0.01 rad/s of gyro
noise (`SensorModelConfig::default()`). Each roll and pitch rate identify window (3 s at
0.7 rad/s) replayed through `IdentifyProbe` unextended, on the board's estimated rate and on
RealFlight's true rate. **Data:** #306; the windows are core's fixture
`crates/lapwing/src/tuning/identify/hil_quadcopterx_windows.csv`.

"Unexplained" is the least squares' residual RMS over the RMS of the rate's change per tick
about its mean; "tied" counts the delays within 1% of the least residual; P is the rate P
designed from the fit at the start's gains.

| windows | n | residual, rad/s | unexplained | tied | least squares: delay, ticks; P | integrated fit: delay; P |
|---|---|---|---|---|---|---|
| estimate, rate P 0.15 | 8 | 0.0118–0.0129 | 0.82–0.87 | 5–7 | 1–2; 0.87–2.95 | 3–4; 0.73–1.06 |
| estimate, roll angle designs (rate P 0.94) | 3 | 0.0143–0.0168 | 0.59–0.66 | 1–2 | 3–4; 0.67–1.12 | — |
| the same 11 windows' true rates | 11 | 0.0015–0.0104 | 0.40–0.55 | 1–3 | 3–4; 0.60–0.99 | — |
| RealFlight QuadCopterX, SITL (#585's fixture) | 4 | 0.0030–0.0054 | 0.35–0.43 | 1–2 | — | — |
| RealFlight eXplora roll, pitch (#539's fixture) | 2 | 0.0045, 0.0018 | 0.60, 0.37 | 2, 3 | — | — |
| RealFlight QuadCopterX roll, #529's run 33 (a known noise pick) | 1 | 0.0116 | 0.68 | 3 | — | — |

Left out: run 1's pitch window at row 21217, flown on a ringing pitch with 5.5 ms ticks
(0.90 unexplained on the estimate, 0.85 on the truth).

- At rate P 0.15 the excitation moves the axis less than the noise does: the estimate's
  windows leave 0.82–0.87 of the rate's change unexplained, every delay fits about as well,
  and the tie takes the shortest. Their true rates leave 0.40–0.55 and read 3–4 ticks.
- The absolute residual doesn't tell them apart: 0.0118–0.0168 rad/s on both sides, all under
  the 0.017 gate.
- Every window the least squares reads well leaves at most 0.68 unexplained; every one it
  reads as noise at least 0.82.
- The integrated fit reads the noisy windows' delay as their true rates do, and designs within
  0.73–1.06 against the true rates' 0.60–0.99.

**So:** a window the least squares leaves more than 0.75 of the rate's change unexplained is
noisy, whatever its residual (`NOISY_UNEXPLAINED_SHARE` in core's `tuning::identify`;
[design search](../architecture/autotune-design-search.md), *Noisy windows*). The margin rests
on one simulator's windows: a real gyro's vibration may sit elsewhere, so a real airframe's
first autotune windows are worth replaying the same way.
