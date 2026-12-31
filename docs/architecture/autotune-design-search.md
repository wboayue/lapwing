Part of the [architecture overview](../../architecture.md).

## Design search

**Design search** (`StagePlan::copter_design_search`, the copter default;
[#312](https://github.com/wboayue/lapwing/issues/312)). A search from the start gains
spends most of each stage settling before each step: on the sim, a rate stage's 50 s holds about 5 s of
stepping, an angle stage's 61 s about 24 s (182–627 s per row); QuadCopterX in RealFlight
takes about 9 min. The design search fits each axis and designs its gains, then searches
each loop from its design, so the search starts near its answer.

### Identify

* *Identify* (`tuning::IdentifyProbe`, in each `Method::Design` stage): a shrinking square
  wave of 0.7 rad/s added to the rate setpoint, every loop closed (PX4's excitation:
  `mc_autotune_attitude_control`'s `getIdentificationSignal`, `MC_AT_SYSID_AMP`, added to
  the rate setpoint by `mc_att_control`), and a least-squares fit of the axis's body
  rate to its moment command: a second-order model with a delay (PX4's `ArxRls<2,2,1>`), the
  delay the shortest within 1% of the least residual among those whose moment pushes the
  axis the right way (a positive moment-weight sum). In RealFlight the fits explain only
  35–72% of the rate change, so noise picks among near-tied delays: 10 of 67 recorded
  QuadCopterX fits read under 20 rad/s² (negative in 7); replayed with the filter, 5 did
  (#529). A wider tie (5%) left 1 but took 1-tick delays in 6, which design too hot a loop:
  one rang and failed its stage. A fitted pole at or below 0 is a lag under a tick, which
  the delay absorbs, and designs as zero lag (D 0): in RealFlight both copters' poles
  scatter from −0.2 to 0.2 on noise (Titan Cobra delay 9–10 ticks, QuadCopterX 3–4), and
  half the fits, failing as no lag, ended Cobra design searches after three in a row.
  Replayed, all 26 recorded fits design rate P within 0.47–0.54 on the Cobra and 0.61–0.84
  on QuadCopterX, against 0.48–0.54 and 0.69–1.10 from the 11 that had a lag (#563). PX4
  designs from the fitted coefficients with no lag step (`pid_design::computePidGmvc`), so
  a near-zero pole gives it a near-zero D the same way. An angle stage's fit runs on the
  rate loop under it. A 4°
  wave on the angle setpoint was rejected: its sustained part scales with the start's angle
  P, and each edge kicks the angle D into a one-tick moment spike clipped at 1, which
  RealFlight delivers in part. On the Titan Cobra's start (angle P 3, rate P 0.59) the
  spikes were most of roll's excitation and fit 11 rad/s² against pitch's 22–24, so the
  design rang; without angle D, roll didn't fit at all. On the rate setpoint roll fits 23
  against pitch's 27 (#561). The
  probe records the window and fits it when the excitation ends; the least-squares
  fit takes the rate's change on the last rate and the last change, since fitting the last
  two rates side by side loses the lag in `f32` (up to 1.6 ms off, #516), and recursive least
  squares hadn't converged in 3 s. On the sim, 3 s per axis fit the same
  model from the low, own, and ×3 starts, recovered each airframe's motor lag (29.8, 49.1,
  14.9 ms against 30, 50, 15), and found the actuator delay (1, 3, and 6–7 ticks clean, at
  10 ms, at 25 ms). The fit reads the raw rate and moment: a low-pass on both (PX4's
  autotune prefilters alike) kept the sim's gyro tone out of the rate terms, four poles at
  40 Hz passing 28 of 30 noise-row runs over 5 noise seeds, but on RealFlight's QuadCopterX,
  whose dynamics aren't the model's, every cutoff tried (40–80 Hz, two to eight poles) read
  the 5–13 ms lag as 10–270 ms, and the designed rate P fell to half (#373).
* *Noisy windows* (`IdentifyProbe`, #551, #603): in closed loop the controller feeds gyro
  noise into the moment, so the least-squares fit reads that noise as the airframe: with the
  sim's 0.02 rad/s of white noise alone it read every airframe's lag as 0, and with its
  90 Hz tone it designed rate P from 0.23 to 16 against 0.67–1.90. So the probe fits by least
  squares first and gates on what it leaves unexplained, the residual's RMS per tick: past
  0.017 rad/s the window is noisy. RealFlight's windows leave 0.002–0.012 (eXplora and
  QuadCopterX, 8 windows), the sim eXplora with 0.01 rad/s of gyro noise 0.012, and the sim's
  noise rows 0.024–0.100. A clean window leaves under 0.001 whatever its gains: a gate on the
  rate's own noise (the RMS of its second difference) read a clean `racer` at 1.75× its
  gains, ringing, as 0.074 against RealFlight's 0.020 at most.

  A window is noisy too when the least squares leaves more than 0.68 of the rate's change per
  tick (its RMS about the mean) unexplained, whatever the residual: the excitation then moves
  the axis less than the gyro noise does, every delay fits about as well, and the 1% tie takes
  the shortest. Under HIL on core's defaults (rate P 0.15), through the board's estimate with
  0.01 rad/s of gyro noise, the 0.7 rad/s excitation left 0.0118–0.0129 rad/s, under the
  absolute gate, but 0.82–0.87 of the change, 5–7 delays tied, and the fit read 1–2 ticks for
  a true 3–4 and designed rate P 0.87–2.95, against 0.60–0.87 from the same windows' true
  rates. Every window the least squares reads cleanly leaves 0.35–0.66 (28: RealFlight's
  QuadCopterX and eXplora, the HIL windows' true rates, and their estimate at rate P 0.94),
  and #529's run 33, a fit known to have picked noise, 0.688
  ([finding](../findings/hil-noise-dominated-windows.md)); on the sim an extended window read a
  3-tick delay as 1 from 0.711 up (below). The absolute residual doesn't tell
  the two apart (0.0118–0.0168 on both sides), and the absolute gate stays beside the share,
  so a window noisy before stays noisy.

  On the sim flown as the board flew HIL (core's defaults, angle D 1.0, on the `FusionNav`
  estimate, the fit and design spread at 1,400 rows a tick), over 10 seeds at 0.01 rad/s of gyro noise, the
  share completes the autotune 9 and 7 times on the sim QuadCopterX and on it shaped as
  RealFlight's fits (3 ticks of delay, a 3 ms lag), against 2 and 0 on the absolute gate
  alone, and the 3-tick plant's rate fits read 1 tick on none of 40 against 18 of 53,
  designing rate P 0.83–1.04 against 0.37–1.75. Between 0.6 and 0.8 the share completes 8–10 and
  7–9: the gate comes from the recorded windows and the sim's delay reads (below), not the
  autotune's completes. What it leaves fails mostly in the pitch
  angle stage (`NotSettled`), as the absolute gate alone does at 0.02 rad/s, where every fit is
  integrated: the angle D. At core's default 0.1 the autotune completes all 10 on both plants
  at 0.01 and 0.02 rad/s ([#1004](https://github.com/wboayue/lapwing/issues/1004)).
  Rejected there (completes of 10 on the two plants): noisy when 4 or more delays tie (3,
  0); the least residual outright, no tie (3, 3); noisy when the least squares reads 1 tick
  and no lag (9, 9, but it catches only those: 21 of 40 fits still read 2 ticks for 3); every
  window integrated (8, 8; it changes the noise-free path, the sim QuadCopterX's final rate P
  2.70 → 1.67–2.43, and costs every stage the extension and the board's 16 s fit); an extended
  window integrated even if it ends quiet (9, 7; on the airframe's configs its designs spread
  1.03–2.07 against 0.89–1.09); and after a design that doesn't hold, the stage's next fit
  forced noisy (2, 2: the first fit still designs up to P 2.75, which rings through the settle).

  A quiet window takes the noisy path too when its fitted lag is one its own moment weights
  cancel (`RateModel::lag_is_cancelled`): under half their weight left at the lag's pole,
  `|m₀ + m₁/p + m₂/p²| / Σ|mᵢ|` under 0.5. A slow torque the least squares has no term for
  (QuadCopterX's drag 5.2 cm above its CG, following sideways speed) bends a short lag into a
  long one whose pole the weights' zero sits on. With no gyro noise, as RealFlight's SITL flies
  the true state, the sim QuadCopterX shaped as RealFlight's fits (3 ms lag, 8 ms delay) read
  its 3 ms lag as 51 ms to 33 s at shares under 0.23, and a board on core's defaults completed
  the autotune on none of 10 seeds (`Design(NotALag)`, `Tilt` to 48°, `YawRate NotSettled`);
  with the gate, on all 30 swept, the lag read 3.5–6.2 ms: each window, extended, still
  reads cancelled (shares 0.004–0.25 over 10 seeds) and takes the integrated fit. The sim's
  shares run from 0.005
  to 1 with no gap, right up to 0.5 from both sides (0.494 and 0.523 on the sim QuadCopterX
  at its 15 ms lag), so 0.5 is a judgment with no margin, picked by what each error costs. A
  window sent on wrongly flies 5 s more at twice the excitation and is classified again at
  its end. On core's defaults with no noise the sim QuadCopterX sends 19 of its 40 fits
  (shares 0.26–0.40), whose 3 s least squares read its 15 ms lag as 28.8–42.2 ms; at 8 s
  every one reads quiet and uncancelled (0.67–0.77) and keeps the least squares, reading
  17.3–18.9 ms. It designs rate P
  1.90–1.99 and D 0.033–0.046 against 1.91–2.15 and 0.046–0.088 (the search still ends at
  2.70; runs 320–328 s against 312–317). A window kept wrongly flies the least squares' lag,
  which the design hold and the tilt envelope then judge. Other plants at no noise move too
  (final rate P, main against the gate): at a 20 ms lag 1.33–1.99 against 1.15–1.57, the sim
  QuadCopterX with the 8 ms delay 1.07–2.02 against 1.20–1.43, the RealFlight-shaped plant
  without the drag torque 1.09–1.98 against 1.09–1.17. The recorded windows (RealFlight's and
  HIL's true rates, 18) all fit a lag under 3.2 ms or none, where the share is large
  whatever the weights (8.9 or more), so none tests the threshold on an airframe with a
  15–40 ms lag. Under 0.005 rad/s of gyro noise or more no quiet window reads cancelled, so
  the noisy rows above are unchanged
  ([finding](../findings/quiet-fit-cancels-short-lag.md), #1039). A cancelled window past 20%
  saturated keeps the least squares, as any quiet saturated window does (below): aborting it
  `Saturated` cut `quad_x`'s ringing 50 ms start four times and kept rate P 0.41 for 2.7, and
  taking the integrated fit there ended the same, after each fit rang 5 s more at ±1.
  Rejected there (completes of 10 on the RealFlight-shaped plant at no noise): two moment
  weights (0; still 23 ms); the most negative weight dropped and refitted (10, but with no
  noise every fit reads 1 or 2 ticks for 3, 20 of 40 each); the integrated fit on the
  unextended window (0; 56 ms); a weight under −0.1 of the largest read as noisy (10, but it
  flags RealFlight's eXplora roll window, which the integrated fit designs hot on 3 s, below); a stricter
  design hold, 0.1 rad/s (0: it catches the ringing designs, not the misread); and a seventh
  least-squares term for the slow torque (offline only, 3.9–6.8 ms, but a 7×7 solve at each
  delay on the board).

  A window that isn't noisy but leaves more than 0.55 of the change unexplained is excited to
  the noisy length too, then fitted as it reads at the end: the excitation lifts the axis only a
  little over the noise there, and the 1% tie can still take a delay too short. On the sim with
  the board's wiring at core's defaults (angle D 0.1, less damping in the hover, so a quieter
  excitation), on QuadCopterX shaped as RealFlight's fits, 3 s windows read the 3-tick delay
  as 1 from 0.60 unexplained up (1% of them at 0.60–0.65, 31% at 0.72–0.75), and 8 s windows
  from 0.71 up ([finding](../findings/least-squares-short-delay-share.md)). Over 40 seeds, roll
  and pitch, the delay read (ticks:fits) and, at 0.0035 and 0.005 rad/s, the rate P designed:

  | gates | 0.0035 rad/s | 0.005 | 0.01 | short reads, 0.002–0.02 rad/s, angle D 0.1 / 1.0 / 0 |
  |---|---|---|---|---|
  | noisy past 0.75 | 1:5 2:71 3:4; P 0.70–1.11 | 1:13 2:54 3:13; P 0.74–1.32 | 1:3 2:77 | 60 / 0 / 96 of 1,040 |
  | extended past 0.55, noisy past 0.68 | 2:18 3:62; P 0.78–0.86 | 2:60 3:20; P 0.78–0.89 | 3:77 4:3 (integrated) | 0 / 0 / 0 |

  From core's defaults the autotune still completes 30 of 30 at 0.003–0.03 rad/s on both plants. On
  the 3-tick plant at 0.01 rad/s its fits turn integrated and it tunes hotter, as it already did at
  0.02: final roll rate P 0.98–1.20 (median 1.04) against 0.85–1.05 (0.90), pitch 0.87–1.30 (1.06)
  against 0.85–0.92 (0.88), 56 of 60 past 1.0 against 1 (at 0.0075, 2 against 0; at 0.02, 35 on
  both). The tuned loops, stepped as the spec steps them (4 each way per loop, on the same board
  wiring and noise), meet it on every step on both: at 0.01 rad/s rate overshoot 1.3–1.7% on
  average, at most 4.0%, against 1.7–1.9% and 4.8%; bounce-back at most 5.0% against 5.2% (the spec:
  5% and 10%); 10–90% rise 32–33 ms against 37–38 ms; settled within 0.07 s on both. On the sim
  QuadCopterX (1 tick, 15 ms motors) it is 1.83–2.70 at 0.01 rad/s against 0.75–2.70, its fits
  integrated; at 0.003–0.005 rad/s the least squares reads its lag as 2–3 ticks of delay with either
  gate, which the lag check (below) sends on (on the airframe's own start and wiring, rate P then
  ends at 2.70, as without noise). Rejected, over 20 seeds at 0.003–0.01 rad/s, angle D 0.1 and 0
  (short reads of 320 at each D): noisy past 0.70 alone (5, 6: 3 s windows under it still read 1);
  extended past 0.55 alone (3, 3: 8 s windows at 0.71–0.75 read 1); a gate of 0.65 for the extended
  window only (23, 43); extended past 0.60 or 0.65, noisy past 0.70 (0 and 1, 1 and 2); noisy past
  0.72 (0, 1); the least residual outright, no tie (3, 8); the longest tied delay (2, 2, and up to
  16 of 40 read 4); noisy past 0.65 or 0.66, which calls the HIL estimate's clean windows
  (0.59–0.66) noisy; and every window integrated (none short, but it changes the noise-free path,
  above). Past 0.55, noisy past 0.70 reads none short either; 0.68 keeps 0.03 under the 8 s windows'
  0.711 and 0.02 over the recorded clean windows' 0.66.

  Gyro noise under every gate above can still cost a quiet window a long motor lag. The least
  squares predicts one tick from the measured rates before it, and a 60 ms lag moves the rate by
  about the noise in a tick, so a model with 10 ticks of delay, no lag, and a third of the
  acceleration predicts as well as the right one. The design from it rings: RealFlight's Quail X4 at
  2–3 Hz with the moment at ±1, until the stage failed `NotSettled` (#959). So before a quiet window
  keeps its least squares, the lag check (`LagCheck`) runs that model on the recorded moments alone
  (a [free run](../glossary.md)) and compares it with the best plain lag and delay on a coarse grid
  (10 lags by 20 delays), both sides integrated as the integrated fit's are. When the grid explains
  over 0.03 more of the variance of the rate's change, the window takes the noisy path, and a window
  that clips (below) aborts `Saturated`, which lowers the start. So does one whose best lag on the
  grid is over 10 ms, unless its least squares is exact (0.0005 rad/s a tick or less unexplained): a
  15 ms lag read as delay often leaves no more than a right fit does, but the grid runs on recorded
  moments, which gyro noise doesn't bias, so it still reads the lag. In core's recorded windows,
  right fits put the grid's lag at 0–7.5 ms and misreads at 25–128 ms. In effect an axis with a real
  motor lag takes the integrated fit from about 0.0003 rad/s of noise, and a noise-free sim keeps
  the least squares, right there. A right fit isn't always the better tune: on an axis with little
  authority for its lag the design asks for more than the search or the moment allows. There the
  search lowers D with P ([Search](#search)), but some such axes still end slow, or fail, with no
  noise too, where the misread's low gain completed. RealFlight's windows that lost the lag leave 0.050–0.22
  (the Quail X4's 8 and the eXplora's roll, 3), those that read it 0.023 at most (33: the Titan
  Cobra, QuadCopterX, the eXplora's pitch, and HIL's true rates)
  ([finding](../findings/least-squares-loses-long-lag.md)). On a board the check spreads over ticks
  as the integrated fit does (about 160,000 rows on 3 s, 0.45 s at 1,400 a tick), the excitation
  going on meanwhile so an extended window has no gap.

  Rejected there (sim autotunes completed of 121, `main` 84, the check 119, 115 at a limit of 0.06): a fit at the
  delay ceiling read as noisy (90; the misread isn't always at the ceiling); the free run
  against a fixed 0.25 left unexplained (108, and it fails the sim eXplora's design search);
  the free run past 2.0× what the grid leaves (104; RealFlight's misreads are 1.1–2.2× and
  its Titan Cobra's right fits up to 1.54×); every window integrated (103, and it fails six sim
  tests and costs a board 16 s a fit); and the check with a clipped window keeping its least
  squares (106: a start that rings at the limit keeps the misread).

  Rejected for the short lags the variance misses (sim autotunes of the Quail X4 completed of 1,120,
  `main` 933, the rule all): the grid's lag over 10 ms longer than the least squares' (1,043; a
  partly read lag slips through); that, and aborting a rate stage's clipped window that leaves over
  0.002 rad/s a tick (1,090; over 0.001, 1,076); no exactness test (completes all, but moves
  noise-free tunes: the racer's 1.16 to 0.79 on one axis); exact up to 0.001 rad/s (the sim's
  `quad_x` at 24 ms of delay and `quail_x4` miss the step spec under 0.0005 rad/s of noise); a lower
  variance limit (no limit separates them).

  A noisy window goes on to 8 s at twice the amplitude (`IdentifyConfig::noisy`,
  1.4 rad/s for the copter) and is classified again; still noisy, it takes the integrated fit
  (one quiet at its end keeps the least squares). The recorded moment goes through
  each lag on a grid (0, then 1–500 ms in 5% steps, refined between the best point's
  neighbors) and each delay in half ticks (the zero-order hold leaves a moment's first tick
  partly felt), and the rate is fitted to it with a gain and a constant, both sides through a
  0.1 s leaky integrator, the measured rate only the target. Integrated, the target's noise
  is mostly the current tick's, which no moment commanded before it carries. In the per-tick
  form the rate's change holds the last tick's noise too, which the moment one tick on
  answered (table). Gyro noise fills the residual, every delay within 0.05% of the least, so
  the least wins outright, where the least squares' 1% tie took the shortest.
  Under the sim's noise with 10 ms of delay (true 3 ticks; quiet least squares
  reads 3), over 5 seeds on roll and pitch, the read delay, and the rate P designed against
  the noise-free plant's:

  | fit, window | `quad_x` | `heavy_quad` | `racer` | rate P against noise-free |
  |---|---|---|---|---|
  | projected moment, per tick, 1% tie (rejected) | 1 | 1 | 1 | 2.0–2.9× |
  | the same, least residual | 2–10 | 8–10 | 3–7 | 0.33–1.39× |
  | integrated, 0.7 rad/s, 3 s | 4–8 | 4–7 | 3–4 | 0.51–1.29× |
  | integrated, 1.4 rad/s, 3 s | 3–5 | 4–5 | 3–4 | 0.75–1.40× |
  | integrated, 0.7 rad/s, 8 s | 3–5 | 4–5 | 3–4 | 0.81–1.57× |
  | recorded moment per tick, extended to 1.4 rad/s, 8 s | 1–8 | 3–5 | 3 | 0.57–2.29× |
  | integrated, extended to 1.4 rad/s, 8 s | 3–4 | 4 | 3–4 | 0.88–1.08× |

  Noise-only rows (true 1 tick) read 1–2. The extension costs 5 s per noisy fit, and the
  fit about 12 ms on a desktop, against 0.1 ms for the least squares; the window (26 KB) holds
  8.2 s. A board takes the fit a budget of rows a tick after the window ends
  (`IdentifyConfig::fit_rows_per_tick`): on the ARK FPV's M7 with its FPU, 1.83 s at once, 16 s
  at 1,400 rows a tick ([autotune](autotune.md), fit and design cost; #306).

  The gate stays: on a quiet window the least squares is exact (a cancelled, lost, or long lag
  aside), and the integrated fit on a 3 s window designs hot. On #539's eXplora roll window it read
  4½ ticks and 98 ms of lag against the least squares' 9 and 2 ms, and, cancelling the whole lag,
  designed rate P 1.48 against RealFlight's 0.94 (pitch 3.16 against 1.69, QuadCopterX 15–35% over).
  The lag is RealFlight's, though: excited to 8 s (the extension gate, above), the roll can read 5
  ticks and 113 ms, which predicts the flown roll steps where the least squares' 10 ticks, the fit's
  ceiling, doesn't; of five 8 s roll windows recorded, one read the lag and four the ceiling again
  ([finding](../findings/explora-roll-lag.md)); the lag check sends such windows on. The design
  cancels 60 ms of such a lag (below).

  A window past 20% saturated never takes the integrated fit: the ×3 starts ring at the rate
  loop's ±1 for 510–629 of 750 ticks, and a clipped moment isn't the one the airframe felt.
  A saturated window that is quiet and kept its lag takes the least squares, exact there. One
  that is also noisy, or lost its lag, has no usable fit (the least squares designed `quad_x`'s rate P 8.1 against 1.9),
  so the probe aborts (`IdentifyAbort::Saturated`) and the design
  stage lowers its start, every gain ÷ 1.6, and fits again at once, up to eight times (the
  search's cap, below). The refit doesn't wait for the settle: gains a cut below ones that
  rang seldom settle. On the rows over the time budget (the trims, and `heavy_quad`), every
  wait ran to the 10 s timeout, where an identification starts anyway, so each 3 s fit cost
  13 s. At ÷ 1.6 the ×3 starts under noise stop
  saturating after 4 cuts (`quad_x`, `heavy_quad`) or 5 (`racer`), against 6–8 at ÷ 1.3,
  and their robustness rows take 303–334 s against the 350 s budget, where waiting at ÷ 1.3
  took up to 510 s (#673). Rejected: refitting at once at ÷ 1.3 or ÷ 2, which missed the
  step spec on 4 and 3 of the 15 ×3 noise rows over seeds 1–5 (÷ 1.6: none); ÷ 1.6 still
  waiting (366–419 s); and a budget raised to the slowest ×3 row, which would hide the wait.

  Rejected (#551, #603): the moment projected on the excitation (10 past offsets, six slow
  lags of it, and a constant), which drops the noise-driven moment, most of the window's
  fast content, so its residual didn't tell the delays apart (table); fitting the projected
  rate as the target too (`quad_x` 2–10 ticks at 3 s, 1–10 at 8 s); both sides prefiltered
  at 20–200 ms on the projected moment (1 tick); the recorded moment per tick, not integrated
  (table; `quad_x`'s noise row on seed 2 then fails its roll angle design); the integrated
  fit at 0.4 s (some 2 ticks,
  P to 1.58×) or 1 s; a design for the lowest P among the tied delays (0.3–0.6× the
  noise-free P); the longest delay of a near-tie (eXplora roll P 0.71, pitch 2.06–2.42); the
  delay from the least-squares fit (roll lag 97 ms); a low-pass on both sides of the
  least-squares fit (PX4's prefilter, above); instrumental variables on the lagged
  excitation (erratic, P 0.2–23); one moment term (worse); and a free weight on each of two
  ticks instead of half-tick delays (fitted noise, opposite in sign). A real airframe whose
  vibration crosses the gate takes the integrated fit, which on 3 s designs a delay-dominated
  axis hot (the eXplora's roll, above).

### Design

* *Design* (`tuning::design_rate`, `design_angle_p`, `COPTER_LOOP_SHAPING`): rate D/P at the
  fitted lag, so the PD's zero cancels the motor lag, up to 60 ms of it
  (`LoopShapingConfig::max_cancelled_lag_s`; past it P reaches the margin through the rest,
  below); rate P for a 65° phase margin on the
  model's frequency response, its delay and the stabilizer's gyro filters included
  (`GyroFilters`: the low-pass, and the notch when on; left out, the low-pass took all but
  2° of `quad_x`'s margin, #373); rate I at `rate_i_per_p` of P;
  angle P the
  largest in the angle search's range that keeps a 65° margin on the angle loop around the
  designed rate loop, less 10%, the rate loop's D on its measurement and P alone on its
  setpoint. A fit whose moment pushes the axis the wrong way has no design: its phase
  starts half a turn from an integrator's, and through the gyro filter drifts across the
  margin, which would read as a crossover. The angle loop's model leaves the rate I out: its zero sits
  about 45× below the angle crossover, and around a fit with a pole just outside the unit
  circle it flipped the design between P 9 and none on near-identical fits (#374). The 65°
  margin met the step spec on every clean, 10 ms, and 25 ms row of `quad_x`, `heavy_quad`,
  and `racer`, from both starts (60° and 55° each missed on some). A fitted integrator past
  1 (an unstable pole from a ringing start, whose phase meets no crossover) is held at 1. Angle P by margin rather than by model steps: both put it at the
  range's top on every row, and the steps cost about 19k simulated controller ticks between
  two flight ticks, the margin up to 18 sweeps of the grid, about 7.5k frequency points
  (#517). The design runs on a log-spaced grid from 0.1 rad/s to Nyquist, each crossing
  refined by bisection. A design stage commits its gains without steps, once the vehicle
  holds the settle about the loop's axis on them (0.5 s within the settle timeout); a design
  that doesn't, or breaches the envelope, goes back and the axis is fitted again, as an
  unusable fit is. In RealFlight, fits reading 8 and 19 rad/s² against 25–71 designed pitch
  rate P 3.93 and 2.30, which rang at 0.6 rad/s on pitch and kept the stages after them
  from settling (#518). Only the loop's axis counts, since the other may still ring on its
  start gains. A ceiling on the designed P can't tell those apart: healthy sim designs reach
  P 4.66 (`quad_x` clean), and 31× a low start.

  The cancelled lag is capped at 60 ms (`COPTER_MAX_CANCELLED_LAG_S`). D acts on the measured
  rate, not the setpoint, so the setpoint still meets the pole D cancels: a long lag cancelled
  whole slows the response to it, and a 0.25 s step ends short. RealFlight's eXplora roll, a
  113 ms lag cancelled whole (D 0.135 for P 1.19), ended its rate steps at 0.78, none risen,
  where `main`'s 10-tick reading (D 0.006) tuned to steps risen in 163 ms, ending at 0.95. On
  the sim eXplora with that lag (#1057) at 0.01 rad/s of gyro noise, over 3 seeds, the tuned
  roll rate steps rise within 176 ms and end at 0.93–0.94 with the cap, and within 168 ms
  ending at 0.96–0.98 at 50 ms; at 65 ms one seed's rise and two don't, at 70 ms the stage
  ends `Kept(Worse)` on all three, and uncapped none rise (0.69–0.72), nor at 90 or 75 ms
  (0.71–0.77, 0.82–0.84), all by a search that didn't ask them to ([finding](../findings/explora-roll-lag.md)). The cap sits near
  that edge. 60 ms is the Quail X4's measured spin-up (42–68 ms, median 60), so every fit at
  or under 60 ms is cancelled whole as before. Rejected: a 30 ms cap, whose roll steps rise as
  well, but which lowers D on `heavy_quad`'s and the Quail X4's 50 and 60 ms lags and fails 7
  sim tests (`heavy_quad`'s design search and 25 ms robustness rows, the Quail X4's design
  search from core's defaults, `initial_gains`' small copters, and two identify tests); and D
  0 past the cap, as for the full-size multirotor (P 0.23 on the eXplora's fit, its designed
  step ending at 0.45).
* *Full-size multirotor* (`StagePlan::large_copter_design_search`,
  `LARGE_COPTER_LOOP_SHAPING`): rate D 0, rate P for the 65° margin through the motor lag,
  the start's rate I kept, then the large-copter search. Cancelling the lag puts the
  crossover where the delay and gyro filters leave the margin, about 50 rad/s on every sim
  copter: 1.25–2.5× 1/lag on `quad_x`, `heavy_quad`, and `racer`, 8.5× on the Alia 250's
  0.17 s lag. The fit is exact there (lag 0.170 s, roll 1.74 and pitch 1.04 rad/s² on any
  window), so the design is right on the clean model: rate P 28.6 and 47.7 with D 4.9 and
  8.1 meet the large steps' spec. But the search after it, its P capped at 3, lowers P,
  and with D held the Alia never settles; and under gyro noise that D clips every loop and the
  run loses altitude. Without D, from rate P 1 and 3, the design gives P 1.65 and 2.75 and
  the search ends at 1.49 and 2.48 (hand tune 1.52, 2.57) in about 13 min of sim time,
  against 11–15 for the search alone. Rejected: the search's rate P range raised to 100 (P
  climbs to 69, 1212 s); the designed P capped at 3 with D scaled (pitch angle design fails,
  2 misses); D at a quarter or half of the lag-cancelling D (5.8% overshoot; clipping); the
  design alone, without the search (its D clips every loop under gyro noise) (#572).

  Its excitation is smaller than the copter's: 0.2 rad/s, the size of its rate steps, going on to
  0.4 (`LARGE_COPTER_IDENTIFY`). Any gyro noise from 0.0003 rad/s makes the least squares read
  the 170 ms lag as delay, so the lag check extends the window to 8 s, as designed. At the
  copter's 1.4 rad/s an extended window asks the roll angle stage's rate loop, on its designed
  P 1.65, for 2.3 times the full moment at each edge, and the body gains only 1.74 rad/s² through
  that lag, so the moment stays at its limit: 26% of the window clips, past the fit's 20%, and
  the stage ends `Saturated`. An angle stage has no start gains to lower and try again. At 0.4 at
  most 8.5% clips, at 0.2 none. Its rate steps are filtered at 10 Hz, as yaw's are: 0.005 rad/s of
  noise is 2.5% of a 0.2 rad/s step, against a 5% overshoot limit, and at 40 Hz the search lowers
  P from a right design. Tuned from rate P 1 and 3 at 0.005 rad/s, 20 seeds each (sim, #1078),
  the runs whose every P is within 25% of the airframe's, and the farthest P where all 40
  complete:

  | Excitation, then extended (rad/s) | 40 Hz | 20 Hz | 10 Hz |
  |---|---|---|---|
  | 0.7, 1.4 (the copter's) | 0 of 40, `Saturated` | 0 of 40, `Saturated` | 0 of 40, `Saturated` |
  | 0.7, 0.35 | 16 of 40 | 20 of 40 | 20 of 40 |
  | 0.7, not extended | 24 of 40 | 33 of 40 | 33 of 40 |
  | 0.5, 0.5 | 28 of 40, 27% | 38 of 40, 26% | 40 of 40, 21% |
  | 0.35, 0.35 | 30 of 40, 30% | 40 of 40, 22% | 40 of 40, 21% |
  | 0.25, 0.5 | 33 of 40, 29% | 40 of 40, 23% | 40 of 40, 18% |
  | **0.2, 0.4** | 32 of 40, 30% | 40 of 40, 24% | **40 of 40, 21%** |
  | 0.14, 0.28 | 35 of 40, 30% | 40 of 40, 23% | 40 of 40, 21% |

  Five sizes pass every run at 10 Hz, clipping at most 2.4% (0.14) to 17.6% (0.5) of a window.
  0.2 is the plan's own rate step, its extension double that, as the copter's is. Also rejected:
  lowering only the extension, to 0.7 (pitch angle still ends `Saturated`) or 0.35 (fails from
  rate P 3, whose 3 s window already clips 21%); 0.35 going on to 0.7 (5 of 50 runs `Saturated`
  in pitch angle, 0.0003–0.005 rad/s); and a clip limit of 50% in place of 20%, which every
  airframe's fit shares and which still misses at 0.005 rad/s (3 of 10, at 40 Hz). At 0.01 rad/s
  every run completes but 33 of 40 tune P low (33% at most), and at 0.02 none agree.

### Search

* *Search* (`SearchPlan::copter`, after every loop is designed): the step search from the
  design, P bracketed from it in either direction, D as designed. Designing everything first keeps a loop still on its start gains from ringing through
  another's steps: `racer`'s pitch on its high start with 25 ms of delay (±2.8 rad/s, #518).
  D stays fixed while P moves (but on a weak axis, below), even though D/P then no longer matches
  the fitted lag: the fixed D is what lets overshoot bound P. Rejected: D scaled with every P tried, so D/P stays
  the lag. Larger P then brings larger D, and most searches end at the top of the range (2.7
  after the back-off). Of the 49 robustness tests (48 rows and the noise-seeds test, 72 runs
  in all), 24 passed, against 48 of 49 on fixed D (the 49th, `racer` at 25 ms, is ignored). 22
  runs ended `NotSettled`, 18 of them on pitch rate. `heavy_quad`'s noise rows missed the
  spec 4 times each in 443–763 s, against none in 305–338 s.
* On a weak axis D falls with P. An axis with little authority for its motor lag designs a rate P
  above the search's `max` (3), and its D cancels the lag at that P. Held while the search lowers P,
  that D is too much: it brakes on the measured rate, so the loop slows, and every P whose steps
  don't clip rises too late or not at all. On the sim's `quail_x4` at twice its roll and pitch
  inertia the design is P 3.45, D 0.181, and the search ended at P 2.08 on steps that stopped short.
  So from a design above `max`, D = design D × (P ÷ design P)^1.5: there it ends at P 1.23–1.40,
  D 0.036–0.051, its steps rising in 0.125–0.130 s against the spec's 0.14 s (#1084). In proportion
  to P, the lag stays cancelled in full and the steps rise late (0.152–0.168 s); at P^1.75 or P²,
  they overshoot. No robustness row reaches this path: every design on those plants sits under `max`
  (#683). Rejected: D falling with P from any design (it fails two of the robustness table's rows
  and one of its noise seeds), and only once a step rises slower than 0.14 s (it needs a public
  threshold, and `quad_x` and `quadcopter_x` at 2–2.5 times their inertia end slower).
* A weak axis whose design sits under `max` is searched twice (#1100). On `quail_x4` at 1.4 to 1.7
  times its inertia the design is mostly P 2.4–2.95. The moment limit, not overshoot, stops P there:
  steps on the design, or on the next P up, keep clipping, so the search ends below the design on
  the design's D, rising in 0.15–0.19 s. That is how the search tells such an axis: steps on some P
  kept clipping, and the verified result, its P below the design's, still rises late, in over half
  its step's window (0.125 s of 0.25 s). It then brackets and verifies again from that result, D
  falling with P below the design's as above, and keeps the second result only if every step rises,
  faster than the first's. Every run from 1.35 to 2.2 times the inertia meets the step spec, rising
  in 0.103–0.140 s, for up to 133 s more (4 or 5 runs a scale, with no gyro noise to 0.005 rad/s).

  A late result at the design's P or above isn't searched again: D stays the design's there, so the
  second search would repeat the first for a minute, and keep the faster of the two on noise. On
  RealFlight's eXplora (design P 0.677) such a repeat moves P from 0.904 to 0.927, for a rise 2 ms
  faster.

  Measured on `quail_x4`, `quad_x`, `quadcopter_x`, `heavy_quad`, and `racer` at 1 to 3 times their
  roll and pitch inertia, with no gyro noise, 0.001 rad/s at 2 seeds, and 0.003 rad/s at one, with
  no delay and 10 ms (640 runs), and with a 1 cm CG offset either way (160 runs: 1 to 2 times, no
  noise and 0.001 rad/s at one seed):

  | Rule for a design under `max` | Runs missing the step spec, of 640 | Worse with the CG offset, of 160 | Robustness table |
  |---|---|---|---|
  | D held | 108 | (the reference) | passes |
  | D falls once any step clips | 56 | not run | `quad_x`'s two CG-offset rows clip 1 tick too long |
  | the same, if the start's steps also rose late | 56 | not run | the same two |
  | the same, once any gain's steps rose late | 56 | 12 | the same two |
  | **searched twice**, below the design's P | 59 | 1, by one step's clipping | passes |

  D falling during the first bracket is what fails under a trim: with less D the steps one way
  overshoot at any P, so the bracket takes P, and D with it, down to a tenth of the design's.
  `quail_x4` at 1.6 times its inertia then ends at P 0.37, or fails.

  With delay a run can end worse than with D held: roll ends faster, and pitch's first search, on
  other noise, keeps nothing. That is two of the 640 runs, at 2 and 2.5 times the inertia with
  10 ms, and one of 400 on other seeds and scales, `quail_x4` at 1.85 times with 5 ms.

  Limits: 2.3 times the inertia or more, 1.85 times or more with 5 ms of delay, 1.55 times or more
  with 10 ms, and a CG offset on a weak axis can still end slow; at four times it fails. A slow tune
  reads `tuned` over the link: only the flight controller's log has its rise.
* At least half of a roll or pitch rate search's steps must rise (`SearchPlan::must_rise`): a
  step that stops short of 90% never overshoots, so the criterion alone passes it. Steps within
  the limits that mostly don't rise still send P up, since a higher P speeds them up, but such a
  result isn't kept. Asking every step to rise was rejected: a trim offset holds one way short,
  and RealFlight's eXplora ended a pair of pitch rate steps at P 1.21 at 0.90 and 1.08, so a good
  gain could be refused for its trim. The eXplora depends on P going up: its designs start with
  every step unrisen, and the search raises P until they rise
  (`docs/findings/explora-roll-lag.md`). Limit: the verify flies 0.9 times the largest pass,
  which can fall back below the P where steps rise, and the search doesn't try nearer the pass.
  It then ends `Kept(Worse)`, keeping no gain it tried above its start. The sim eXplora with RealFlight's roll lag
  does so with the cancelled lag capped at 65 ms (2 of 3 seeds, a P of 1.08 lost), not at the
  60 ms it ships. Measured on the sim eXplora
  with RealFlight's 110 ms roll lag, 3 seeds, D cancelling the whole lag (#1056):

  | Candidate | Roll rate search | Why not |
  |---|---|---|
  | overshoot alone | `Tuned`, steps ending at 0.69–0.73, none risen | |
  | unrisen steps fail | `Kept(NoPass)` | P goes down, slower still; also at the 60 ms cap, where the search otherwise tunes |
  | unrisen steps raise P, never kept | `Kept(Worse)`, back on the run's start | chosen |
  | the same, then D halved and P searched again | `Tuned`, P 0.96, D 0.046, all risen | 440–463 s against 306–316 s, for about the gains the 60 ms cap designs |

  Yaw rate steps needn't rise: their 0.25 s window can end mid-rise (#558).
* The design search searches yaw rate before roll and pitch: their settles leave yaw out,
  so a yaw start that rings spoils their steps instead. On `racer` with 25 ms of delay,
  core's default yaw gains ring, the design's rate gains overshoot by 0–23% from one step
  to the next (0% from a still hover), and the rate searches passed nothing. A search's
  start that doesn't settle within the settle timeout is lowered by the bracket's factor
  until it does, at most eight times, the cap a rate design's saturated fits share (80 s on
  ringing gains; `racer` needs one); a tighter settle (0.05 or 0.03 rad/s) didn't help and
  cost the clean rows their time budget (#552, #598).
* Every copter step may clip for 10 ticks (`COPTER_MAX_SATURATED_S`), and roll and pitch
  are searched and step-tested at 5° (`COPTER_TILT_STEP`): at the tuned angle P 9 a
  step asks for more than full moment for its first ticks, a limit rather than a bad loop
  (#310). On the sim's tuned `quad_x`, 5° steps clip for 5 ticks (6–10 under its trim rows)
  and 10° steps for 13 (`heavy_quad` 15). After a QuadCopterX autotune in RealFlight, the
  10° step test was `Invalid` on all 8 runs, and 3 of 16 angle searches kept their start
  after points whose every step clipped. Swept over the angle allowance, the robustness
  table passed 21 rows at 5 ticks, 22 at 6 and 8 (`quad_x`'s three trim rows gained,
  `heavy_quad`'s weak motor or CG offset lost), and 24 at 10 and 15 (nothing lost). 15 ticks
  would also pass 10° steps but spends 60 ms of a 200 ms rise at the limit. The sim spec's
  clip band reads the same allowance, so the RealFlight check is what judges it. With the
  rate allowance, #518 measured `quad_x`'s angle P held at 9 with 10 ms of delay and its
  steps clipping; on the gyro-filtered rate loop with rate I, those rows pass.
* Under gyro noise, a search's verify settles up to 1.14 times slower than its baseline
  while overshooting within its margin, so `Acceptance` allows 1.2: at 1.1, `quad_x`'s yaw
  and pitch rate searches kept their start as worse on 12 of its 30 noisy runs over 5
  seeds, and every ratio from 1.2 up tunes the same rows with none lost (#672). The sim
  spec judges each step under noise on the mean of 4, ArduPilot's
  `AUTOTUNE_SUCCESS_COUNT`: ArduPilot keeps a gain only once its passing twitches
  outnumber its failing ones by 4 (`AC_AutoTune`), so it never judges on one, though the
  spec's mean is looser (one step can overshoot if the others make up for it). One
  0.5 rad/s yaw step reads 0.6–7.1% overshoot for gains whose mean is 3.5%. Tightening the search instead (a 0.04
  or 0.045 overshoot limit, a 0.85 or 0.8 back-off, 3 verify pairs) moved the misses
  between seeds and cost other rows a clip or rise target or the time budget; judging each
  direction on its own lowered P on the CG-offset rows until their rate steps missed the
  rise target.
* A design that lands on the overshoot limit is the search's largest pass, so the search
  verifies the design itself backed off 10%. That lower P settles slower by design: 1.10–1.15
  times the design's on `quad_x`'s pitch rate over 20 seeds, clean or under the combined
  perturbations, with or without noise (a rate loop's bandwidth goes with its P). Under a trim
  (CG offset, weak motor), how a step flies also depends on the steps before it: each leaves
  the rate I short of the trim, so the angle loop's share of the trim drops out of the next
  rate step and pushes one direction (#675). The baseline flies before the bracket and the
  verify after it: on `quad_x`'s combined row (seed 3, the design's P 0.70 verified at the same
  P), the verify settled 1.24 times its baseline's and overshot 10% one way against 6.5%; held
  level 2 s before each step instead of 0.5 s, 1.02 times. So a result below its start may
  settle slower by start ÷ result times `settling_ratio`, and a verify that fails
  `Acceptance` is judged again against the start flown right after it; a recheck that misses
  the criterion is no standard to fly no worse than, so the verify must then meet the
  criterion or miss it by no more than the recheck, as against a failing baseline. On seeds 1–12 of all 3
  airframes, 8 sets, and both starts (246 runs), only `quad_x`'s combined row from the low
  start changes: it kept its design as worse on seeds 1, 3, and 11 (verifies 1.21, 1.33, and
  1.23 times slower) and now tunes. No other run's outcome or time changes, and with
  `settling_ratio` 1.1999 seed 3 still tunes, through its recheck (its start flown again
  settled no faster than the verify, 0.98). Rejected (#761):

  | Candidate | Runs passing (of 246; 1 ignored, #552) | Why not |
  |---|---|---|
  | `main` | 242 | |
  | `settling_ratio` 1.25 or 1.3 | 244 | seed 3 still keeps its design |
  | `settling_ratio` 1.4, 1.5, or none | 245 | loosens every verify, not just a backed-off one |
  | recheck alone | 244 | seed 11's backed-off verify settles 1.23 times its recheck |
  | back-off allowance alone | 245 | seed 3 meets the 1.33 limit by f32 rounding |
  | 2 s level hold before each step | not run in full | 437–464 s on `quad_x`'s combined row (seeds 1, 3, 11), past the 350 s budget |

  The pitch design itself spreads over seeds 1–12: P 0.61–1.08 before the thrust curve was
  linearized (#360) and 0.70–0.98 after, so which seeds land on the limit moves with any
  change to the plant. Before #360, three of those runs already verified within 2–4% of the
  1.2 limit.
* Yaw rate steps are filtered at 10 Hz, as ArduPilot filters a yaw twitch
  (`AUTOTUNE_Y_FILT_FREQ`), and each yaw bracket point must pass 3 pairs in a row
  (`confirm`; not more verify pairs), toward ArduPilot's 4 (`AUTOTUNE_SUCCESS_COUNT`). At the roll and pitch filter, 40 Hz, gyro
  noise on a 0.5 rad/s step reads as overshoot and bounce-back: only `racer` yaw P
  0.50–0.55 met the spec on all 5 noise seeds, below which a step doesn't settle in its
  window and above which it bounces back past 10%. The searches landed at 0.47–0.61, and on
  seed 2 a verify that bounced back 11% kept the start (P 1.5, overshooting 15%). At 10 Hz,
  0.40–1.05 meets the spec; on 2 passing pairs, seed 5 still passed P 1.23 and its result
  (P 1.11) overshot 5.5%; on 3, every seed lands within the spec. Rejected: 3 pairs at 40 Hz (P 0.41–0.44 on two seeds, unsettled); 10 Hz
  with a 0.8 back-off (yaw steps then miss the rise target on 5 rows, 4 of them
  `heavy_quad`'s); 4 pairs (`quad_x`'s seed 3 from the ×3 start takes 359 s, past the
  budget); 20 Hz with 3 pairs, which passes too (the clean `racer` at P 0.97, 3.7%
  overshoot at 40 Hz, against 7.4% for 10 Hz's P 1.18) but has no source.
  The rows take 6 s longer on average, at most 32 s (#604).
* Under a trim, a rate step overshoots more one way than the other until the rate I holds
  the whole trim: the angle loop holds the rest through its rate setpoint, which the step
  replaces. The I term takes over with a time constant of P/I, 5 s at `RATE_I_PER_P`.
  After the sim's 15 s hover, the tuned `quad_x` pitch rate steps under the combined
  perturbations overshoot 5.4% one way and 1.2% the other; after 30 s, 3.3% and 3.7%,
  about the same as after 60 s. The search judges a pair on its two steps' means, which
  cancels the bias. The sim spec steps a trimmed plant after a 30 s hover (#675).
* Moving the angle loop's share into the rate I as a rate step starts was rejected. An
  autotune step starts while the angle loop still levels from the last one, asking up to
  0.22 rad/s against a 0.05 rad/s trim share, so the transfer failed 37 of 49 robustness
  tests. Low-passed over 1 s, it lowered `quad_x`'s pitch rate P 18% and left `racer`'s
  steps overshooting the other way (3.5–4.1%).
* The trim rows pass, with the rate I term limited in moment (*Retuning `i` is bumpless* in [config ownership](config.md#config-ownership), #374).
  `racer`'s ×3 start breaches the rate envelope in its first fit with 25 ms of delay: the
  abort is the safe outcome, and the row stays ignored.

### Results

* *Why search rather than trust the design:* on QuadCopterX in RealFlight the fits scatter
  (acceleration −74 to 98 rad/s² on one axis within a run, delay 1–10 ticks, against no
  such spread on the sim), so the design alone left a loop slower than its start or put
  back to it in 4 of 7 runs: roll rate designed at P 0.39–1.04 (0.39 rose in 149 ms, the
  hand tune in 98–119 ms), and angle P at its ceiling overshooting 0.06 in 3 (#518). The
  scatter isn't the host's timing: every fit's 3 s held all 750 ticks, and the bad fits had
  no more late ticks than the good ones. The search keeps only gains whose steps passed, so
  a bad fit costs bracket points rather than a bad tune.
* On the sim (#518's sweep), every clean, 10 ms, and 25 ms row of the three airframes from
  both starts passed in 152–380 s (`robustness`); in the same sweep the search from the
  start gains took 308–693 s on the 12 rows it passes and failed the 6 high starts with
  delay to settle. With the yaw search the passing rows take 202–280 s (#296).
* The design's D (D/P at the fitted lag) holds: on the clean plant from core's defaults,
  `quad_x` and `heavy_quad` rise in 52 and 48 ms against the fastest pairs' 48 and 44 ms
  (`autotune`'s rise tests, within 25%; #531). Rejected (#531): the rate search scaling D
  with P (`racer` 24 ms, but `quad_x` 76 ms and `heavy_quad` 112 ms, and 16 of 42
  `robustness` rows against 21); a search maximum of 6 (16 rows); D at 0.5 or 0.7 of the
  lag, with or without that scaling (12–20 rows, `quad_x` 52–72 ms, `heavy_quad` 64–92 ms);
  and a 55° rate margin (18 rows, `quad_x` 72 ms).
* `racer` flies its gyro low-pass at 75 Hz, Mission Planner's initial `INS_GYRO_FILTER`
  for 5-inch props (`ConfigInitialParams`): at core's 40 Hz the filter's lag is a large
  share of its loop's, and its rate search stopped at P 0.55, rising in 28 ms against the
  fastest pair's 20 ms. At 75 Hz it rises within one 4 ms tick of the fastest pair; 80 Hz
  and up loses its noise row's time budget (#552).

### Rejected

* PX4's pole placement (`pid_design::computePidGmvc`): it assumes one tick of delay and found
  no design on any 10 or 25 ms row (#519).
* A gain search on the model: the model doesn't predict overshoot at high gain, so the search
  passed gains that missed (#519).
* ArduPilot's QuikTune ramp (`VTOL-quicktune.lua`): it needs excitation the clean sim lacks,
  missed the spec on some rows at every slew threshold, can't lower a ×3 start more than its
  20%, and was slower on the rate loops alone (#519).
* The design kept after two step pairs on it, without a search: unreliable in RealFlight,
  where the fits scatter (**Results**; #522).
* Refitting until two designs agree within 25%: in RealFlight it settled on a pair of bad fits
  (#522).
* Verifying each loop right after its design: 3 of the 6 rows with 25 ms of delay failed to
  settle (#518).
* Searching the rate loops before designing the angle loops on them: a third of the rows failed
  (`AngleUnstable`, `NotSettled`) (#522).
* Verifying the angle designs instead of searching them: angle P stayed at 9, and `quad_x`'s
  angle steps clipped with 10 ms of delay (#522).
* Relay feedback (Åström–Hägglund) and its tuning rules, which seeded the search from the start
  gains with D and a P cap (`0.6·Ku`): on QuadCopterX it couldn't measure yaw rate within the
  yaw authority left at hover, its angle-loop rule P oscillated once the rate setpoint
  saturated (#295), and its D held the rate search's P below what `heavy_quad` and `racer`
  support (#378).
