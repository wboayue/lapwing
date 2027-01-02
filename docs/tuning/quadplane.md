# Quadplane tuning guide

Tunes a lift+cruise VTOL (quadplane) flown with `QuadPlaneGuidance` and
`QuadPlaneStabilizer`:
- **Hover:** the copter controllers, on the lift rotors.
- **Wing-borne flight:** the plane controllers, on the surfaces and pusher.
- **Between them:** a `LiftTransition`, both sides at once.

The reference airframes are the simulator's
[`airframes::quadplane()`](../../crates/lapwing-sim/src/airframes/quadplane.rs), checked
in `crates/lapwing-sim/tests/quadplane_transition.rs`, and RealFlight's Titan Cobra VTOL,
[`airframes::titan_cobra()`](../../crates/lapwing-sitl-realflight/src/airframes.rs),
whose rustdoc holds its values and the flights behind them
([#433](https://github.com/wboayue/lapwing/issues/433)).

## What makes a quadplane different

The vehicle stays level, so the two sides never fight over the same actuators. A transition
doesn't hand control from one controller to the other. Instead it trades the lift: the lift
rotors' thrust and moments are weighted by a lift share, and the wing flies in full.

- **Forward:** the lift rotors hold the hover while the pusher builds airspeed, then hand
  the lift to the wing over a fixed time.
- **Back:** the pusher is cut, and the lift rotors take the lift back while drag slows it.
- **Copter flight at speed:** tilted nose down, the wing at negative α pushes it down, and
  tail first it can flip ([#427](https://github.com/wboayue/lapwing/issues/427)).
  Forward thrust hands the nose-down pitch to the pusher (below). Waypoint legs turn the nose
  along the leg first (`GUID_YAW_SLEW`, 60°/s; 0 holds the heading), so the pusher can help.
  The turn's rate builds and eases off at `GUID_YAW_ACC` (40°/s²), and the leg leans over at
  `GUID_LAT_JERK` (5 m/s³), so neither the yaw moment nor the tilt steps at a leg's start
  ([#970](https://github.com/wboayue/lapwing/issues/970)); braking and turning at speed swing
  the tilt at `GUID_LAT_BJERK` (40 m/s³,
  [#973](https://github.com/wboayue/lapwing/issues/973)).
  Waypoint and offboard position flight slow while the nose is more than 20° off the
  waypoint, as ArduPilot's quadplane does: `OFFNOSE_SPD` (15 m/s) just past `OFFNOSE_FREE`
  (20°), divided by `OFFNOSE_DIV` (3: 5 m/s) from `OFFNOSE_FULL` (160°), tail first. Uncut,
  the Cobra flipped at 11–16 m/s backward, pitching up past its lift rotors' authority
  ([#437](https://github.com/wboayue/lapwing/issues/437)). Sticks aren't cut: fly them slow
  tail first. Nor is a land's last stretch to its point; one that starts further off flies back
  first, at `LANDRET_SPD` at most
  ([below](#landing-far-from-the-point)).
- **Heading in wind:** the fin swings the nose into the wind, and the lift rotors' yaw can't
  hold it off: in the sim, 5 m/s from behind turned it around. When the heading stays more
  than `GUID_YAW_YLD_ERR` (30°) off its target without yawing toward it for `GUID_YAW_YLD_S`
  (1 s), waypoint flight yields the heading to the nose until the next waypoint. A crosswind
  takeoff then climbs as fast as into a headwind, within 1.4 s, instead of 8 s slower
  ([#431](https://github.com/wboayue/lapwing/issues/431)).

## Order

1. **Hover.** Tune the lift rotors as a copter: the copter rate and angle loops (`STAB_*`),
   with `just fly-autotune` or by hand, then altitude and position (`GUID_*`). The surfaces
   stay neutral in a hover. A CG off the lift rotors' center needs a steady pitch moment:
   give the pitch rate loop enough I to hold it (I · max integral above the trim).
   Fast uncapped copter legs overshoot on the linear position loop, which starts braking
   only `2 · v` out: keep `GUID_LAT_ACC` (1 m/s² by default) below the deceleration the airframe reaches nose up
   (fly an uncapped leg with `--record`, read the speed's fall after the stop starts), with
   margin for the tilt to come round and for the velocity I to unwind its cruise trim.
   The hover wind estimate (`GUID_WND_*`) is off until its drag coefficients are fitted:
   the steps are the tailsitter guide's
   [wind estimate](tailsitter.md#wind-estimate), flown with the pusher off.
2. **Surface directions.** Before the first plane flight, check each surface pushes the way
   the mixer expects. On the ground with no airflow they move nothing; in copter flight at
   speed they do, while the lift rotors hold attitude against them
   (`surface-probe-realflight`). A reversed one is `reversed_servos` in the backend mapping;
   a surface whose neutral sits off center is a servo trim.
3. **Plane.** Tune the wing as an airplane (`PSTAB_*`, `PGUID_*`). Set `PGUID_CRUISE` to the
   pusher thrust that holds level flight at trim airspeed, as a share of the full pusher: the
   pusher spans its whole range, whatever the lift rotors' thrust factor
   ([#448](https://github.com/wboayue/lapwing/issues/448)). Then the total energy
   control below. The roll and pitch rate and angle loops can be autotuned in plane flight
   (`just fly-plane-autotune --airframe titan-cobra` in RealFlight, `just
   fly-xplane-plane-autotune` for the X-Plane Alia, as the tailsitter guide's
   [plane autotune](tailsitter.md#plane-autotune)): fly the hold at least 25% above the
   wing's slowest airspeed, or its 10° nose-up steps bleed into a stall.
4. **Transitions.** Tune these last, from a settled hover at least `TRAN_MIN_HGT` up. Set
   `TRAN_FW_MIN_HGT` below the plane legs, with room under it for a back transition's loss
   (1.9 m at a 3.5 m/s sink on the sim quadplane): plane flight below it falls back to a
   hover where copter flight takes over.

**Worked example (Alia 250 in X-Plane, hover only, #351):** a full-size aircraft, so the
small-copter defaults don't carry over; measure first, then tune on a sim model of it.
- **Measure:** `just xplane-sweep` on the runway: the yaw sign of each diagonal (reversed
  from `quad_x`: `TableMixer::with_reversed_yaw`), the liftoff throttle (0.648), the thrust
  curve from the step after liftoff (X-Plane's electric throttle sets power, thrust goes as
  its 2/3 power: `STAB_THR_EXPO` 1.5), the motor lag (0.17 s), and each axis's response to a
  moment pulse (the effective inertias).
- **Mixer headroom:** at thrust factor 0.9 a full moment moved each motor 0.1, too little to
  follow a step; 0.8 doubles it with the hover still under the ceiling. At the default yaw
  ratio 2.5, a full yaw clipped one diagonal and nearly stopped the other, and the mixer gave
  up collective: the Alia sank 53 m at full throttle. Yaw ratio 1 stops it, at the cost of
  holding heading at a few m/s sideways ([#440](https://github.com/wboayue/lapwing/issues/440)).
- **Rate and angle:** the sim autotune on a model sized from the sweep, with the probes
  scaled to the aircraft (`StagePlan::large_copter_search`: 0.2 rad/s rate steps, 5° angle
  steps, a 30 s settle): rate P 1.52 roll, 2.57 pitch, no D; angle P 1.03. Rate I 0.2 trims
  X-Plane's nose-up pitch at level thrust. The design search scaled to it
  (`StagePlan::large_copter_design_search`) excites each axis at 0.2 rad/s, or 0.4 when the gyro
  is noisy, small enough not to clip the slow motors
  ([#1078](https://github.com/wboayue/lapwing/issues/1078)), designs rate P without D, and reaches
  the same gains. With D cancelling the 0.17 s motor lag, the design is rate P near 30 with D near 5:
  it meets the steps on the clean model. But the search after it keeps that D at its P cap
  of 3 and never settles, and gyro noise drives that D into the motor limits
  ([#572](https://github.com/wboayue/lapwing/issues/572)).
- **Confirm in X-Plane:** the same search there (`just fly-xplane-autotune --step-test`,
  13 min) lowers both rate loops on bounce-back and overshoot and takes both angle loops to
  its floor (P 1.0). Keep a lowered loop only if its step test beats the start's:
  - Pitch rate P 1.78 cut nose-up overshoot from 12% to 4% and settled in 0.8 s against 1.1 s.
  - Roll rate P 1.28 left 4 of 6 steps short of 90% where 1.52 left none, so roll keeps 1.52.
  - The angle loops end short of their steps at every P tried (roll 21–26% at 1.0–1.34,
    pitch 13–18% at 1.0–1.03), so angle P isn't what limits them; they keep 1.03
    ([#540](https://github.com/wboayue/lapwing/issues/540)).
- **Angle I against the airframe:** a held tilt drifts the Alia sideways (1–2.6 m/s within a 5°
  step), and holding a roll step then takes a moment that grows with that drift (+0.04 to
  +0.05 by the step's end), likely the wing's. The sim's multirotor model has only drag. At
  core's angle I (0.001), only the P path supplies that moment, so steps sit 0.7–1.1° short. Rate I doesn't fix
  it: at rate I equal to P the rate steps overshoot 24–33%, and angle steps still peak and
  sag. Sweep angle I on step tests (`--param STAB_ATT_RLL_I=…`) instead:
  - Roll 0.25 and pitch 0.15 end within 7% of the step with every step rising. Nose-up pitch
    steps still overshoot 6–10%, one-sided as the pitch rate steps' overshoot is.
  - Pitch at 0.25 overshoots its rate step tests (6%, #579), and at 0.5 its angle steps 25%.
  ([#576](https://github.com/wboayue/lapwing/issues/576)).
- **Yaw and heading:** the quad values limit-cycled at ±1 moment; yaw rate P 5 without I and
  heading P 0.8 step 29° with 2% overshoot.
- **Position:** core's lateral loop swayed into the tilt cap after a 5° step;
  `GUID_LAT_POS_P` 0.2 and `GUID_LAT_VEL_P` 0.4, `_I` 0.05 hold a hover through a gust and fly waypoint legs to within
  lat/lon resolution. An I this low needs a higher limit: the wind it can hold is
  `GUID_LAT_VEL_I` × `GUID_LAT_IMAX` in m/s², 0.63 at core's 12.5, and the sim's Alia stopped
  8 m downwind in an 8 m/s crosswind, which takes about 1.2. `GUID_LAT_IMAX` 100 gives it core's
  5 m/s². What holds a wind lets go as slowly: when a 12 m/s gust dies, the Alia drifts up to 12 m
  upwind before it comes back ([#1156](https://github.com/wboayue/lapwing/issues/1156)).
- **Altitude, for landing in wind:** a land's target sits at most the 1 m leash below the vehicle
  and sinks at the land speed, so the most lift it gives up is `GUID_ALT_P` × 1 m +
  `GUID_ALT_D` × 0.7 m/s. Whatever lifts more than that holds it up. In 25 m/s of wind the Alia
  carried 0.27 of its weight beyond its rotors' still-air thrust. On core's 1.5, 0.2, 2 a land
  gives up 0.30 g; it hung 23 m up, and disarmed there when the wind fell. On 3× core's (4.5, 0.6,
  6) it gives up 0.89 g and came down at 0.74 m/s in the same wind. Give a new quadplane at least
  0.85 g; the Titan Cobra's 4× gives 1.18 g
  ([#1083](https://github.com/wboayue/lapwing/issues/1083)).

**Worked example (Alia 250 plane side, on the sim, #392):** the same route for the wing: fit a
sim model to X-Plane's level flight, pulses, roll holds (`plane-probe-xplane`), and full-power
climb, then tune on the model and pin the X-Plane airframe to it.
- **Pitch I against pitch stability:** a stable wing (`Cm_α` −1.48) pushes back on any pitch
  off trim, so a small rate I can't hold an attitude: px4xplane's 0.045 left trim 2° short and
  held a 5° step at 27%. TECS's integrators hid it in waypoint flight, as slow pitch behind
  turn dips and descent overshoot. `PSTAB_PIT_I` 0.5 and `PSTAB_PIT_P` 1 rise a 5° step in
  0.85 s; the rate feedforward comes from the model (`rate_feedforward`).
- **The gate against the wing:** with a pitch loop that tracks, a transition handed over below
  the speed the wing holds level at (37.5 against 40 m/s) let TECS pull it into a stall: 296 m
  lost. `TRAN_ASPD_MIN` at `PGUID_ASPD_MIN` (40 m/s) enters within 10–14 m; a higher gate waits
  longer on the lift rotors (drag-limited, more pusher doesn't help).
- **Pitch up below the stall:** at 24° (`PGUID_PIT_UP`, px4xplane's) a sinking entry held full
  elevator and fell into a stall cycle to the ground once TECS damping or pitch P rose 1.5×.
  15° holds with twice either.
- **Roll within the ailerons:** full aileron gives about 17°/s (`Cl_p` from the roll holds);
  asking 70°/s clipped them and overshot 15%. The plane design holds a rate within 0.8 of the
  throw, about 13.6°/s here: at 15°/s X-Plane's roll design flipped between τ 0.6 and 1.4 s
  over three runs (#694). `PSTAB_RMAX_X` 12°/s and `PSTAB_TC_X` 0.7 s rise a 20° bank in
  1.46 s, with `PSTAB_RLL_I` 1.0 to hold the roll into the turn.

**Worked example (Alia 250 plane autotune in X-Plane, #537, #694):** `plane-autotune-xplane`
(Oceano, calm, `flights/alia_plane_tune.csv`) holds 6 km offshore at 300 m and trim 45 m/s,
then flies home and lands on the spawn, about 25 min a run at a steady 250 ticks/s.
- **Roll into the bank:** the X-Plane Alia rolls further in once banked, holding 0.13–0.27 of
  opposite aileron at 20°. Its roll steps held past the target until the design doubled I on
  each such pair; the sim Alia, its roll moment from yaw rate (`c_roll_r`) fitted to that
  aileron (#458), reproduces it.
- **A noisy roll rate:** X-Plane repeats the roll rate on more than half the ticks, which reads
  the equation-error fit's damping low and lets one tick of phase swing its feedforward
  2.1–3.1. Refining the roll terms against the simulated rate reads the same windows 2.8–3.2,
  and three new runs at `PSTAB_RMAX_X` 12°/s 3.13–3.15.
- **Spread over runs:** the fits read roll damping 7.3–9.3/s and a stiff, lightly damped pitch
  (7.2–7.7/s², 0.95–1.17/s), so pitch I lands on the design grid's top, 10. The pitch fits
  straddle the damping (1.0–1.1/s, with stiffness) where the design moves one P cell, 0.8 or
  1.33; one run's verify then took a step each past its limits (an overshoot of 0.07, a rise
  of 2.43τ) and doubled I and raised P to 2.21. Across P 0.8–2.21 and I 10–20 the verified
  pitch angle steps rose in 1.82–1.90 s and overshot at most 0.04, so the spread in pitch
  gains doesn't reach those steps. The airframe flies each gain's median: roll P 0.0632 I 0.64 FF 3.14,
  `PSTAB_TC_X` 0.849 s; pitch P 1.33 I 10 FF 0.94, `PSTAB_TC_Y` 0.876 s.
- **Accepted costs:** the pitch rate step bounces 0.29 and doesn't settle within the window,
  and a 20° bank rises 0.2 s slower than the hand tune's: the roll rate limit holds the
  ailerons inside their throw.
- **Laps against the hand tune:** the descent lap's banked sink peaks at 4.64 m/s (5.15 on
  the hand tune; another lap read 5.32, 0.27 m of it a 97 ms stall in X-Plane's altitude),
  and the transition lap's handoff into plane flight sinks 3.45 m/s and dips 3.8 m (2.9 m/s,
  2.5 m).

  | Loop | Hand tune: overshoot / rise / settle / final | Autotuned (confirm run) |
  |---|---|---|
  | Roll rate | 0.10 / 219 / 593 ms / 1.02 | 0.00 / 243 / 274 ms / 0.93 |
  | Pitch rate | 0.00 / — / — / 0.50 | 0.05 / 289 / — / 0.75 |
  | Roll angle | 0.15 / 1241 / 1640 ms / 1.13 | 0.09 / 1439 / 2535 ms / 1.07 |
  | Pitch angle | 0.01 / 2292 / 2515 ms / 0.98 | 0.03 / 1837 / 2071 ms / 1.01 |

**Worked example (Titan Cobra in RealFlight):**
- **Thrust curve:** its lift props go as motor command^1.83
  ([findings](../findings/vtol-thrust-curves.md)), so it flies the square-root curve
  (`STAB_THR_EXPO` 0.5), which leaves thrust going as the setpoint^0.92. Its thrusts were tuned
  on the squared curve: a setpoint *s* there is *s*⁴ on the square root at the same motor
  command, so hover thrust (`GUID_ALT_HOVER`) 0.838 flies as 0.493. The altitude gains
  (`GUID_ALT_P`, `_I`, `_D`) are 4× core's, 6, 0.8, 8: on near-quadratic props the squared curve
  made the loop answer 4× harder at hover than its gains
  ([tailsitter guide](tailsitter.md#1-hover-thrust),
  [#759](https://github.com/wboayue/lapwing/issues/759)). The motor commands quoted below are
  unchanged.
- **Hover:** nose-heavy on its lift rotors, a level hover holds front motors at 0.61 and rear
  at 0.54. At thrust factor 0.9 that trim took 0.37 of the nose-up range, and nose-up pitch
  steps clipped; 0.8 doubles each motor's travel per unit moment, so the trim takes 0.18–0.19.
  Doubling the travel doubles the rate loops' gain too: unscaled, roll limit-cycled at about
  6 Hz, so rescale the rate gains by the old travel over the new (here half) before
  autotuning. The design search (`copter-autotune-realflight --airframe titan-cobra`, at a
  steady 250 ticks/s) then sets every hover loop: rate P 0.48 roll and 0.40 pitch with D 0,
  since its fit puts the motor lag under a tick inside a 36–40 ms delay
  ([#563](https://github.com/wboayue/lapwing/issues/563)); yaw rate 1.8; angle P 7.1
  roll and 6.5 pitch. The rate I terms hold up to 0.29 of moment
  (`max_integral`), past the 0.18–0.19 pitch trim. Every loop's step test rises
  ([#538](https://github.com/wboayue/lapwing/issues/538)). The example holds the
  Cobra's roll and pitch angle steps for 1.0 s, not the 1.5 s other airframes fly: held longer,
  a step carries it sideways past 0.7 m/s, where it rolls into the drift, and roll overshoot
  reads 0.04–0.11 on the + side from run to run. At 1.0 s it reads about 0.01 on each side.
  Neither a larger roll rate I (the rate steps' overshoot rose about fivefold) nor a larger
  angle P (it rang) removes the roll-in
  ([finding](../findings/titan-cobra-hover-roll-in.md)).
- **Copter legs:** on the defaults, `GUID_LAT_ACC` 1 and `GUID_LAT_JERK` 2, an uncapped 300 m leg
  (`flights/cobra_out_back.csv`) reaches 15.3 m/s with the nose within 6° of level and stops 1.8 m
  short. Braking alone at `GUID_LAT_BRK` 1.2, with no limit on speeding up, it reached 16.7 m/s and
  stopped 2.8 m short, but pitched from 14° down to 28° up
  ([#1152](https://github.com/wboayue/lapwing/issues/1152)). At 1.5 one stop went 5.5 m past: the
  velocity I kept the pusher on until the Cobra ran 1.5 m/s over the curve, and its pitch trailed the
  setpoint by 8–10°. The linear loop overshot 15–20 m
  ([#488](https://github.com/wboayue/lapwing/issues/488)). The sim's
  model fitted to the Cobra's coast and top speed goes 4.4–4.6 m past at 1.2 and 5.9 m at
  1.5 on the 4× altitude gains, where RealFlight shows no such loss. Judge such legs only on
  runs that hold 245 ticks/s while braking: at RealFlight's 120 the shaped legs
  (`GUID_LAT_ACC` 1) overshot 16–36 m, and at 250 stopped within 1.3 m.
- **Surfaces:** ArduPilot's parameter file reverses none; the probe confirmed each axis at
  12–16 m/s. Both tail panels trim +0.2 (`SERVO2_TRIM`, `SERVO4_TRIM` 1600).
- **Plane and transitions:** with ArduPilot's airspeeds, trim pitch, and cruise throttle, and
  `TRAN_ASPD_MIN` 11 (its `ARSPD_FBW_MIN`), the first lap flew: forward in 9 s gaining
  2.6 m, the lap at 27–32 m and 13–15 m/s, back within 2.6 m. The back transition ended on
  `TRAN_VT_TIMEOUT` still at 6.7 m/s, slowed by drag only.
- **Maximum airspeed:** `PGUID_ASPD_MAX` and `PSTAB_ASPD_MAX` are 24 m/s, which it holds level on
  0.83 of the pusher, 16% under its 28.7 m/s top speed
  ([finding](../findings/titan-cobra-top-speed.md)). Asked for more than the top speed, it gives
  up height for the speed.
- **Plane autotune** (`plane-autotune-realflight --airframe titan-cobra`, Eli Field, calm,
  `flights/cobra_plane_tune.csv`; [#536](https://github.com/wboayue/lapwing/issues/536)):
  - **Trim airspeed:** at ArduPilot's `TRIM_ARSPD_CM` 12.4 m/s, 10° nose-up steps on the hold's
    fixed thrust bled to 10.0 m/s, under `ARSPD_FBW_MIN` 11, and sank back to 0.56–0.68 of the
    step. `PSTAB_ASPD_TRIM` 14, the scripts' cruise, holds them.
  - **Roll:** all damping (17.6–20.9/s) on weak ailerons (30–35 rad/s²), and a banked Cobra
    rolls further in (roll-in 6.9–8.4/s²), which a large I holds: at a small I its 30° steps
    hold 2–13% past the target ([#635](https://github.com/wboayue/lapwing/issues/635)).
    FF at damping over control (0.61) runs 8°/s rate steps 27% fast, and FF 0.48 runs them
    9% fast, so the design sets FF to end that step within 5%
    ([#640](https://github.com/wboayue/lapwing/issues/640)): 0–0.13 at the I the Cobra
    needs (2.51–5.01).
  - **Spread over runs** ([#768](https://github.com/wboayue/lapwing/issues/768)): three
    runs put roll's P and I in three cells (0.482/5.01, 0.482/2.51, 0.29/5.01), with τ
    0.234–0.445 s. Each run's own gains ended 8°/s steps 1.00–1.05 and overshot 30° steps at
    most 0.044, so the spread doesn't reach the steps. The airframe flies each gain's median:
    roll P 0.482 I 5.01 FF 0.057, `PSTAB_TC_X` 0.257 s; pitch P 0.29 I 5.01 FF 0.248,
    `PSTAB_TC_Y` 0.226 s. On two other runs (d1, d4), RealFlight's short host-slow dips
    stopped three pitch verify steps in a row, which failed the stage, so those runs gave no
    pitch gains; a design stage now runs each stopped step again, up to
    `PlaneDesignPlan::max_stalled` (10) in a row
    ([#777](https://github.com/wboayue/lapwing/issues/777)). A run without a
    `complete` line gives no gains.
  - **Pitch:** stiff (53.5–55.2/s²), lightly damped (3.1–4.4/s); I 5.01 every run,
    P 0.29–0.482 (median 0.29). The hand tune's pitch steps reached half the step. Held
    4 s, 10° nose-down steps gained 3.3–3.6 m/s and peaked 0.1–0.5 m/s under a
    `PSTAB_ASPD_MAX` of 18 m/s; a step started above trim, after a slow host stopped six in a
    row, passed it and ended the run on `AirspeedHigh`
    ([#536](https://github.com/wboayue/lapwing/issues/536),
    [#787](https://github.com/wboayue/lapwing/issues/787)). So the `--step-test` pitch
    step holds only as long as a dive takes to gain the 4 m/s between `PSTAB_ASPD_TRIM` and
    that maximum on gravity alone: 2.35 s, its peak 0.8–1.1 m/s lower. At the Cobra's 24 m/s a
    dive has room for the full 4 s: one autotune there peaked at 17.6 m/s. The table's pitch
    angle row is from 4 s steps. The design's pitch verify steps are cut the same way:
    held 4 s under 18 m/s, its nose-down steps peaked 17.46–17.66 m/s, 0.34–0.54 under the
    maximum ([#799](https://github.com/wboayue/lapwing/issues/799)).
  - **Accepted costs:** pitch rate steps overshoot 0.07 (0.03 on the #536 set, whose pitch FF
    was 0.18 against the design's 0.25), and 10° pitch steps rise 46 ms slower.
  - **Laps:** on `flights/cobra_transition_lap.csv`, roll tracking RMS falls from 8.7° to 7.2°
    and the peak bank from 49° to 47°. Peak sink in plane flight is 0.70 m/s (0.63–0.64 on the
    #536 set), far inside `PGUID_SINK_MAX` 5. Neither set's handoff dips, and both touch down
    within 0.03 m.

  | Loop: overshoot / rise / settle / final | Hand tune (12.4 m/s) | #536 set, hand roll FF 0.48 | Designed medians (#768) |
  |---|---|---|---|
  | Roll rate | 0.06 / 567 / 618 ms / 1.05 | 0.09 / 261 / 287 ms / 1.09 | 0.03 / 219 / 236 ms / 1.02 |
  | Pitch rate | 0.00 / 149 ms / — / 0.46 | 0.03 / 125 / 600 ms / 0.93 | 0.07 / 105 / 572 ms / 0.94 |
  | Roll angle | 0.14 / 657 / 2344 ms / 1.10 | 0.07 / 644 / 762 ms / 1.04 | 0.03 / 461 / 573 ms / 1.01 |
  | Pitch angle | 0.00 / — / — / 0.51 | 0.02 / 423 / 517 ms / 0.98 | 0.01 / 469 / 559 ms / 0.98 |

## Plane turns

A plane leg turns onto the next before its waypoint, at the larger of two leads, capped at
`PGUID_TURN_MAX` (ArduPilot's `WP_RADIUS`; 1000 m, its limit): the L1 distance times the
turn's angle over 90°, and the turn's own lead, its radius at `PGUID_BANK_MAX` times
tan(θ/2), sized for airspeed plus wind speed. Both stop growing at a 90° turn, so a sharper
corner leads by one turn radius and swings past the next leg instead of passing its waypoint
far wide. So the turn start follows the bank cap: a shallow bank at speed (the Alia's 20° at
50 m/s turns on about 650 m) starts its turns far out. Lower `PGUID_TURN_MAX` if corners are
cut wider than the route allows, at the cost of swinging past the next leg. 0 turns only at
the waypoint. The limit is the farthest a
commander (`WaypointFollower`, the companion) looks for the turn when it advances on the
corner's bisector: a turn started farther out could leave it never advancing.

## Plane altitude and airspeed (total energy control)

Waypoint flight holds altitude and airspeed together
([#454](https://github.com/wboayue/lapwing/issues/454)): thrust for the total energy,
pitch for its balance. Its knobs are ArduPilot's `TECS_*`, under `PGUID_`:

| Param | Field | Set it to |
|---|---|---|
| `PGUID_CLMB_MAX` | `plane.tecs.max_climb_mps` | the steady climb at full thrust and trim airspeed |
| `PGUID_SINK_MIN` | `plane.tecs.min_sink_mps` | the steady sink at least thrust (`PGUID_THR_MIN`) and trim airspeed |
| `PGUID_ASPD_MIN`, `_MAX` | `plane.tecs.min_airspeed_mps`, … | the stabilizer's `PSTAB_ASPD_MIN`, `_MAX` |
| `PGUID_TCONST` | `plane.tecs.time_constant_s` | 5 s; the Alia 3 s, for descents in turns |
| `PGUID_PTCH_DAMP`, `PGUID_THR_DAMP`, `PGUID_INTEG` | … | ArduPilot's 0.3, 0.5, 0.3 |
| `PGUID_PTCH_INTEG` | `plane.tecs.pitch_integrator_gain` | 0.2: the middle of the 0.1–0.3 that passes the sim suite on every airframe ([#505](https://github.com/wboayue/lapwing/issues/505)) |
| `PGUID_SPDWEIGHT` | `plane.tecs.speed_weight` | 1; toward 0 to hold height before speed, 2 the reverse; the Alia 0.8, against pitch hunting on airspeed |
| `PGUID_RLL2THR` | `plane.tecs.roll_compensation` | 10; more if turns lose airspeed |
| `PGUID_HDEM_TC` | `plane.tecs.height_demand_time_constant_s` | ArduPilot's `TECS_HDEM_TCONST`, 3 s; higher for gentler pitch where climbs start and end |
| `PGUID_ASPD_RT_TC` | `plane.tecs.airspeed_rate_time_constant_s` | 0.5 s; higher on a noisy airspeed, whose swings in thrust and pitch can stall the wing entering cruise ([finding](../findings/airspeed-noise-entering-cruise.md)). In still air at 1 s the sim Alia loses 3.9 m at 12 Pa RMS of noise, where at 0.5 s it falls, and its descending turn peaks at 5.251 m/s of sink, just past the sim suite's 5.25 |
| `PGUID_KE_HPF_TC` | `plane.tecs.kinetic_rate_high_pass_s` | 1 s; 0.5–2 s passes the sim suite, 3 s or more misses regained altitude in rolls ([#505](https://github.com/wboayue/lapwing/issues/505)) |

The climb and sink set where full and least thrust sit, so measure them: fly a leg at full
thrust and one at least, or read them off a fitted model (the Alia's
`alia250_energy_limits_are_the_models`, 1.8 and 3.5 m/s at 45 m/s). Symptoms:

- **Climbs stall short at full thrust:** `PGUID_CLMB_MAX` above what the aircraft makes.
- **Overshoots altitude on steps:** raise `PGUID_PTCH_DAMP`, or `PGUID_TCONST`. A large one
  that doesn't change with them is the pitch loop lagging its setpoint (`PSTAB_*`): on the sim
  Alia a 30 m descent overshoots 20 m while pitch trails by several degrees.
- **Slow below `PGUID_ASPD_MIN` with full thrust:** underspeed has latched (below 0.9 of it);
  it clears back at `PGUID_ASPD_MIN`.
- **Sinks past `PGUID_SINK_MAX` on a descending leg:** look for a turn. Banked at the
  `PGUID_BANK_MAX` cap the wing's lift points less up (7% at 21°), and a descent flown
  through the turn sinks past the limit before total energy control pitches back up. Lower
  `PGUID_TCONST` to answer sooner; if pitch sits below its setpoint through the turn, raise
  the pitch rate I (`PSTAB_PIT_I`) too. On `flights/alia_descent_lap.csv`, which turns 151°
  into its 100 m descent, the X-Plane Alia peaked at 5.65 m/s on 5 s and pitch I 0.5, and
  5.14–5.24 m/s on 3 s and pitch I 1; either alone left it at 5.40–5.44. The cost is the
  forward transition's handoff, which sinks faster: 3.2 m/s against 2.1
  ([#547](https://github.com/wboayue/lapwing/issues/547)). The autotuned pitch I 10
  peaks at 4.64 m/s ([#694](https://github.com/wboayue/lapwing/issues/694)).
- **Pitch hunts every 2–2.5 s at a steady speed:** total energy control and the pitch loop
  ring on the simulator's own airspeed motion, with pitch following the airspeed's rate. Lower
  `PGUID_SPDWEIGHT`, so pitch chases airspeed less and thrust takes more of it; it costs a
  turning descent some sink, so check `PGUID_SINK_MAX` there. On 0.8 against 1, the X-Plane
  Alia's transition lap tracked pitch within 0.46–0.49° RMS against 0.55–0.56°, peaked at
  3.04–3.05 m/s of sink against 3.36, and dipped 3.5–3.6 m at the handoff against 3.9–4.0.
  Its 45 m/s leg moved 0.97–1.05° peak to peak, just below the 1.06–1.31° of three laps on 1;
  the 0.01–0.09° gap is smaller than those laps' own 0.25° spread, so it doesn't separate. The descent lap sank 4.74 m/s against 4.62. On 0.7 the
  sim Alia's turning descent sinks past the limit. A harder airspeed-rate filter
  (`PGUID_ASPD_RT_TC` 1) changed nothing in X-Plane
  ([#582](https://github.com/wboayue/lapwing/issues/582)).
- **Forward transition times out short of `TRAN_ASPD_MIN`:** the plane guidance already
  pitches for airspeed at the transition's limits (3°, 8° on the ramp), so what's left is
  thrust and time: raise `TRAN_PSH_SLEW`, or `TRAN_TIMEOUT`. The sim Alia reaches its
  40 m/s gate at 36 s of its 45 s timeout.
- **Dives entering plane flight:** the forward transition hands over below the speed the wing
  holds level at, so it trades height for speed: the sim Alia hands over at 37.5 m/s against
  its 40 and loses 41 m. Raise `TRAN_ASPD_MIN` toward `PGUID_ASPD_MIN`.

## Transition knobs

| Param | What it does | Raise it when | Lower it when |
|---|---|---|---|
| `TRAN_ASPD_MIN` | Airspeed that starts the lift ramp; half of it is the most a land disarms in ([below](#landing-in-wind)) | The wing sinks as the ramp begins | It waits long on the lift rotors |
| `TRAN_ASPD_HOLD` | Seconds a land goes on by the last airspeed once readings stop ([below](#landing-in-wind)); keep it well under `FS_TD_HOLD` | A landed quadplane stays armed on a sensor with longer gaps | A sensor that dies as the wind rises lets a land read as down |
| `TRAN_FW_RAMP` | Seconds the lift rotors take to hand over | The handover sinks or pitches | It's slow and the wing is clearly flying |
| `TRAN_FW_THR` | Most pusher thrust going forward | It times out short of `TRAN_ASPD_MIN` | It overspeeds or balloons |
| `TRAN_PSH_SLEW` | Fastest the pusher's thrust rises | The wait is long | The pitch jerks as the pusher spins up |
| `TRAN_TIMEOUT` | Longest wait on airspeed before it reverts | A slow pusher needs longer | |
| `TRAN_VT_RAMP` | Seconds the lift rotors take the lift back | | It sinks as the wing slows |
| `TRAN_VT_SPD` | Forward speed that ends the back transition | | The copter takes over still fast |
| `TRAN_VT_TIMEOUT` | Longest back transition | Drag slows it slowly | |
| `TRAN_VT_DEC` | Deceleration the back transition pitches up to hold | It ends on `TRAN_VT_TIMEOUT` still fast | The wing balloons as the nose comes up |
| `TRAN_VT_DEC_I` | How fast that pitch-up grows (0: off) | It reaches its pitch late | The pitch overshoots and the climb surges |
| `TRAN_VT_PIT_MAX` | Most nose-up it slows with (17°) | It ends on `TRAN_VT_TIMEOUT` still fast | The nose swings past it as the wing stalls; give `TRAN_VT_TIMEOUT` the longer slowdown |
| `TRAN_CANCEL_SPD` | Airspeed from which a forward transition given up slows down through the back transition first (0: never) | It takes long to reach copter flight when slow anyway | Copter flight tilts it far nose up to stop |
| `TRAN_FW_EASE` | Seconds plane flight takes to bring its pitch in as the wing takes over (1; 0: at once) | The nose swings as the wing takes over | A descending leg sinks past `PGUID_SINK_MAX`: the sim's Alia did from 1.5 s |
| `TRAN_FW_HOLD` | Seconds plane flight holds the transition's height before it flies a waypoint's (0: none) | Descents sink too fast as large lift rotors run down | Descents start late |
| `TRAN_ROLL_MAX` | Bank that cuts a transition short | Gusts end transitions | |
| `TRAN_HANDOFF` | Seconds the pusher thrust blends at the handoff to plane | Thrust steps at the handoff | |
| `TRAN_FW_PIT_MAX` | Most pitch waiting on airspeed; twice it plus 2° on the ramp | The wing can't hold altitude or airspeed on the wait | The pitch swings as the lift hands over |

Going forward the pusher flies the plane guidance's thrust for the command, up to
`TRAN_FW_THR`. On a waypoint that is the airspeed loop; on sticks it is the throttle stick,
so push the throttle up to transition. Pitch is the plane guidance's, held to ArduPilot's
transition limits (0 below 3 m/s of ground speed, ±`TRAN_FW_PIT_MAX` (3°) waiting, ±8° on
the ramp). On a
waypoint it flies toward the altitude the transition holds, not the waypoint's: the wing
enters plane flight level and loaded, and a climb or descent starts there (#491).

Without a valid airspeed the lift ramp never starts, and the transition times out to copter.

Going back the pusher stops and the nose comes up while it slows less than `TRAN_VT_DEC`
(PX4's `VT_B_DEC_MSS`, 2 m/s², and `VT_B_DEC_I`, 0.1), from the pitch it arrives at to at most `TRAN_VT_PIT_MAX`. A clean wing barely
slows on drag alone: at pitch 0 the X-Plane Alia reached its 28 s `TRAN_VT_TIMEOUT` at
31 m/s, and the hover braking from there pitched it to 57° and sank 11 m (#496). With the
pitch-up it ends on speed after 22 s from 45 m/s, climbing 9 m, and hands over at 5 m/s.

A large wing can stall on the way: at 17° the X-Plane Alia's nose swung on up to 40–49°, past what
full elevator holds. At `TRAN_VT_PIT_MAX` 9° the sim's Alia, fitted to those flights, peaks at 11°
against 46°. It slows more gently, over 25 s and 590 m from 45 m/s instead of 15 s and 350 m, so its
`TRAN_VT_TIMEOUT` is 45 s ([#1152](https://github.com/wboayue/lapwing/issues/1152)).

Its copter legs speed up and brake at `GUID_LAT_ACC` 1 m/s² and `GUID_LAT_JERK` 2 m/s³, every
quadplane's defaults: the wing catches the air as the vehicle tilts.

## Landing far from the point

Told to land in cruise, or landing after a lost link there, a quadplane is carried past the point by
its back transition: the sim Alia's by up to 910 m from 50 m/s in calm air. It flies back at the
height it is at, then descends
([#1087](https://github.com/wboayue/lapwing/issues/1087)). So does one told to land over the point
but still fast, in the forward transition.

It doesn't climb first: told to land low and far off, it flies the whole way at that height, so
rising ground and obstacles on the way are the operator's to clear.

| Param | What it does | Raise it when | Lower it when |
|---|---|---|---|
| `LANDRET_SPD` | Fastest it flies back (5 m/s, at least 1; `OFFNOSE_*` still cuts it tail first), and how far off counts as far: past `LANDRET_SPD / GUID_LAT_POS_P` | Coming down soon matters more, and it flies back level at this speed | It pitches up or sinks on the way back |
| `LANDRET_TIME` | Seconds it may take on top of twice the way at `LANDRET_SPD` (30); then it lands where it is | It gives up short in wind it was still beating | It hangs on in wind it can't beat, and the battery is short |

## Landing in wind

On the lift rotors, the wing still lifts in enough wind: in rising air it can hold the quadplane
level in the air with the rotors easing it down, which looks like the ground. So while the
airspeed is at or above half of `TRAN_ASPD_MIN`, a land doesn't read as down
([#1068](https://github.com/wboayue/lapwing/issues/1068)). Landed in a steady wind above that, the
quadplane **stays armed, its lift rotors live**, until the wind drops below it (it disarms 1 s
later) or someone disarms it:

| Airframe | `TRAN_ASPD_MIN` | A land disarms below |
|---|---|---|
| Titan Cobra | 11 m/s | 5.5 m/s |
| Alia 250 | 40 m/s | 20 m/s |
| Core's default | 9 m/s | 4.5 m/s |

- **At rest there:** once the land's collective has been exactly 0 for `GUID_GND_DOWN_S` (1 s) with
  the vehicle still, guidance asks for level at the present heading and marks the setpoint idle, so
  nothing winds up, though it still reads the vehicle in the air. Flying its land on instead,
  X-Plane's Alia reared up on its gear in 23 m/s of wind, 10 times past 8° of pitch in 160 s and
  17–19° at the highest. The rest needs the collective to reach 0: a `GUID_THR_MIN` above 0, or
  altitude gains too weak for the wind (**Altitude, for landing in wind**, above), keep it from
  starting, and the vehicle can rear.
- **Only a land comes down.** A waypoint at the ground's height hovers `GUID_GND_CLR` (0.5 m) over
  it ([#1104](https://github.com/wboayue/lapwing/issues/1104)); on the sim's quadplanes a hover
  there in 6 m/s of wind touched the ground in 3 of 16 flights, at 0.2 m/s at most. A touch climbs
  off, by `GUID_GND_RAISE` (2 m) in all. End a flight with a land.
- **To disarm it in the wind:** once you see it standing on the ground, QGC's **Emergency Stop**
  (it reads the vehicle in the air, so it offers that in place of Disarm), or with no ground
  station `just fc-diag disarm --force drop` or
  `curl -X POST 'http://127.0.0.1:14580/disarm?force=drop'`. All three stop the motors wherever the
  vehicle is: in the air it falls.
- **Without an airspeed** (no sensor, or one that stopped reading), a land asks the ground by
  pushes, in any wind ([below](#the-ground-check)). The last airspeed stands in through gaps up to
  `TRAN_ASPD_HOLD` (0.25 s, at most 1 s), so a sensor with short gaps lands as a working one. Each
  longer gap starts the pushes over as it ends, so if they keep coming the vehicle may stay armed
  after landing until the readings recover or stop for good, or someone disarms it.
- **A sensor frozen at cruise airspeed** still reads as a wind, so the vehicle stays armed after any
  land, in calm too.
- **A sensor stuck at 0** defeats the check, and the land can disarm in the air
  ([#1081](https://github.com/wboayue/lapwing/issues/1081)): check the airspeed against the
  wind or a fan before a flight.
- Raising `TRAN_ASPD_MIN` raises the limit with it. Above the least airspeed the wing flies at, a
  land can disarm in the air again: on the sim the limit held at 0.6 of `TRAN_ASPD_MIN` and
  failed at 0.8.

### The ground check

Without an airspeed, a quadplane that stopped sinking may stand on the ground, or hang in rising air
on its wing with its lift rotors stopped. So on a land it asks: still for `GNDCHK_STILL_S`, it adds
`GNDCHK_PUSH` of its hover thrust for `GNDCHK_PUSH_S`. In the air that lifts it; on the ground it
doesn't. After two pushes in a row that don't move it, the land reads as down, and it disarms 1 s
later ([#1098](https://github.com/wboayue/lapwing/issues/1098)).

**What you see:** on the ground the lift rotors spin up twice for 0.3 s, 0.8 s apart, and the
vehicle disarms about 2.6 s after touchdown. Keep clear until then. With its position lost too, it
doesn't know its speed across, and each push lasts `GNDCHK_LOST_S`: it disarms after about 2.9 s
([#1123](https://github.com/wboayue/lapwing/issues/1123)).

| Param | What it does | Raise it when | Lower it when |
|---|---|---|---|
| `GNDCHK_PUSH` | Thrust of a push, as a share of hover thrust (0.3) | It disarms in the air, with the thrust curve and hover thrust right | It hops on the ground in gusts (up to 1.1 m in the sim's turbulence) |
| `GNDCHK_PUSH_S` | How long a push lasts, s (0.3) | Pushes in the air barely move it, with lift rotors lagging up to 0.2 s; slower ones aren't covered at any setting tried. Raise `GNDCHK_LOST_S` at least to it too: the most a push may change the climb rate grows with this param alone, and at 0.6 with `GNDCHK_LOST_S` left at 0.45, 10 of 480 lands with the position lost disarm in the air at 0.3 s of lag (none with both at 0.6) | A push in rising air throws it too high |
| `GNDCHK_LOST_S` | How long a push lasts once the position is lost, s (0.45) | Lift rotors lag more than 0.3 s: 0.6 held up to 0.5 s | It hops, or stays armed, on the ground in gusts |
| `GNDCHK_STILL_S` | How long it is still before each push, s (0.5) | It still bounces on its gear as a push starts | It must disarm sooner |
| `GNDCHK_RESP` | Most a push may change its climb rate on the ground, as a share of what it would in free air (0.1) | It stays armed on soft landing gear | The lift rotors answer slowly |

**Before you rely on it**, check what it assumes. Counts are of the sim `quadplane`'s 96 worst lands
(8–12 m/s of headwind, 1–1.5 m/s of updraft):

- **It can disarm in the air** when a push does too little in free air: lift rotors with 0.3 s of
  lag (3 of 96; at `GNDCHK_PUSH_S` 0.4 still 7 of 2,021 in a wider sweep, up to 4.9 m up), or a
  thrust curve left linear (`STAB_THR_EXPO` 1) on props whose thrust grows with the square of the
  command (3 of 96). A `GUID_ALT_HOVER` at half the true hover thrust does too, rarely (2 of 2,021).
  **Lift rotors slower than 0.2 s aren't covered:** give such a quadplane an airspeed sensor. Up to
  0.2 s none did, though single pushes there do read as ground.
- **With the position lost it can disarm in the air** on lift rotors lagging more than 0.3 s: 4 and
  15 of 480 lands at 0.4 s, over two sets of seeds, and 97 of 480 at 0.5 s, in 6–12 m/s of headwind
  and 1–1.5 m/s of updraft (none up to 0.3 s).
- **Two errors together disarm it in the air well under that lag**, position known or lost, so get
  the thrust curve and the hover thrust right first. Of 480 of the same lands:

  | Wrong | Lift rotors' lag | Position known | Position lost |
  |---|---|---|---|
  | Thrust curve left linear | 0.05 s | 3 | 0 |
  | Thrust curve left linear | 0.1 s | 29 | 18 |
  | Thrust curve left linear | 0.15 s | 44 | 155 |
  | Thrust curve left linear | 0.2 s | 41 | 221 |
  | `GUID_ALT_HOVER` at half the true thrust | 0.17 s | – | 0 |
  | `GUID_ALT_HOVER` at half the true thrust | 0.2 s | 32 | 16 |

  Raising `GNDCHK_LOST_S` to 0.6 helps but doesn't cure it: with the curve left linear at 0.17 s of
  lag, 16 of 480 disarm in the air against 201.
  A heavy airframe has more room: the sim's `alia250` (0.17 s of lag, its thrust curve 1.5 undoing
  thrust that goes as command^⅔) needs about 35 m/s of headwind before rising air can hold it up. In
  20–35 m/s and 1–4 m/s of updraft none of 480 lost lands disarms in the air, on that curve or a
  linear one, and 0.6 only leaves more armed on the ground (29 on the linear curve, against none).
  That barely tests the pushes in the air: without the check none does either, and at most 3 pushes
  in those 480 came in the air. In 40–50 m/s and 2–6 m/s of updraft the air does hold it up, and of
  the 160 lost lands that arm, on its own curve and on a linear one:

  | | Disarm in the air | Stay armed on the ground |
  |---|---|---|
  | Without the check | 44, 47 | 0, 0 |
  | `GNDCHK_LOST_S` 0.45 | 0, 0 | 38, 77 |
  | `GNDCHK_LOST_S` 0.6 | 0, 0 | 57, 76 |

  Many that stay armed hop past 0.1 m, up to 1.1 m at 0.45. Another 20, in 50 m/s with 6 m/s up,
  are lifted by the wind before they arm.
- **It can take long to disarm**: with 0.2 s of rotor lag, 22.6 s after touchdown at most on level
  ground (0.3 s: 35 s). With the position lost, 39 s in level wind of 8–12 m/s, since the
  climb rate drifts without GNSS, and 72 s for an `alia250` that loses its position in cruise (26 s
  by the median).
- **It can stay armed on the ground**, its lift rotors pushing every 0.8 s until someone disarms it,
  when the vehicle bounces or carries too little of its weight: on landing gear that sinks more than
  about 6 cm under it standing still (2 Hz), or 4 cm (2.5 Hz) if it bounces for long; and with a
  `GUID_THR_MIN` of half the hover thrust or more. Lightly loaded (0.7 of the weight
  `GUID_ALT_HOVER` was set for) it did in 4 of 24 lands, all in 12 m/s of wind. So it can in rising
  air, whose lift the wing keeps on the ground (130 of 480 lands; 120 with the position lost), and in
  turbulence (58 of 540; 67 lost).
- **Its program should hand `Guidance::wing_may_carry` to the failsafes.** Without it they don't wait
  for the check's answer: what stops a disarm in rising air is only that each push moves the vehicle
  within the 1 s `FS_TD_HOLD`, so a longer `GNDCHK_STILL_S` or a shorter hold loses it.

## Forward thrust

On a waypoint or land, copter flight holds nose-down pitch to `FWD_PIT_LIM` and gives the
pusher `FWD_THR_GAIN · tan(pitch)` the hover asked for, as ArduPilot's `Q_FWD_THR_GAIN` and
`Q_FWD_PIT_LIM`. Piloted sticks keep their tilt. It's off until `FWD_THR_GAIN` is set.

| Param | What it does | Raise it when | Lower it when |
|---|---|---|---|
| `FWD_THR_GAIN` | Pusher thrust per tan of the hover's nose-down pitch (0: off) | It can't hold position or fly upwind in wind | Copter legs overspeed and balloon |
| `FWD_PIT_LIM` | Most nose-down pitch with forward thrust on | | It sinks at speed on copter legs |

Start `FWD_THR_GAIN` at the weight over the pusher's most thrust (ArduPilot's rule), then raise
it until it holds in the strongest wind it must fly in. Under the 27° waypoint tilt cap the
pusher reaches only `FWD_THR_GAIN · tan 27°`, so the rule alone can leave it short.

**Worked example (sim quadplane):** the rule gives 0.83 (4.5 kg, pusher 1.2× weight); at 0.75
it holds in an 11 m/s headwind but flies upwind at 0.6 m/s instead of 5. 1.8 (0.9 of
ArduPilot's default 2) gets there but balloons 16 m on an uncapped 100 m leg. 1.08 flies the
11 m/s leg at 5 m/s and balloons 4 m at most
([#427](https://github.com/wboayue/lapwing/issues/427)).

**Worked example (Titan Cobra in RealFlight):** on an uncapped 100 m copter leg ahead, gain 0
pitched 31–33° nose down at 19 m/s, lost 3.5–4.7 m and ballooned 6 m braking; gain 1.08 held
the nose within 7°, lost 0.5 m and ballooned 1.2–1.4 m, at 13 m/s (two runs each,
[#433](https://github.com/wboayue/lapwing/issues/433)). PX4's limit is 20 m
(`VT_QC_T_ALT_LOSS`).
