# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `commanders::LiftoffGuard` and `LiftoffGuardConfig` (#985): read a copter liftoff that tips over,
  with params `FS_TKO_CHECK`, `FS_TKO_ANGLE`, `FS_TKO_LEAN`, `FS_TKO_TIME`, and `FS_TKO_ALT`;
  `CrashDisarm::with_liftoff_guard`, `liftoff_config`, and `set_liftoff_config`.
- `CrashCheckConfig::max_arm_lean_rad` (#993, param `FS_ARM_LEAN`, 30°; a struct literal adds it),
  `ArmBlocker::Leaning`, `CrashDisarm::arm_blockers` over an `EstimatorFailsafe` (its blockers and
  the lean; report these instead of the failsafe's own), and `CrashDisarm::leans_too_far_to_arm`.
- `EstimatorFailsafe::set_landed` (#1066): takes a copter's ground reading
  (`flight_loop.guidance().landed()`) before each tick, as `FailsafeCommander::set_landed` does.
  `CrashDisarm::update` hands it to both; an application without it calls both itself.
- `Guidance::wing_may_carry` (#1068): whether a VTOL's wing, not the ground, may be what holds it
  up; `false` unless implemented. `FailsafeCommander::set_wing_may_carry` and
  `EstimatorFailsafe::set_wing_may_carry` take it before each tick; an application that flies a
  wing without `CrashDisarm::update` calls both, or its lands still disarm in the air.
- `tuning::autotune::LARGE_COPTER_IDENTIFY` (#1078): the excitation for a full-size multirotor's
  design search, 0.2 rad/s, going on to 0.4 rad/s when the window reads noisy or loses the lag.
- `guidance::vtol::LandReturnConfig` (#1087): how a quadplane's land that starts far from its point
  flies back to it, with params `LANDRET_SPD` (5 m/s) and `LANDRET_TIME` (30 s).
- `guidance::vtol::GroundCheckConfig` (#1098): the pushes a quadplane landing without an airspeed
  tells the ground by, with params `GNDCHK_PUSH` (0.3 of hover thrust), `GNDCHK_PUSH_S` (0.3 s),
  `GNDCHK_LOST_S` (0.45 s, for `GNDCHK_PUSH_S` with the speed across unknown, #1123),
  `GNDCHK_STILL_S` (0.5 s), and `GNDCHK_RESP` (0.1).
- `Guidance::touched_down` (#1125): whether a land has come to stand on the ground by guidance's own
  check; `None` unless implemented. `FailsafeCommander::set_touched_down` and
  `EstimatorFailsafe::set_touched_down` take it before each tick; a copter's application without
  `CrashDisarm::update` calls both, or its lands still end on the climb rate alone.
- `guidance::copter::LandPushConfig` (#1125, `CopterGuidanceConfig::land_push`; a struct literal adds
  it): the pushes a copter's land tells the ground by, with params `GUID_PUSH` (0.3 of hover thrust),
  `GUID_PUSH_S` (0.3 s), `GUID_PUSH_STILL` (0.5 s), `GUID_PUSH_RESP` (0.2), `GUID_PUSH_THR` (0.6 of
  hover thrust), `GUID_PUSH_SPD` (1 m/s), `GUID_PUSH_ACC` (1 m/s²), and `GUID_PUSH_FLT` (0.16 s).
- `LiftTransitionConfig::back_pitch_max_rad` (`TRAN_VT_PIT_MAX`, 17°), `cancel_speed_mps`
  (`TRAN_CANCEL_SPD`, 0: off), `plane_pitch_ease_s` (`TRAN_FW_EASE`, 1 s),
  and `plane_hold_s` (`TRAN_FW_HOLD`, 0: off) (#1152; a struct literal
  adds them): the most nose-up a quadplane's back transition slows with, the airspeed from which a
  forward transition given up slows down through it first, how long plane flight takes to bring its
  pitch in, and how long plane flight holds the
  transition's height before it flies a waypoint's.
- `guidance::vtol::Transition::fall_back` (#1121): gives up plane flight, or the forward
  transition to it, straight to copter flight, for a `ModeRefusal` the caller names.

### Changed

- **Breaking (behavior):** a quadplane's copter legs speed up and brake at 1 m/s² with 2 m/s³ of jerk
  (`QuadPlaneGuidanceConfig::default()`'s `GUID_LAT_ACC`, from 0, and `GUID_LAT_JERK`, from 5; #1152),
  so its `GUID_LAT_BRK` no longer acts. Set them back to fly legs as before.
- **Breaking (behavior):** a quadplane's back transition starts from the pitch flown, not level, and
  copter flight after it, or after a forward transition given up, starts its
  lateral loop over (#1152).
- **Breaking (behavior):** as a quadplane's wing takes over, plane flight brings its pitch in from the
  pitch flown over 1 s (`TRAN_FW_EASE`; 0 asks for it at once, as before) (#1152).
- **Breaking (behavior):** a copter's land pushes up twice, with 0.3 of hover thrust for 0.3 s, once it
  flies little thrust without falling, and disarms when neither push moves it (#1125, #1079, #937).
  It disarms about 1.9 s after touchdown, where a climb rate near zero for `FS_TD_HOLD` took 1.0 s, but
  no longer waits for tens of seconds on a climb rate that reads wrong, nor disarms in the air on a
  gentle descent or a short hold. `FS_TD_SPD` and `FS_TD_HOLD` now set only when a copter is at rest on
  the ground. Motors that lag 0.15 s or more need a longer `GUID_PUSH_S`. A copter with
  a thrust floor (`GUID_THR_MIN`) of 0.6 of hover thrust or more doesn't push, and lands as before.
- **Breaking:** `CrashDisarm::update` takes guidance's `touched_down` after `landed` (#1125): pass
  `flight_loop.guidance().touched_down()`.
- **Breaking (behavior):** `CrashDisarm` refuses to arm a copter leaning more than 30° from level,
  or whose attitude is unreadable (#993), and holds it disarmed until the request has stayed
  dropped for `FS_CRASH_QUIET`. One disarmed in the air still arms again at any
  lean: the lean is judged from about 0.5 s after a disarm, and not while the copter falls. Set
  `FS_ARM_LEAN` to 180 for an airframe that rests nose up or a copter flown in `View::tailsitter`.
- **Breaking (behavior):** a tailsitter's forward transition that dives falls back to copter flight
  (#1121), reporting `ModeRefusal::AltitudeLoss`: past 15 m (`TransitionConfig::altitude_loss_limit_m`,
  param `TRAN_ALT_LOSS`; 0 turns it off) below where it began, counting the height it takes to
  stop the sink at `altitude_loss_decel_mps2` (`TRAN_ALT_DEC`, 3 m/s²), until 5 s after it
  completes. It used to dive until the airspeed gate, the roll limit, or the timeout ended it.
- **Breaking (behavior):** a waypoint at the ground no longer lands (#1104): end a flight with a
  land. Waypoint flight holds one up to 1 m under the known ground, or less than 0.5 m over it,
  0.5 m over it (`GroundConfig::waypoint_clearance_m`, param `GUID_GND_CLR`), and a leg to it comes
  down along a 1:10 slope. A vehicle that touches the ground by accident there climbs off, once it has
  rested there 1 s after a hard touch, or up to 11 s after a gentle one, and hovers 0.5 m over where
  it touched, as its height reads, by 2 m in all until it lands
  (`GroundConfig::max_ground_raise_m`, param `GUID_GND_RAISE`; 0 idles it instead); only a land
  brings it down to stay. One on the ground lifts off only for a waypoint a quarter of the leash above both where it landed and where
  it reads, so a height drifting low no longer lifts it off.
- **Breaking:** `GroundConfig::landing_radius_m`, `DEFAULT_LANDING_RADIUS_M`, and param
  `GUID_GND_RAD` are gone (#1104). A board's saved `GUID_GND_RAD` is ignored and goes at the next
  save.
- **Breaking (behavior):** `CrashDisarm` also disarms a copter that tips while lifting off (#985):
  within 0.5 m of where it stood, more than 30° off its attitude setpoint, leaning past 15°,
  and not coming back, for 0.1 s. It reads `crashed` and holds disarmed as after a crash.
  `FS_TKO_CHECK` at 0 turns it off; turn it off for a copter flown in `View::tailsitter`, as
  the crash check.
- **Breaking (behavior):** copter guidance no longer goes on reading a vehicle in the air as landed
  and idling its motors (#1067, #718). A vehicle read as landed that sinks faster than
  `GroundConfig::airborne_sink_mps` (param `GUID_GND_EXIT_V`, 0.5 m/s) for `airborne_sink_s`
  (`GUID_GND_EXIT_T`, 0.1 s) flies again, and a VTOL whose wing hands it to its rotors isn't
  read as landed for its height (a quadplane standing still near its last ground's height, with little airspeed, is). A vehicle armed again, or landed, more than `airborne_height_m`
  above where it first armed reads landed there and idles, where altitude hold held it at hover
  thrust. Armed in the air, one now idles until its sink shows it flies.
- **Breaking (behavior):** autotune no longer trusts a quiet window's least squares on an axis with
  a motor lag over 10 ms (#1055, #1061): from about 0.0003 rad/s of gyro noise it excites the axis
  to 8 s and takes the integrated fit. A little gyro noise used to make it read the lag as delay,
  and tune rate P at a fraction of a quiet gyro's or fail the stage. Tunes on such airframes come
  out faster, with less gain margin, and on a board each fit takes about 21 s longer (computed, not
  timed), about 84 s over a run's four, refits aside. An axis with too little authority for its
  motor lag can still end slow or fail, as with no noise (#1084, under Fixed).
- **Breaking:** `CrashDisarm::update` takes `wing_may_carry`
  (`flight_loop.guidance().wing_may_carry()`) after `landed` (#1068).
- **Breaking:** `LiftTransitionConfig` has another field, `airspeed_hold_s` (param
  `TRAN_ASPD_HOLD`, 0.25 s, at most 1; #1068): how long quadplane guidance goes on by the last
  airspeed in judging whether the wing may carry the vehicle, once readings stop.
- **Breaking:** `ModeRefusal` has another variant, `AltitudeLoss`, and `TransitionConfig` two more
  fields, `altitude_loss_limit_m` and `altitude_loss_decel_mps2` (#1121).
- **Breaking:** `GroundConfig` has two more fields, `airborne_sink_mps` and `airborne_sink_s`.
- **Breaking:** `QuadPlaneGuidanceConfig` has two more fields, `land_return` (#1087) and
  `ground_check` (#1098).

### Fixed

- **Breaking (behavior):** a tailsitter's forward transition no longer gives up on a tiny lean when
  a gust drops the nose to level (#1111). With the wing within 5° of horizontal and the vehicle
  right side up, neither transition is cut short for `TransitionConfig::roll_limit_rad`
  (`TRAN_ROLL_MAX`); a limit under 5° applies from its own angle.
- **Breaking (behavior):** the large-copter design search no longer ends `Saturated` in its roll
  angle stage under a little gyro noise, from 0.0003 rad/s (#1078). `DesignPlan::large_copter`
  excites each axis at 0.2 rad/s, 0.4 extended, in place of 0.7 and 1.4, and
  `LARGE_COPTER_RATE_STEP` filters at 10 Hz in place of 40, so 0.005 rad/s of noise lowers P by
  at most 21%, not 30%; the filter reaches `StagePlan::large_copter_search` and
  `large_copter_step_test` too. From about 0.01 rad/s the design search completes but tunes P low.
- **Breaking (behavior):** a quadplane told to land in cruise, or landing after its link is lost
  there, flies back to the point at no more than `LANDRET_SPD` before it descends (#1087). Its back
  transition carries it hundreds of meters past, and it flew back tail first with no speed limit:
  the sim's Alia flipped, and X-Plane's reached 35 m/s and lost 138 m. The way back takes about
  2.5 min from 50 m/s in calm air. It lands where it is if it can't get back in twice the way's time
  and `LANDRET_TIME`, or meets the ground. `Guidance::wing_may_carry` is `true` on the way: an
  application that doesn't hand it to its failsafes disarms every such land in the air (56 of 56 on
  the sim's Alia, 42 before), as does a `TouchdownDetector` used alone.
- **Breaking (behavior):** a copter whose land starts on the ground disarms (#1066), once it has
  rested there for the touchdown hold (`FS_TD_HOLD`, 1 s) by guidance's ground reading: a land the
  link asks for, and the estimator failsafe's on a lost position. It stayed armed for good, waiting
  for a descent. The link failsafe's land does too, so `FS_GND_DISARM` bounds only its hold: a
  copter on the ground disarms 1 s after `FS_LAND_AFTER` starts the land, though `FS_GND_DISARM` is
  longer, and one whose link drops during a land there doesn't wait for `FS_GND_DISARM`. A vehicle
  with a wing stays armed (#1069).
- **Breaking (behavior):** a VTOL's land no longer disarms, or idles its lift rotors, in the air
  when its wing stops the descent: in rising air, or in the back transition (#1068). Landed in a
  wind it can't tell from flight, it rests: level and idle once its collective has been 0 and it
  still for guidance's touchdown hold (`GUID_GND_DOWN_S`, 1 s), instead of winding its
  loops up until it rears on its gear. In rising air it can rest in flight, for as long as the
  wing holds it still (8.1 s at most on the sim, against 23.8 s of idling before, and with no
  disarm in the air). Two costs: a quadplane landed in a wind at or above half its `TRAN_ASPD_MIN`
  stays armed until the wind drops or it is disarmed; and one landed in such a wind on a waypoint,
  not with a land, may never idle, and its loops wind up (#1090). On a small quadplane that is an
  ordinary breeze: from 4.5 m/s on core's default, and from 5.5 m/s on the Titan Cobra (its limit,
  not flown). Use a land there.
- **Breaking (behavior):** a quadplane without an airspeed no longer disarms in the air when rising
  air stops its land (#1098). On a land it pushes up with its lift rotors, 0.3 of hover thrust for
  0.3 s, and disarms only once two pushes in a row haven't moved it: **on the ground the lift rotors
  spin up twice**, and it disarms about 2.6 s after touchdown, where it took 1; in strong gusts it
  can hop first. One whose airspeed reading stopped after it flew on its wing now disarms so too,
  where it stayed armed. An application that doesn't hand `Guidance::wing_may_carry` to its
  failsafes disarms at their 1 s hold without waiting for the pushes' answer (none of 560 in the air
  on the sim, 35 before). Read the limits (`docs/tuning/quadplane.md`, The ground check) before
  flying it on soft landing gear, slow lift rotors, or a `hover_thrust` far off.
- **Breaking (behavior):** a quadplane that loses its position and has no airspeed disarms by itself
  once it has landed (#1123), about 2.9 s after touchdown, up to 39 s in wind, and up to
  72 s for the sim's Alia after losing it in cruise; it stayed armed for good. While its speed
  across is unknown its pushes last `GNDCHK_LOST_S`. In rising air it can disarm in the air with
  lift rotors that lag more than 0.3 s, and from 0.1 s with a thrust curve left linear or 0.2 s
  with a `hover_thrust` at half the true one.
- **Breaking (behavior):** the copter design search tunes an axis too weak for its motor lag, where
  it ended slow or failed `NotSettled` (#1084). From a design whose rate P is above
  `SearchPlan::max` (3), D falls with P instead of staying at the design's. The sim Quail X4 now
  meets the step spec at twice its roll and pitch inertia. With 5 ms of delay or more, or at more
  than 2.2 times the inertia, it can still end slow, reported `Tuned`. Other tunes are unchanged,
  but for the next entry's.
- **Breaking (behavior):** the copter design search also speeds up an axis moderately weak for its
  motor lag, where it ended slow and reported `Tuned` (#1100). When clipping, not overshoot, stops
  rate P below its design, and the result still rises in over half its step's window, it searches
  once more with D falling with P, and keeps that result if it rises faster. The sim Quail X4 now
  meets the step spec at 1.35 to 2.2 times its roll and pitch inertia. Such a run takes up to 133 s
  longer on the sim.
- **Breaking (behavior):** a copter rate search that puts back the run's start gains puts the angle
  loop designed over it back too (#1084). Left on, the angle P rang on the slow rate loop until the
  next stage failed `NotSettled`.

## [0.6.0] - 2026-12-29

### Added

- `stabilizers::vtol::YawFade` (#1064): fades a tailsitter's hover yaw rate gains with the square
  of the airspeed past `YawFadeConfig::start_mps`, down to `floor`, so gains tuned in a still
  hover don't ring the elevons through the forward ramp. Without a usable airspeed it flies the
  floor. Off by default; params `STAB_FADE_ASPD` and `STAB_FADE_MIN`.
- `Commander::flown_instead` (#1001): an outer commander tells the one it wraps what it flies in
  place of its command, defaulted to ignore it; wrappers forward it. `AutotuneHold` tells it
  its hold, and `EstimatorFailsafe` judges it. `EstimatorFailsafeConfig::takeover_stick_delta`
  (how far a stick moves before it ends a land or descend started under a hold) and
  `commanders::DEFAULT_TAKEOVER_STICK_DELTA` (0.1, also `FailsafeConfig`'s default).
- Switch params (#985): `Param::switch` and `Param::is_switch`; and `Param::write`, which writes
  a finite value and refuses a switch's other than 0 or 1, the blanket `Params` impl and
  `CrashDisarm` writing through it.
- Autotune's fit and design spread over ticks, for a board whose tick can't hold them whole
  (part of #306): `IdentifyConfig::fit_rows_per_tick` (rows of a noisy window's integrated fit
  per `IdentifyProbe::step`, the probe running until it's fitted), `DesignPlan::walks_per_update`
  (an angle design's frequency-grid walks per update), both `None` (whole at once) by
  default, and `StagePlan::spread` to set both on a plan's design stages. Any budget fits and
  designs the same model and gains.
- `tuning::initial` (#406): a copter's first gains from its bench measurements.
  `estimate(&AirframeInputs, &InitialConfig)` predicts each axis's model from mass, diagonal,
  thrust, thrust exponent, motor lag, prop size, and the inertia (`Inertia`: measured, or from
  `WeighedParts` by `parts_inertia_kgm2`: four arm ends at the motors and the battery as a box,
  #995) and yaw torque (`YawTorque`: measured, or `InitialConfig::yaw_torque_per_diameter` times
  the prop diameter, 0.0773 from UIUC's static prop tests, with heading P designed on the
  weakest yaw `least_yaw_torque_per_diameter` allows, #995), and runs the autotune's design on it, with 15 ms of
  assumed latency (`DEFAULT_ASSUMED_LATENCY_S`) as its margin; it returns the stabilizer config,
  the hover thrust, and its `Steps`, or an `InitialError` naming the loop with no design.
  It designs for loops up to `MAX_LOOP_HZ` (1000 Hz) and assumed latencies up to
  `InitialConfig::max_assumed_latency_s`, refusing past either. Also `gyro_cutoff_hz` (the gyro
  low-pass from prop size), `x_moment_arm_m`, `thrust_setpoint_for`, and `METERS_PER_INCH`.
- `RateModel::lagged_integrator`: a rate axis's model from its acceleration per unit moment,
  motor lag, and delay (#406).
- `commanders::CrashDisarm` and `CrashDetector` (#986): disarm a copter that has crashed, as
  ArduCopter's `crash_check` does: tilt more than 30° off the attitude setpoint, leaning past
  15°, filtered acceleration under 3 m/s², and speed under 10 m/s, for 2 s. `CrashCheckConfig`
  with params `FS_CRASH_CHECK`, `FS_CRASH_ANGLE`, `FS_CRASH_LEAN`, `FS_CRASH_ACCEL`,
  `FS_CRASH_FILT`, `FS_CRASH_SPD`, `FS_CRASH_TIME`, `FS_CRASH_QUIET`; `CrashDisarm::update`
  feeds it and the estimator failsafe for a link-fed stack. The application hands it
  `FlightLoop::limited_setpoint`.
- `tilt_cosine`: the cosine of an attitude's tilt from level, from the quaternion (#986).
- `Stabilizer::limit_setpoint` (defaulted: no limits) and `FlightLoop::limited_setpoint` (#986):
  the setpoint as the stabilizer flies it, a copter attitude's roll and pitch at its tilt
  limits (`CopterStabilizer`; `QuadPlaneStabilizer`'s hover side; `View` forwards).
- `CopterStabilizer::limit_attitude` (#986): an attitude setpoint's roll and pitch at the
  stabilizer's tilt limits, the one target `stabilize` flies and `limit_setpoint` reports.
- Shaping for the start of a copter waypoint leg (#970):
  - `LateralControllerConfig::max_jerk_mps3` (param `GUID_LAT_JERK`, `DEFAULT_MAX_JERK_MPS3`,
    5 m/s³, ArduPilot's `PSC_NE_JERK`): most the lateral acceleration request grows per second;
  - `LateralController::start_from`: the acceleration the jerk limit grows the first request
    from;
  - `CopterGuidanceConfig::tilt_ramp_share` (`GUID_TILT_RAMP`, `DEFAULT_TILT_RAMP_SHARE`, 1):
    the share of the navigation period the waypoint tilt ramps over between lateral loop runs;
  - `CopterGuidanceConfig::waypoint_yaw_accel_radps2` (`GUID_YAW_ACC`,
    `DEFAULT_WAYPOINT_YAW_ACCEL_RADPS2`, 40°/s²): most a leg turn's rate changes per second.
- `LateralControllerConfig::max_brake_jerk_mps3` (param `GUID_LAT_BJERK`,
  `DEFAULT_MAX_BRAKE_JERK_MPS3`, 40 m/s³): most the lateral acceleration request changes per
  second while braking, turning, or easing off (#973).
- `LateralControllerConfig::brake_min_speed_mps` (param `GUID_LAT_BSPD`,
  `DEFAULT_BRAKE_MIN_SPEED_MPS`, 0.5 m/s): the least speed against a growing lateral request
  that counts as braking. Against a slower drift the request grows at `max_jerk_mps3`, not
  `max_brake_jerk_mps3`, so a leg started from a hover leans over at the jerk limit whichever
  way the hover drifts. RealFlight's Quail X4 drifted
  0.006–0.008 m/s against its figure-eight's first leg and leaned 20° in 0.09 s instead of
  0.7 s (#970). 0 counts any speed against the request as braking.
- `CopterGuidanceConfig::max_climb_mps` (param `GUID_CLIMB_MAX`, `DEFAULT_MAX_WAYPOINT_CLIMB_MPS`,
  3 m/s, PX4's `MPC_Z_V_AUTO_UP`): the fastest climb waypoint flight asks for (#958).
- `FusionNavConfig::max_fuses_per_tick` (`DEFAULT_MAX_FUSES_PER_TICK`, 1): the most readings
  `FusionNav` fuses on one tick (#942).
- `tuning::autotune::PLANE_SETTLE_TIMEOUT_S` (40 s): how long a plane autotune stage waits for
  the wing to settle (#945).
- `FusionNav::estimate_with` and `EstimatePart` (#942): the update, reporting each part
  (`Start`, `Predict`, `Baro`, `Mag`, `GnssPosition`, `GnssVelocity`, `Output`) as it ends, so
  a host can time each with its own clock; a part that doesn't run reports nothing.
  `Estimator::estimate` is the same update.
- `EstimatorFailsafeConfig::rearm_quiet_s` and `FailsafeConfig::rearm_quiet_s` (param
  `FS_REARM_QUIET`), both defaulting to `commanders::DEFAULT_REARM_QUIET_S` (1 s): how long the
  arm request must stay dropped after the estimator failsafe's land or descend (#925), or the
  link failsafe's land (#933), touches down before a new one arms the vehicle.
- `FusionNavConfig::gnss_rejection_timeout_s` (`DEFAULT_GNSS_REJECTION_TIMEOUT_S`, 2 s) and
  `gnss_retrust_s` (`DEFAULT_GNSS_RETRUST_S`, 10 s, ArduPilot's
  `NavEKF3_core::calcGpsGoodForFlight`): how long GNSS the innovation gate rejects keeps the
  horizontal position healthy, and how long without a rejection it takes to be healthy again
  (#812).
- Board rotation (#843): `estimation::mount`'s `Mounted` sensors turn the gyro, accelerometer,
  and magnetometer from the board's axes into the airframe's by `MountConfig`'s
  `SENS_BOARD_ROT` param (`BoardRotation`: PX4's and ArduPilot's 26 right-angle codes,
  `DEFAULT_BOARD_ROTATION` none), read once at the first sample. `AxisMap` and `SignedAxis`
  (a sensor's mounting on the board) move here from `lapwing-drivers`, which re-exports them.
- Magnetometer calibration as params (#844): `MountConfig::mag_calibration`, served by
  `Mounted` as `MAG_HARD_X`/`_Y`/`_Z` (µT, ±300) and `MAG_SOFT_XX`/`_YY`/`_ZZ` (0.5 to 2) and
  `_XY`/`_XZ`/`_YZ` (±0.2, symmetric), applied in the board's axes before the board's rotation
  and flown from the next sample; refused while armed. `MagCalibration` moves here
  (`estimation::mag_calibration`) from `lapwing-drivers`, which re-exports it, and gains
  `validate`.
- Disarmed-only params: `Param::disarmed_only` (`is_disarmed_only`) and
  `Params::requires_disarmed` (default `false`); `FlightLoop` refuses such a param while its last
  tick was armed with the new `ParamError::Armed` (#844).
- `Sensors::params`/`params_mut` and `StateSource::params`/`params_mut`, default none, as
  `Commander::params`; `Fused` and `ComposedVehicle` forward them, and `FlightLoop` serves the
  vehicle's params after the commander's, so no existing index moves (#843).
- `ParamMeta::with_values` and `reboot_required` (`values`, `is_reboot_required`): a param
  valid only at listed values, and one that flies from the next boot (#843).
- Target horizon (#658): `WaypointCommand::next_position_m`, the target after this one, and
  `guidance::horizon` (`outgoing_leg`, `passed_waypoint`: a corner's finish line along its
  bisector). `PlaneGuidanceConfig::max_turn_distance_m` (`PGUID_TURN_MAX`,
  `DEFAULT_MAX_TURN_DISTANCE_M`, 1000 m, at most `horizon::MAX_TURN_DISTANCE_M`) caps the turn
  distance (#899).
- `SensorFrame`, `ImuSample`, `BaroSample`, and `MagSample` implement serde's `Serialize` and
  `Deserialize` with the `serde` feature, as `GnssSample` does, so a frame can cross the link
  (#243).
- `EstimatorFailsafe::update_health`, over a `FailsafeCommander`: sets the health for the coming
  tick and, while the vehicle is held disarmed, drops the link's latched arm request, the step
  each host ran inline (#882).
- `StateSource::estimator_health` and `TelemetryRecord::estimator_health` (#883): each tick's
  record carries which parts of the state its estimator trusts, `None` for a source with no
  estimator. `Fused`, `ComposedVehicle` and `Sensed` report it (`Sensed`: its estimator's own
  health, flown on the estimate or the truth); a wrapping source forwards it.
- `FailsafeConfig::rate_stream_timeout_s` (`DEFAULT_RATE_STREAM_TIMEOUT_S`, 0.2 s) and
  `DEFAULT_FAILSAFE_TIMEOUT_S` (#779).
- Link failsafe params (#779): `FailsafeCommander` is `Configurable` and serves its config as
  `FS_TIMEOUT`, `FS_RATE_TIMEOUT`, `FS_RECOVER`, `FS_STICK_DELTA`, `FS_TD_SPD`, and
  `FS_TD_HOLD`, with `ParamMetadata` (`param-metadata`). `Commander::params` and
  `Commander::params_mut` (default: none) expose a commander's params; `EstimatorFailsafe` and
  `AutotuneHold` forward them, and `FlightLoop` serves them after its guidance's and
  stabilizer's.
- `testing::ConstantCommander` is a `LinkedCommander`, always fresh (#779).
- Righting an overturned copter (#892): `AttitudeControllerConfig::righting_rate_radps` and
  `righting_error_rad` (`STAB_ATT_RRATE`, `STAB_ATT_RERR`, `DEFAULT_RIGHTING_RATE_RADPS`,
  `DEFAULT_RIGHTING_ERROR_RAD`), and `AttitudeControllerConfig::rate_limits_radps`, the rate
  cap in force for an error and a tilt.

### Changed

- **Breaking:** `TailsitterStabilizerConfig` has a new field, `yaw_fade` (#1064): struct literals
  add it or `..Default::default()`, which flies as before.
- **Breaking:** `SearchPlan` has `must_rise` (#1056): with `Term::P`, at least half the steps must
  reach 90% of their size for their gains to be kept.
- **Breaking (behavior):** a roll or pitch rate search no longer ends `Tuned` on steps that never
  rise (#1056). Steps within the overshoot limits that mostly stop short of 90% still raise P,
  but report as not passed (`AutotuneEvent::Tried`), and such a result is `Kept(Worse)`.
- **Breaking (behavior):** a link lost for good ends in a land (#1034): once
  `FailsafeCommander`'s fallback has flown an armed vehicle for `FailsafeConfig::land_after_s`
  (10 s by default, `DEFAULT_LAND_AFTER_S`, PX4's `COM_DL_LOSS_T`; param `FS_LAND_AFTER`; 0
  never lands), it calls the new `Fallback::land` (default: nothing), and `HoldCommander`
  lands at its hold point and disarms on touchdown. A link lost mid-autotune ends the same way.
- **Breaking:** `FailsafeConfig` has a new field, `land_after_s`: a struct literal without
  `..Default::default()` needs it (#1034).
- **Breaking:** `FailsafeConfig` has a new field, `ground_disarm_after_s`: a struct literal
  without `..Default::default()` needs it (#1047).
- **Breaking:** `CrashDisarm::update` takes guidance's ground reading between the setpoint and the
  health: `flight_loop.guidance().landed()` for a copter, `None` for a vehicle with a wing (#1047).
- **Breaking:** `InvalidConfig` keeps every section an error passes through (#1015): the
  `section` field is gone, `sections()` iterates them outermost first, and the text reads the
  full path (`hover.body_rate.roll_gains.p must be ...`), where a tailsitter's or quadplane's
  hover rate and angle gains both read `hover.roll_gains.p`. An autotune plan's
  `plan.step_test` is two sections, `plan` and `step_test`.
- **Breaking (behavior):** an `AutotuneHold` ends on a lost link (the inner commander's
  `FailsafeState::Fallback`), so a run mid-way reverts to its start gains and the link
  failsafe's hold flies, as ArduPilot's AUTOTUNE ends on a radio or ground station failsafe
  (#1001).
- **Breaking:** `EstimatorFailsafeConfig` has a new field, `takeover_stick_delta`: a struct
  literal without `..Default::default()` needs it (#1001).
- **Breaking (behavior):** `AttitudeControllerConfig::default()`'s roll and pitch angle D is
  0.1 (`DEFAULT_ANGLE_D`), was 1.0: the D term passes gyro noise to the rate setpoint, and on
  `lapwing-sim` with a board's wiring at 0.02 rad/s of gyro noise the copter autotune from
  core's defaults completed 23 and 25 of 30 seeds at 1.0 and completes all 30 at 0.1 (#1004).
  `initial::estimate` designs around it: the Quail X4's angle P is 4.90, was 9.0. A config or
  board left at the default `STAB_ATT_RLL_D`/`STAB_ATT_PIT_D` now flies 0.1; set 1.0 to keep
  the old response. A board's saved params hold only values off the defaults, so gains saved
  at angle D 1.0 lose it on flashing: the Quail's former initial set (angle P 9.0) at 0.1
  overshoots a 5° step by 17% on the sim, past the step spec. After flashing, set
  `STAB_ATT_RLL_D` and `STAB_ATT_PIT_D` to 1.0 and save (a save before flashing stores
  nothing: 1.0 is that firmware's default), or reload `initial_gains`' set and retune.
- **Breaking (behavior):** a quiet `IdentifyProbe` window whose least-squares lag its own
  moment weights cancel (under half their weight left at the lag's pole) takes the noisy
  window's extension, then the integrated fit if its lag still reads cancelled, unless its
  moments clip (#1039). A short motor lag
  beside a slow torque the fit has no term for (drag above the CG) read as a long lag: with no
  gyro noise, as RealFlight's SITL flies, a board on core's defaults on the sim QuadCopterX
  shaped as RealFlight's fits read its 3 ms lag as 51 ms to 33 s and completed the autotune on
  none of 10 seeds; it now completes all 30 swept. Through 0.005 rad/s of gyro noise or more
  nothing changes.
- **Breaking (behavior):** `IdentifyProbe` also reads a window as noisy when its least squares
  leaves more than 0.68 of the rate's change per tick unexplained (RMS about its mean), beside
  the 0.017 rad/s gate: the excitation then moves the axis less than the gyro noise does, and
  the least squares' shortest tied delay designs too hot a loop. Such a window is extended
  and, still noisy, takes the integrated fit. Under HIL on core's defaults (rate P 0.15) the
  least squares read 1–2 ticks for a true 3–4 and designed rate P 0.87–2.95, against
  0.60–0.87 from the true rates (part of #306). A window leaving more than 0.55 is extended
  too, then fitted as it reads at the end: on `lapwing-sim` with a board's wiring at core's
  defaults, such windows read a 3-tick delay as 1 (#1038). RealFlight's eXplora roll window
  (0.60) now takes the 8 s extension; its QuadCopterX windows (0.35–0.44) stop at 3 s as
  before.
- **Breaking (behavior):** a copter's rate design cancels at most 60 ms of a fitted motor lag
  (`LoopShapingConfig::max_cancelled_lag_s`, `autotune::COPTER_MAX_CANCELLED_LAG_S`, the Quail
  X4's measured spin-up): past it, rate D/P is 60 ms and P reaches the phase margin through the
  rest of the lag, so D and P come out lower. D acts on the measured rate, so a lag cancelled
  whole stays in the response to the setpoint: RealFlight's eXplora roll, its 113 ms lag
  cancelled whole (D 0.135), ended its rate steps at 0.78, none risen (#1038). Autotune designs
  and `initial::estimate`'s change for any fitted or given lag over 60 ms; the Quail X4's
  60 ms gives the same gains.
- **Breaking:** `LoopShapingConfig` has a new field, `max_cancelled_lag_s` (positive, finite):
  a struct literal that names every field adds it.
- **Breaking:** `IdentifyConfig` has a `fit_rows_per_tick` field and `DesignPlan` a
  `walks_per_update` field; a struct literal that names every field adds them (`None` fits and
  designs as before). `IdentifyStatus::Running` and `Progress::Identify` have a `fitting`
  field (the probe fits its recorded window over ticks); a match or literal that names every
  field adds it. Nothing on the wire changes. `ProbeBuffer` holds the least squares' sums, fed a tick at a time as the
  window records, and the integrated fit's progress: about 37 KB, from 34 (part of #306).
- **Breaking:** `TelemetryRecord::crashed` and `testing::RecordedTick::crashed` (#986): the
  commander's crash disarm, from `Commander::crashed` (a new defaulted method; `AutotuneHold` and
  `EstimatorFailsafe` forward it).
- **Breaking (behavior):** copter waypoint flight (and a tailsitter's or quadplane's hover)
  shapes a lateral leg's start (#970):
  - the acceleration it asks for grows at most 5 m/s³ while speeding up, braking and shrinking
    at once;
  - the tilt ramps between lateral loop runs instead of stepping, and entering waypoint flight
    from another input (altitude hold, sticks) the ramp and the jerk limit start from the tilt
    the vehicle flies (`LateralController::start_from`);
  - the leg's turn builds to its 60°/s and eases onto the leg at 40°/s².
  At a figure-eight's lateral waypoint switches the tilt setpoint stepped up to 29° in one
  tick, and the yaw turn started at full rate. That pinned the roll and pitch moments and took
  a motor to 0 on RealFlight's Quail X4; the sim quail_x4's least motor rises from 0.16 to 0.35
  and the lap is 0.3 s slower. Set `GUID_LAT_JERK`, `GUID_TILT_RAMP` and `GUID_YAW_ACC` to 0
  for the old behavior.
- **Breaking (behavior):** copter waypoint guidance shapes turns at speed and commanded headings
  (#973):
  - a request that brakes, turns, or eases off moves at `max_brake_jerk_mps3` instead of at
    once: a reversal or a 90° corner commanded at 7 m/s stepped the tilt setpoint up to 10.2°
    in one tick on the sim, and now swings it at most 0.9° a tick, carrying up to 0.5 m
    farther;
  - entering waypoint flight tilted past `max_tilt_rad`, the jerk limit starts from the cap's
    acceleration, not the tilt's (up to g · tan 90° upside down);
  - a turn to a waypoint's heading, or to the wingtip heading in wind, builds and eases its
    rate at `waypoint_yaw_accel_radps2` as a leg's turn does, carrying a turn under way: a 90°
    turn at the default 60°/s takes 3.0 s instead of 1.5 s (3.75 s at the eXplora's 30°/s).
  A hold taking over upside down brakes its first swing back under the limit too: the sim's
  quad_x rights at 173–198°/s instead of 195–207°/s and loses up to 2.3 m more, the
  RealFlight-fitted QuadCopterX up to 0.7 m more. Set `GUID_LAT_BJERK` and `GUID_YAW_ACC` to 0
  for the old behavior.
- **Breaking (behavior):** `CopterGuidance`'s drag feedforward pushes against the drag of the
  lateral loop's commanded velocity alone, as through still air, without the wind estimate
  (#949): a hold in wind leans on the lateral loop's I term alone, and a leg's feedforward no
  longer counts the wind (the sim eXplora's 3 m/s leg through a 1.5 m/s span wind overshoots
  0.33 m, against 0.09 m). Leaning on the estimate, which reads the vehicle's own push as wind,
  held RealFlight's eXplora in a 2.5 Hz hover pitch cycle that failed its autotune's holds. The
  wind estimate still feeds telemetry and the wind heading (`GUID_WND_HDG_SPD`).
- **Breaking (behavior):** copter waypoint flight (and a tailsitter's or quadplane's hover)
  climbs to a waypoint above at most `max_climb_mps` (3 m/s), speeding up and braking onto it
  at `descent_accel_mps2` and leashed `altitude_leash_m` above the vehicle, as descents are
  (#958). It climbed as hard as thrust allowed: 14 m/s on the sim QuadCopter X to a waypoint
  40 m up, braking it with a motor at 0.53 against its 0.60 hover. A climb too fast to stop on
  the next waypoint, as at a route's switch to a lower one, is shed at `descent_accel_mps2`. A
  landed vehicle lifts off for a waypoint past the ground margin, as before.
- **Breaking (behavior):** `FusionNav` fuses at most one reading a tick (#942): a barometer
  altitude, a magnetometer heading, a GNSS position, or a GNSS velocity, the one waiting
  longest first, each at the time it was measured. The rest wait for later ticks (a GNSS
  solution's velocity fuses the tick after its position), and a source's newer reading replaces
  its waiting one. On the ARK FPV all of a tick's fuses together ran the estimate past a 2 ms
  tick. A restart after an IMU timeout, and a predict in which fusion-nav accepted its position
  hold, count as one of the tick's fuses. `EstimatePart`s report the fuses in the order they
  ran.
- **Breaking:** `FusionNavConfig` has a new field, `max_fuses_per_tick`: struct literals add it
  or end in `..Default::default()` (#942).
- **Breaking (behavior):** `PlaneEnvelope::for_plane` waits up to `PLANE_SETTLE_TIMEOUT_S`
  (40 s, was 20 s) for the wing to settle before a plane autotune stage fails `NotSettled`, so
  a stage after a pitch step's dive waits out the hold's climb back to its start height; a hold
  that never settles fails 20 s later. RealFlight's eXplora, still 3–3.5 m low and over the
  airspeed band when the 20 s settle ran out, failed its step test after every design (#945).
- **Breaking (behavior):** after the estimator failsafe's land or descend disarms the vehicle,
  it re-arms only on an arm request after `rearm_quiet_s` (1 s) without one, not on the next.
  A companion that repeated its request re-armed a landed vehicle 20–130 ms after the disarm,
  once 51 m off its true position after a GNSS jump (#925). An operator's arm after the land
  still arms; ArduPilot's land mode refuses arming until a mode change
  (`ModeLand::allows_arming`).
- **Breaking:** `EstimatorFailsafeConfig` has a new field, `rearm_quiet_s`: struct literals add
  it or `..Default::default()` (#925).
- **Breaking (behavior):** after the link failsafe's land touches down (the primary's own land,
  or the fallback finishing it), the vehicle re-arms only on an arm request from the primary
  after `FailsafeConfig::rearm_quiet_s` (1 s) without one; a request before then is refused
  and dropped. A companion repeating `Arm(true)` every 0.2 s re-armed the landed vehicle
  50–130 ms after the disarm, and it stayed armed on the ground (#933). ArduPilot's land mode
  refuses arming until a mode change (`ModeLand::allows_arming`).
- **Breaking:** `FailsafeConfig` has a new field, `rearm_quiet_s`: struct literals add it or
  `..Default::default()` (#933).
- **Breaking (behavior):** `FusionNav` reads `horizontal` false (position and velocity NaN)
  once its innovation gate has rejected the GNSS position or velocity for 2 s, until 10 s pass
  without a rejection, and doesn't fuse a GNSS solution that exactly repeats the last one (a
  stuck receiver's). On a figure-eight a 50 m jump lasting 15 s, which fusion-nav adopted after
  7 s with the health good, is flagged 1.82 s in, and a stuck receiver, which dragged the
  estimate 74 m while healthy, 1.55 s in, the estimate still on the truth; the estimator
  failsafe lands a waypoint flight before the adoption (#812). A receiver that repeats a
  solution while held still loses that fix.
- **Breaking:** `FusionNavConfig` has new fields (`gnss_rejection_timeout_s`,
  `gnss_retrust_s`): struct literals add them or `..Default::default()` (#812).
- **Breaking:** `FlightLoop`'s `Params` impl requires `V: StateSource`, to serve the vehicle's
  params: generic code bounding `FlightLoop<C, V, …>: Params` adds `V: StateSource` (#843).
- **Breaking (behavior):** the copter attitude loop caps roll and pitch rates at
  `righting_rate_radps` (220°/s, PX4's `MC_ROLLRATE_MAX`) instead of `max_rate_radps` while the
  tilt error and the measured tilt are both past `righting_error_rad` (60°), so an overturned
  vehicle turns back faster; an everyday cap above it is kept. A stick reversal (a large error
  between two tilts short of 60°) keeps the everyday cap. On the sim, a hold taking over
  `quad_x` upside down levels in 1.2–2.6 s instead of 2.1–3.1 s; the QuadCopterX, which its
  fall turns upright, gains little (#892). Set `righting_rate_radps` to 0 for the old
  behavior.
- **Breaking:** `AttitudeControllerConfig` has new fields (`righting_rate_radps`,
  `righting_error_rad`): struct literals add them or `..Default::default()` (#892).
- **Breaking:** `AttitudeControllerConfig::validate` (and so the copter stabilizer's
  `set_config` and `STAB_ATT_AMAX_X`/`_Y` writes) rejects a `righting_error_rad` under the tilt
  `max_angles_rad` combine to: angle caps past 45° need the righting angle raised with them
  (75.5° for 60° caps), or a full diagonal stick reversal would right at 220°/s. Params
  written one at a time in table order put the caps first, so raise `STAB_ATT_RERR` before
  them (#892).
- **Breaking:** `WaypointCommand` has a new public field, `next_position_m`: struct literals
  add it (`None` keeps the old meaning) (#658).
- **Breaking (behavior):** plane guidance turns onto the next leg within the turn distance of
  a waypoint with a leg velocity and a next target: the larger of ArduPlane's
  `AP_L1_Control::turn_distance` (the L1 distance times the turn over 90°) and the turn's own
  lead, its radius at the bank cap times tan(θ/2) (θ up to 90°), the radius at airspeed plus wind speed, so
  a plane that turns wider than L1 converges (the Alia at 50 m/s swung 650 m past the next leg
  on L1's lead, 56 m on this, #899); and loiters around a waypoint it has passed with a leg
  velocity and no next target, instead of flying the line on. `WaypointFollower` sends each
  waypoint's next and advances once past the corner's bisector within its corner range
  (`with_corner_range`, `set_corner_range`, default `DEFAULT_CORNER_RANGE_M`, 1000 m), so
  plane routes it flies cut corners; copter routes it flies advance there too unless the range
  is set to 0 (#658).
- **Breaking (behavior):** a `FailsafeCommander` whose primary flies absolute body rates
  (`ControlInput::AbsoluteRate`) falls back after `rate_stream_timeout_s` (0.2 s) without a
  command, not `timeout_s` (1 s), so a stopped rate stream turns the vehicle 132° on the sim
  rather than 704° (#779). A rate stream with a gap over 0.2 s (5 Hz or slower, with any
  jitter) now drops into the fallback; stream at 10 Hz or faster.
- **Breaking:** `FailsafeConfig` has a new field, `rate_stream_timeout_s` (#779): a struct
  literal building one adds it.
- **Breaking:** `TelemetryRecord` and `testing::RecordedTick` have a new field,
  `estimator_health` (#883): a struct literal building one adds it.
- **Breaking (behavior):** `FusionNav` fuses GNSS at the ARK SAM GPS's (u-blox M10) measured
  error rather than PX4's: `gnss_position_noise_m` defaults to 1.7 m (was 0.5 m; the height floor
  follows at 2.55 m), and the filter's GNSS correlation times to 50 s horizontal and 55 s height
  (`DEFAULT_GNSS_POSITION_CORRELATION_S`, `DEFAULT_GNSS_HEIGHT_CORRELATION_S`; fusion-nav's are
  8.5 s and 37 s). The receiver reports a sixth of its error, so the filter claimed a σ half its
  error and its gate rejected good solutions; its horizontal σ now covers its error. Each
  solution moves the position less: on the synthetic receiver, RMS horizontal error grows from
  1.7 m to 2.3 m. A receiver whose reported accuracy is its error (RTK) wants the floor lowered
  (#862).
- **Breaking (behavior):** `estimation::synthetic::DEFAULT_GNSS_VELOCITY_ERROR_MPS`, the
  synthetic receiver's velocity error, is 0.06 m/s (was 0.4), the ARK SAM GPS's down spread
  held still: 0.4 is the speed accuracy PX4's `SensorGpsSim` reports, not the error it adds
  (about 0.02 m/s). Simulator flights on the synthetic receiver (the sim, the RealFlight and
  X-Plane examples) estimate a quieter velocity and climb rate (#923).

### Fixed

- **Breaking (behavior):** a copter armed on the ground whose link stays lost disarms (#1047):
  once `FailsafeCommander`'s fallback has flown it for `FailsafeConfig::ground_disarm_after_s` (4 s
  by default, `DEFAULT_GROUND_DISARM_AFTER_S`; param `FS_GND_DISARM`) and it has rested on the
  ground for the touchdown hold (1 s), 5 s after the last message, as ArduPilot's
  `Copter::should_disarm_on_failsafe` does. It stayed armed for good. The application hands over
  guidance's ground reading before each tick, `FailsafeCommander::set_landed` or
  `CrashDisarm::update`, on copters only: a vehicle with a wing stays armed on the ground after a
  lost link (#1069).
- **Breaking (behavior):** a copter's rate identification under a little gyro noise no longer
  reads a long motor lag as delay, which designed a loop that rang at the moment's limit
  (RealFlight's Quail X4, whose rate stages failed `NotSettled`). Before `IdentifyProbe` keeps a
  quiet window's least squares, it runs that model on the recorded moments alone and compares it
  with the best plain lag and delay; a window whose fit lost the lag is excited to
  `IdentifyConfig::noisy`'s length and takes the integrated fit, and one whose moments clip
  aborts `Saturated`, which lowers the autotune's start. The check spends
  `IdentifyConfig::fit_rows_per_tick`. The eXplora's hover roll now reads its 110 ms lag and
  designs softer (#959).
- An `AutotuneHold` flew outside its `EstimatorFailsafe`: a hold on a lost position held on the
  untrusted estimate, and one on a lost height never descended. The failsafe now judges the hold
  and lands or descends, ending the hold and the run, and the land or descend stays on under the
  pilot's resting sticks until they move (#1001).
- A failsafe land on `FusionNav` with GNSS still fused disarms 1.04–1.05 s after touchdown on
  the sim's seeds 0–9, as one with no position does (2 lands from 5 m in seeds 10–109 wait
  1.66 and 1.86 s); it waited up to 24.9 s on the ground, armed, while the 0.4 m/s receiver
  velocity error kept the estimated climb rate out of `TouchdownConfig::stopped_mps` (#923).
- `FusionNav` without GNSS fuses a barometer whose first reading comes after a start judged in
  motion: it refused every reading for want of a reference, so `vertical` stayed false and
  arming was refused for as long as the board ran (#947).
- `FusionNav`'s altitude carries on through a GNSS height adoption: fusion-nav drops the
  barometer's reference with the height it adopts, and the altitude read NaN, with `vertical`
  still true, until the next barometer reading read a new one: a few ticks, or up to
  `baro_timeout_s` (5 s) with the barometer silent at the adoption (#951).
- The copter's PID gains must be non-negative and finite (#1010): `BodyRateControllerConfig`,
  `AttitudeControllerConfig`, `YawControllerConfig`, `AltitudeControllerConfig`, and
  `LateralControllerConfig`'s `velocity` refuse a negative term in `validate`, so the
  `STAB_RATE_*`, `STAB_ATT_*`, `STAB_YAW_*`, `GUID_ALT_*`, and `GUID_LAT_VEL_*` P, I, and D
  params refuse one on set and keep the gain held, and their metadata ranges start at 0. A
  negative gain was accepted (`STAB_RATE_RLL_P = -1` over the link) and flew as positive
  feedback.

## [0.5.0] - 2026-12-15

### Changed

- **Breaking:** renamed from `stable-flight` to `lapwing`.
  The library is now `lapwing` (was `stable_flight`):
  update the dependency and its `use` paths.
  Earlier versions stay on crates.io as `stable-flight`.

## [0.4.0] - 2026-12-15

### Added

- `tuning::ProbeBuffer` (#828): the memory a probe records into and fits from (about 34 KB),
  lent only while a probe runs. `FlightLoop::lend_probe_buffer` lends it where autotune is wired,
  `FlightLoop::probe_buffer_free` says whether a probe can start, `tuning::StoppedProbe` hands it
  back from `Tunable::stop_probe`, and `tuning::NoProbeBuffer` is why a probe can't start.
- GNSS in the pipeline (#809): `SensorFrame::gnss`, a `GnssSample` (a `GnssFix`, latitude and
  longitude in `f64` degrees, ellipsoid height, NED velocity, horizontal, vertical, and speed
  accuracies, satellites, and the solution's age), with `GnssSample::is_usable` (a finite 3D
  fix). `SensorStats` counts it in the satellite navigation row. With `serde`, `GnssSample` and
  `GnssFix` serialize (#129), for the link's raw readings.
- `estimation::synthetic::GnssModel` (#809): a receiver synthesized from the truth about a
  `GnssOrigin` (the bridge's default origin), at 5 Hz with a 220 ms lag (the u-blox M10's 120 ms, as
  ArduPilot's `AP_GPS_UBLOX::get_lag` gives it, plus its NAV-PVT frame at 9600 baud), with a Gauss-Markov error per axis sized to an
  ARK SAM GPS measured at rest (#129: 1.7 m horizontal, 3.9 m vertical, 50 s and 55 s
  correlation, 19 satellites; PX4 `SensorGpsSim`'s 0.4 m/s velocity), reporting the accuracies
  that receiver reports (0.27 m, 0.47 m, 0.12 m/s), well inside its actual error;
  `GnssModelConfig` sets each, and `GnssFaults` schedules faults by time (silent, no fix,
  degraded, a position jump, stuck). `SensorModelConfig::gnss` runs one in `SensorModel`.
- `FusionNav` fuses GNSS (#809): each usable fix whose accuracies and satellites pass the gate
  (`FusionNavConfig::gnss_max_horizontal_accuracy_m` 3 m, `gnss_max_vertical_accuracy_m` 5 m,
  `gnss_max_speed_accuracy_mps` 0.5 m/s, `gnss_min_satellites` 6: PX4's `GNSS_REQ_*`) at the
  time it was measured, position and velocity, at the reported accuracy floored at
  `gnss_position_noise_m` 0.5 m and `gnss_velocity_noise_mps` 0.3 m/s (PX4's `EKF2_GPS_P_NOISE`,
  `EKF2_GPS_V_NOISE`), from an antenna at `gnss_antenna_m`. The first fix places the origin under
  the estimate, so the position stays start-relative; `EstimatorHealth::horizontal` holds while
  fixes are accepted, and goes once fusion-nav's position or velocity uncertainty passes its
  accuracy bars, 5 s at most after the last (its dead-reckoning timeout).

- `SensorReport::status` (#804): a sensor's row by `SensorKind`, to walk every row.
- `FlightLoop::telemetry` (#804): the telemetry publisher, to read a link publisher's counters
  between ticks.
- `estimation::SensorStats` (#804): each sensor's readings counted for a health report, one
  `SensorStatus` per `SensorKind` (IMU, barometer, magnetometer, satellite navigation, radio
  receiver): present, enabled, healthy (last reading usable and within
  `SensorConfig::stale_after_s`: IMU 0.1 s, barometer and magnetometer 0.5 s, satellite
  navigation 4 s, receiver 1 s), readings and unusable readings since boot, ms since the last,
  and readings in the last second. `Fused` and `Sensed` feed it from every `SensorFrame`
  (`sensor_stats`, `with_sensor_stats`). The receiver reads not present until a `SensorFrame`
  carries it.
- `commanders::ArmBlockers` (#804): the `ArmBlocker`s that refuse an arm now;
  `EstimatorFailsafe::arm_blockers` reports the parts of `arm_requires` the estimate doesn't
  trust, the same test its arm gate refuses on.
- `Serialize`/`Deserialize` on `EstimatorHealth` (feature `serde`, #804).
- `WingDesign::rate_step_end` (#769): where the design's model ends its rate step at given
  gains, to set beside a flown step's end.
- `home` (#722): `Home`, the takeoff point (altitude and horizontal position, each once known),
  and `HomeTracker`, which latches it at each arming (moved from `stable-flight-mavlink`), so the
  flight controller keeps home.
- `TelemetryRecord::tick` and `TelemetryRecord::time` (#407): each tick's number from the
  loop's first (wrapping at `u32::MAX`) and its start from the first tick's (the sum of the
  measured `elapsed`), so a log's records carry their own timestamp and a sink's gaps show.
- `FlightLoop::step_timed(dt, elapsed)` (#81): one tick, as `step`, recording the caller's
  measured time since the previous tick as `TelemetryRecord::elapsed`.
- `ControlInput::Descend` (`DescendCommand`, `ControlMode::Descend`, #736): come down level
  without a height. Copter guidance sinks at `DescendConfig::speed_mps` (1 m/s) on the climb rate
  alone, the thrust held within `max_accel_mps2` (2 m/s²) of the hover the altitude loop trimmed
  and its tilt boost capped at a 30° tilt's (params `GUID_DSC_SPD`, `GUID_DSC_ACC_MAX`,
  `GUID_DSC_BOOST`); plane guidance flies it neutral and a VTOL hovers for it, as for a land.
  `commanders::DescendTouchdown` reads its touchdown without a height: held still for 1 s (the
  vertical acceleration through a 0.25 s low-pass, so ground jolts don't count), it cuts the
  thrust for 0.2 s, and a vehicle whose mean acceleration over the cut doesn't show a fall is
  down. A known ground speed past 1.5 m/s or airspeed past 6 m/s isn't still (PX4's `LNDMC_XY_VEL_MAX`,
  `LNDFW_AIRSPD_MAX`), so a VTOL's back transition isn't read as the ground.
- A land with no horizontal position (#421): a `LandCommand` whose `position_m` is NaN, or any
  land flown on an estimate with no horizontal position, flies level where it is, holds its
  heading, descends at `land_speed_mps`, and disarms on touchdown, as PX4's Descend does.
- `estimation::{Sensors, Estimator, Fused}` (#241): a `StateSource` split into reading the sensors
  (`SensorFrame`: `ImuSample`, `BaroSample`, `MagSample`, in the body frame) and fusing the
  readings into a `VehicleState`. `Estimator::health` says which of tilt, heading, vertical, and
  horizontal can be trusted (`EstimatorHealth`).
- `estimation::complementary::ComplementaryFilter` (#241), a reference `Estimator`: attitude,
  altitude, and climb rate from an IMU, a magnetometer, and a barometer, learning gyro bias and
  accelerometer offset. Horizontal position and velocity read NaN. It aligns at rest (#728):
  after `ComplementaryConfig::align_s` (2 s) still, the tilt, heading, and gyro bias start from
  the average readings, and nothing is healthy before; 0 starts from the first reading. An
  accelerometer reading outside the gate is left out of the tilt rather than starting over.
- `commanders::EstimatorFailsafe` (#66, #728): around any commander, refuses an arm until the
  parts of the estimate `EstimatorFailsafeConfig::arm_requires` names are trusted (tilt, heading,
  and height by default), holding disarmed until the request drops (`holds_disarmed`), and
  lands a waypoint or land to a position that has gone 1 s without a trusted one (`lost_for_s`,
  ArduPilot's `ekf_check`) until touchdown or the pilot's input needs no position. An altitude
  hold, waypoint, or land that has gone as long without a trusted height descends
  (`ControlInput::Descend`, #736) until touchdown (`DescendTouchdown`) or the pilot's input needs
  no height either; a descend the inner commander asks for is flown the same way. The
  application hands it `Estimator::health` each tick.
- `Sensed::health` (#728): everything on the truth, the estimator's health on the estimate, for
  an `EstimatorFailsafe`. `AutotuneHold::inner_mut` reaches a commander it wraps, and
  `FailsafeCommander::primary_mut` its primary, to sync a link's arm request.
- `estimation::fusion_nav::{FusionNav, FusionNavConfig}` behind the new `fusion-nav` feature
  (#92): the board `Estimator`, over fusion-nav's error-state Kalman filter. It aligns from 2 s
  of readings, then fuses the IMU, barometer, and magnetometer. Horizontal position and velocity
  read NaN without GNSS. The magnetometer's heading is weighted at 0.1 rad
  (`heading_noise_rad`), so a gyro bias the filter hasn't learned leaves the heading at most
  8.2° off on a figure-eight after a 0.5°/s step, against 15.6° at PX4's 0.3 rad, and heading
  health is false while the magnetometer's heading disagrees with the filter's by more than 10°
  over a 5 s low-pass (`heading_innovation_limit_rad`, `heading_innovation_time_constant_s`;
  #729).
- `Sensed` and `FlyOn` (#79): a simulator backend flown on an `Estimator`, or on its true state
  with the estimator running beside it.
- `estimation::synthetic::{SensorModel, SensorModelConfig}` (#79): IMU, barometer, and
  magnetometer readings from a true state, with seeded noise, bias, and reading rates.
- `SplitMix64` (#79): the seeded generator behind that noise.
- `testing::ideal_sensors` (#241): the `SensorFrame` perfect sensors read in a given state.
- `ControlInput::AltitudeHold` and `ControlMode::AltitudeHold` (#441): attitude sticks with a
  climb-rate stick, as ArduPilot's AltHold flies. `CopterGuidance` turns the stick into a climb
  rate (`AltitudeHoldConfig`: a 0.2 deadzone, 2.5 m/s up, 1.5 m/s down, 2.5 m/s²; params
  `GUID_HOLD_DZ`, `GUID_HOLD_CLMB`, `GUID_HOLD_SINK`, `GUID_HOLD_ACC`) that moves an altitude
  target its altitude loop flies. Centered, it brakes and locks the height once slower than
  `lock_speed_mps` (0.6 m/s, PX4's `MPC_HOLD_MAX_Z`; `GUID_HOLD_LOCK`), so it holds where it
  stops even when it ran ahead of its target. A stick down idles the motors once the vehicle
  has held still for 1 s with its target a quarter of the leash below it: the ground, whether it
  descended there or was resting on it (`CopterGuidanceConfig::ground`: `GroundConfig`'s
  `touchdown`, `grounded_target_share`, and `landing_radius_m`; params `GUID_GND_STOP`,
  `GUID_GND_DOWN_S`, `GUID_GND_SHARE`, `GUID_GND_RAD`). On the ground a stick
  at or below the deadzone idles; a climb takes off. `PlaneGuidance` flies it as FBWA with the
  climb stick as throttle; `FailsafeCommander` and `AutotuneHold` read it as sticks.
- `Guidance::landed` and `TelemetryRecord::landed` (#395): whether guidance reads the vehicle
  on the ground, `None` when it reads none or disarmed. `CopterGuidance` reads it in
  altitude-hold, waypoint, and land flight; the VTOL guidances and `View` forward it.
- `commanders::AutotuneHold` (#307): wraps the commander a copter flies and, while engaged,
  holds it where it was, so an autotune started from a ground station's sticks (which hold no
  height) probes a still vehicle. A disarm, a land, or a roll or pitch stick past
  `AutotuneHoldConfig::override_stick` (0.05, PX4's) hands back and reports an override;
  offboard inputs don't.
- `tuning::autotune::held` (#307): `start`, `stop`, and `step` move an `Autotune` and its
  `AutotuneHold` together, whatever triggers the run. A take-over mid-run reverts it; a run
  that completes or fails keeps holding until the pilot takes over or a stop.
- `Supervisor::revert` (#307): puts back the config a run started from, mid-run or after it
  ended, as a disarm before completion does.
- `FlightLoop::commander_mut` (#307), to change the commander between ticks.
- `Supervisor::stages` (#307), the plan's stage count.
- Under `serde`, `TunedLoop`, `Gains`, and the autotune results (`Outcome`, `KeepReason`,
  `AutotuneAbort`, `StartError`, `ProbeAbort`, `StepAbort`, `IdentifyAbort`, `DesignError`)
  serialize, for the link's autotune reports (#307).

### Changed

- **Breaking:** autotune memory is lent, not held (#828). On the ARK FPV `CopterStabilizer` drops from
  27,264 to 688 bytes and `PlaneStabilizer` from 26,860 to 284. `Tunable::start_probe` takes a
  `&'static mut ProbeBuffer` and returns the probe it replaced, and `Tunable::stop_probe` returns
  a `StoppedProbe` (loop, status, buffer); `Probe::new`, `IdentifyProbe::new`, and
  `WingIdentifyProbe::new` take the buffer, and `into_buffer` hands it back.
  `FlightLoop::start_probe` returns `Result<(), NoProbeBuffer>`, `Supervisor::start` refuses with
  `StartError::NoProbeBuffer` when no buffer is free, and a host that runs autotune lends one
  with `FlightLoop::lend_probe_buffer`. `Probe`, `IdentifyProbe`, `WingIdentifyProbe`, and
  `PlaneStabilizer` are no longer `Clone`.
- **Breaking (behavior):** priming a stabilizer (a re-arm, or a quadplane side starting to fly)
  ends its autotune stage as `ProbeStatus::Interrupted` and keeps it, with its buffer, until
  `stop_probe`, where it dropped the stage (#828). A supervisor fails the stage as interrupted
  either way.
- **Breaking:** `SensorFrame` has a `gnss` field, `SensorModelConfig` a `gnss` field, and
  `FusionNavConfig` its GNSS gate, noise floors, and antenna fields (#809); struct literals
  without `..Default::default()` add them.
- **Breaking (behavior):** `SensorModel` synthesizes a GNSS receiver by default
  (`SensorModelConfig::gnss`, `None` for none), so `FusionNav` flown in `Sensed` has a
  horizontal position and velocity, and `SensorStats` reads the satellite navigation row
  present (#809). The other sensors' noise is unchanged: the receiver draws its own sequence.

- `ArmBlockers` serializes as a list of `ArmBlocker` names in a human-readable format (JSON:
  `["EstimatorTilt"]`, #804), and as its bits in a compact one, so the link's wire is unchanged.
  `ArmBlocker` gets serde under the `serde` feature.
- **Breaking (behavior):** a search's result below its start (the start backed off by
  `margin`) may settle slower than the baseline by start ÷ result on top of
  `Acceptance::settling_ratio`, and a complete verify that fails `Acceptance` against a
  baseline that met the criterion is judged once more against the start gains flown again
  right after it (`test.pairs` pairs); a recheck that misses the criterion holds the verify to
  the criterion, as a failing baseline does. The design search kept `quad_x`'s pitch rate design as
  worse under the combined perturbations on 3 of 12 noise seeds: a 0.9 back-off settles
  1.10–1.15 times slower by design, and under a trim the baseline, flown before the bracket,
  isn't comparable to the verify after it (#761). `AutotuneEvent::StageDone::baseline` reports
  the start's steps flown again when the verify was judged against them.
- **Breaking (behavior):** the plane design holds the roll feedforward to a rate step on a wing
  that rolls into its turns (#640). The wing fit adds a roll-in (`WingModel::roll_in_per_s2`,
  roll acceleration per rad of bank), which also moves its roll damping and control; where it
  is above 0, the design lowers FF for each P and I until the model's 8°/s step ends within 5%
  of its target and rejects P and I that end past it on no FF, and each verify nudge takes the
  FF for its P and I. On damping over control alone the sim quadplane at 4–6× its yaw-rate roll
  moment ended rate steps 1.15–1.33; now 1.04–1.07.
- **Breaking (behavior):** the wing fit lags its roll-in (#769): a roll-in above 0 is refitted
  on the bank through each of a grid of lags (0–0.6 s), and the lag that lowers the simulated
  rate's residual 5% below the bank's own kept (`WingModel::roll_in_lag_s`); the design's model
  flies it. The sim eXplora's model ended 8°/s rate steps 1.05 where it flew 1.105–1.147; from
  its own gains, a third, and three times them it now fits 8.6–16.5/s² over 0.3–0.4 s, and its
  designed gains fly them 1.026–1.029 against the model's 1.032–1.052. Wings whose roll-in
  isn't above 0, or whose lag doesn't clear the 5% (the sim quadplane, the sim and X-Plane
  Alias, RealFlight's Titan Cobra), fit as before.
- **Breaking:** `WingModel` gains `roll_in_per_s2` and `roll_in_lag_s` (#640, #769), and
  `WingDesignConfig` gains `rate_step_radps`, `rate_step_s`, and `rate_step_max_overshoot`
  (#640): struct literals need them. `PlaneDesignPlan::for_plane` sets them from
  `PLANE_RATE_STEP` and `PLANE_MAX_OVERSHOOT`.
- **Breaking (behavior):** the plane design raises I by half on a pair whose steps end close
  together but either short of its target by more than three quarters of the settle band,
  ahead of a clip's time constant and a slow rise's P raise, as it does for steps that end
  apart. The sim Alia 250's pitch design from three times its gains raised P and τ instead
  through eight pairs ending 0.90–0.94 both ways and failed `Unverified` at a roll rate I
  of 1.2 and above; it now converges from 1.0 to 3.0 (#698).
- **Breaking (behavior):** `CopterStabilizerConfig::thrust_curve_exponent` defaults to 0.5
  (`DEFAULT_THRUST_CURVE_EXPONENT`, param `STAB_THR_EXPO`), not 2 (#360). Props' thrust goes as
  the motor command squared (RealFlight's QuadCopterX: command^1.85), so the square root makes
  thrust linear in the setpoint; 2 made it go as setpoint⁴, and the altitude loop answered about
  4× harder at hover and far softer near idle. An airframe left on the default hovers at a new
  `hover_thrust`, (hover motor / thrust factor)², and its altitude loop answers at a quarter
  of the strength at hover unless its altitude gains rise 4×; one tuned on 2 sets it. Low
  piloted throttles run the motors harder: a stick at `idle_throttle` (0.05) now gives motor
  about 0.20 rather than 0.002, so joystick feel near idle changes.
- **Breaking:** `TelemetryRecord` and `testing::RecordedTick` gain `tick` and `time` (#407);
  struct literals must set them.
- **Breaking:** `TelemetryRecord` carries `elapsed`, the measured time since the previous tick
  started, and `armed`, the loop's arm gate this tick (#81, #190); struct literals need both.
  `FlightLoop::step` records `elapsed = dt`.
- **Breaking (behavior):** a copter crossing to a waypoint at the known ground's height descends
  along the straight line from where the leg began to a quarter of the leash over the ground at
  the waypoint, never below that, where it dropped to that height at once (#726). A fast leg
  now crosses clear of the ground: on the sim, alia250_hover met the ground 91 m short of a
  100 m leg at 8.8 m/s and never idled, and quad_x skimmed it at 0.08 m.
- **Breaking (behavior):** waypoint and land flight idle on the ground (#395), as altitude
  hold does: a descending target the vehicle doesn't follow for 1 s, a quarter of the leash
  below it, lands it, and the setpoint idles at zero thrust until a climb is asked for. Armed
  on the ground under a waypoint at or below it, the motors idle; one more than a quarter of
  the leash above lifts off at once. From the air, a waypoint at the known ground's height
  (within a quarter of the leash of it either way; the known ground is where guidance was
  last primed on the ground, at arming, or last read landed) lands the vehicle there too
  (#717): once within `GroundConfig::landing_radius_m` across (param `GUID_GND_RAD`, 1 m),
  its target aims half a leash below that ground, descending at the land speed; further out
  it holds a quarter of the leash over the ground. Altitude-hold,
  waypoint, and land flight share the reading, which a VTOL's guidance pauses outside hover. A
  land its commander disarms (`TouchdownDetector`) still disarms first, 1 s after the descent
  stops; one held armed (a link's) idles 1.4 s after touching the ground on the sim.
- **Breaking (behavior):** `CopterStabilizer` holds its integrals at ground idle and keeps them
  out of the moments, where it cleared them (#397, #443): the yaw trim a flight built carries
  to the next liftoff without disarming (QuadCopterX's yaw on the sim: a 0.9° heading swing at a
  second altitude-hold liftoff, against 3.2°), and no trim pushes into the ground. The first
  liftoff after arming starts the I terms from zero; `yaw_trim` carries a yaw trim there (#712).
- **Breaking (behavior):** an idle setpoint's heading follows the vehicle's (#443): the
  heading loop asks no yaw moment on the ground, and the next liftoff holds the heading the
  vehicle landed at. At idle, including a piloted throttle chopped in the air, the yaw stick no longer slews the
  heading target.
- **Breaking:** `TelemetryRecord` and `testing::RecordedTick` gain `landed` (#395): struct
  literals add it.
- **Breaking:** `CopterGuidanceConfig::altitude_hold` (#441): struct literals add it (or
  `..Default::default()`).
- **Breaking:** `BodyRateControllerConfig::yaw_trim` (param `STAB_RATE_TRIM_Z`, #712): a steady
  yaw moment the rate loop adds in flight and leaves out at ground idle, the airframe's yaw trim,
  0 by default. Priming zeroes the I terms and keeps it, so the first liftoff after arming
  starts from the trim instead of building it in the I term (QuadCopterX's yaw on the sim: a
  1.0° heading swing at the first altitude-hold liftoff, against 4.1°). Struct literals add it
  (or `..Default::default()`).
- **Breaking (behavior):** `WingDesign` takes the passing cell deepest along P plus deepest
  along I, where it took the one deepest in every direction at once. On the X-Plane Alia 250's
  roll that pick tied along a band of P and took its first cell, designing P 0.005 to 0.482
  over fits 10% apart; it now designs 0.038 to 0.105. Designed P and I move on every
  airframe (#694).
- **Breaking (behavior):** a plane design's verify steps pass on a rise up to
  `PLANE_VERIFY_RISE_MARGIN` (1.1) past the design's `rise_per_time_constant`, where they
  needed the limit itself, and raise P only past that. The design holds its model to a first
  order's own rise, and on the X-Plane Alia 250's pitch three pairs failed at 2.21–2.36 time
  constants while P went from 0.8 to 3.66 (#694).
- **Breaking:** `PlaneDesignPlan::verify_rise_margin`, at least 1 (#694).
- **Breaking (behavior):** `WingIdentifyProbe` refines an axis fitted without angle of
  attack (roll): its damping and control, to the rate simulated from the moments, at the lag
  and delay the fit on the rate's change picks. X-Plane's noisy roll rate biased that fit: the
  Alia 250's three recorded roll windows read feedforward 2.09 to 3.12, 2.80 to 3.17 refined
  (#694).

### Fixed

- **Breaking (behavior):** a waypoint or land descent no longer speeds up while the thrust
  floor (`ThrustLimits::min_thrust`) holds the altitude loop's thrust up (#814). Its target sped
  away from a vehicle the floor held up, pulled from its leash, and the altitude loop balanced
  that pull only by sinking past the target's speed: the sim tailsitter, handed over climbing,
  sank 3.69 m/s against a 3 m/s `max_descent_mps` with a floor at 0.95 of hover thrust, and
  3.12 m/s with the fix. Airframes with no floor fly as before.
- **Breaking:** a plane design stage runs a fit or verify step that a slow host stopped again
  up to `PlaneDesignPlan::max_stalled` in a row, the plane step tests' stall budget (10), where
  it failed `Stalled` at 3 (#777). RealFlight's 0.5 s dips every 2–5 s stopped three Titan
  Cobra pitch verify steps in a row on two of four design runs. A `PlaneDesignPlan` built
  field by field needs the new field.
- **Breaking (behavior):** a breach while a held design candidate starts, with the committed
  gains still recovering from the last candidate's, no longer ends the hold (#799): the
  committed gains fly until the vehicle is back inside the envelope, then the candidate goes in
  again; still outside on them after `recovery_s`, the stage fails on the breach. Each held
  candidate went in while the wing was still past the limit, breached on its first tick, and
  the stage burned every verify pair in as many ticks and failed `Unverified`.
- **Breaking (behavior):** `PlaneDesignPlan::for_plane`'s pitch verify steps are the step
  test's, held within the airspeed room (#799): 2.35 s on the Titan Cobra, 4 s on the other
  airframes. The design's model still steps the full 4 s (`WingDesignConfig::step_duration_s`),
  since on a window cut to the room no model settles at the slowest time constant and every
  design failed `NoWingDesign`. Held 4 s, RealFlight's Cobra nose-down verify steps peaked
  0.34–0.54 m/s under its 18 m/s maximum; on the sim at the Cobra's airspeed room the design
  passed the maximum through slow stretches and failed `Unverified`.
- **Breaking (behavior):** `StepTestPlan::plane`'s pitch step is held no longer than a dive at
  its angle takes to gain, on gravity alone, the airspeed between the config's trim and its
  maximum (#787): 2.35 s on the Titan Cobra (14 and 18 m/s), 4 s on the other airframes. Held
  4 s, its 10° nose-down steps peaked 0.1–0.5 m/s under 18 m/s, and one started above trim,
  after a slow host stopped six in a row, passed it and failed the stage `AirspeedHigh`.
  `PlaneEnvelope::validate` rejects a `max_airspeed_mps` at or below
  `settle_airspeed.trim_mps`, and `Supervisor::new` checks the envelope before the plan, so a
  config without airspeed room fails on its maximum airspeed.
- **Breaking (behavior):** `CopterGuidance` starts no touchdown hold while the vehicle crosses
  at `GroundConfig::max_horizontal_mps` or faster (param `GUID_GND_XY_SPD`, 1.5 m/s, PX4's
  `LNDMC_XY_VEL_MAX`) (#720). A fast leg down to a low waypoint, which the vehicle can't follow
  at full tilt, read as held up by the ground and idled the motors in the air. Once the hold
  has started, wind sliding a landed vehicle faster doesn't end it, and an unknown horizontal
  speed doesn't block a touchdown.
- **Breaking (behavior):** `HoldCommander`, and `AutotuneHold` with it, holds the height of a
  vehicle with no horizontal position, such as one flown on `ComplementaryFilter` (#715). It waited for a full position
  before it held anything, so on a lost link such a vehicle flew hover thrust and climbed or
  sank by however far that was off.

## [0.3.0] - 2026-11-12

### Added

- `StagePlan::large_copter_design_search`, `DesignPlan::large_copter`,
  `LARGE_COPTER_LOOP_SHAPING`, and `LoopShapingConfig::cancel_lag`: the design search for a
  full-size multirotor, designing rate P without D (P reaches the phase margin through the
  motor lag), then the large-copter search. On the sim's Alia 250 it tunes every loop to within
  4% of the step search's rate P. The copter design search instead designs rate P 28.6 with D
  4.9; its search, capped at P 3, keeps that D and never settles. `cancel_lag` is `true` in
  `COPTER_LOOP_SHAPING`, as the design was (#572).
- `Maneuver::pause`: zero body rate at cruise thrust for a time, centered rate sticks on rates
  alone (#630).
- `CopterStabilizerConfig::gyro_notch` (`controllers::NotchConfig`; params `STAB_NTCH_HZ`,
  `STAB_NTCH_BW`, `STAB_NTCH_ATT`): a notch on the roll and pitch rates ahead of the gyro
  low-pass, for one vibration tone, in ArduPilot's fixed harmonic notch form (center, width,
  depth). Off by default. `controllers::GyroFilters` is the chain the rate loop flies, and
  `CopterStabilizerConfig::gyro_filters_on` gives an axis's (#597).
- **Breaking:** `TecsConfig` fields for the total energy control's fixed time constants and
  underspeed latch, with params and the old values as defaults (#622): `underspeed_share`
  (`PGUID_USPD_SHARE`, 0.9), `height_demand_time_constant_s` (`PGUID_HDEM_TC`, 3 s),
  `airspeed_rate_time_constant_s` (`PGUID_ASPD_RT_TC`, 0.5 s), `kinetic_rate_high_pass_s`
  (`PGUID_KE_HPF_TC`, 1 s), and `guidance::plane::DEFAULT_*` consts for each; struct literals
  add them or end in `..Default::default()`.
- **Breaking:** quadplane transition pitch and off-nose cut as config fields, with params and
  the old values as defaults (#623): `LiftTransitionConfig::forward_pitch_max_rad`
  (`TRAN_FW_PIT_MAX`, 3°; twice it plus 2° on the lift ramp, as ArduPilot's `Q_TRAN_PIT_MAX`),
  and `OffNoseSpeedConfig::free_rad` (`OFFNOSE_FREE`, 20°), `full_rad` (`OFFNOSE_FULL`, 160°; at
  or below `free_rad`, a step to the whole cut), and `tail_first_divisor` (`OFFNOSE_DIV`, 3),
  with `guidance::vtol::DEFAULT_*` consts for each; struct literals add them or end in
  `..Default::default()`.
- **Breaking:** `WindConfig` fields for the wind estimator's fixed limits, with params and the
  old values as defaults (#624): `initial_sd_mps` (`GUID_WND_INIT_SD`, 10 m/s), `gate_sigma`
  (`GUID_WND_GATE`, 5), and `max_axial_speed_mps` (`GUID_WND_AX_SPD`, 1 m/s), with
  `estimation::wind::DEFAULT_*` consts for each; struct literals add them or end in
  `..Default::default()`.
- `commanders::TouchdownConfig` (#625): the touchdown detector's stopped band `stopped_mps`
  (0.1 m/s, below `DESCENDING_MPS`) and hold `hold_s` (1 s), with `DEFAULT_STOPPED_MPS` and
  `DEFAULT_TOUCHDOWN_HOLD_S`; `TouchdownDetector::new` takes one, `FailsafeConfig::touchdown`
  and `WaypointFollower::with_touchdown` set it.
- Controller limits as config fields, the old values as defaults (#626):
  `AltitudeControllerConfig::integration_band_m` (`GUID_ALT_IBAND`, 1 m),
  `LateralControllerConfig::braking_share` (`GUID_LAT_BRK_SHR`, 0.7), and
  `tuning::autotune::Settle::max_speed_mps` (0.2 m/s; the plane autotune ignores it), with
  `controllers::DEFAULT_INTEGRATION_BAND_M` and `DEFAULT_BRAKING_SHARE`, and
  `tuning::autotune::DEFAULT_SETTLE_SPEED_MPS`.
- `FlightLoop::setpoint`: the setpoint guidance gave the stabilizer on the last tick (#539).
- Plane autotune (#534): `PlaneStabilizer` hosts probes on its roll and pitch rate and angle
  loops (`stabilizers::plane::PlaneLoop`, `PlaneAxisGains`), as do `TailsitterStabilizer` and
  `QuadPlaneStabilizer` on their plane side. `tuning::autotune::PlaneAutotune` runs plane
  stages within a `PlaneEnvelope` (bank, pitch, rate, sink, airspeed band, and a settle on a
  steady airspeed near trim, `AirspeedSettle`): a step test (`StagePlan::plane_step_test`,
  `StepTestPlan::plane`) or a design (`PlaneMethod::Design`, `PlaneDesignPlan`,
  `StagePlan::plane_design`), which fits each axis in flight (`tuning::WingIdentifyProbe`,
  `WingModel`, `ProbeConfig::IdentifyWing`, `Measurement::Wing`), designs its rate gains and
  time constant on the fit (`tuning::WingDesign`, `WingDesignConfig`), and checks them on
  attitude pairs. `commanders::PlaneTuneHold` flies the attitude hold the probes ride on,
  trimming pitch for airspeed and thrust for height, turns back between probes, and recovers
  to a hover or wings level. `AutotuneAbort::is_breach` and `Unverified`,
  `DesignError::NoWingDesign`, `Supervisor::set_maneuvering`, `LoopSignals::alpha_rad`.

### Changed

- **Breaking (behavior):** the plane design raises I by half on a pair whose two steps end
  more than three quarters of the settle band apart, ahead of a slow rise's P raise: a steady
  moment holds one short and the other past, which P doesn't remove. The sim Alia 250's pitch
  design now converges whatever roll gains it flies on, where raising P clipped its nose-up
  steps until it failed `Unverified` (#688).
- **Breaking:** `LoopShapingConfig` has a new field, `cancel_lag`: a struct literal without
  `..COPTER_LOOP_SHAPING` adds `cancel_lag: true` to design as before (#572).
- **Breaking (behavior):** a search whose start and verify both miss the criterion keeps the
  verified gain when its steps overshoot and bounce back no more than the start's, instead of
  the fallback (`Outcome::Tuned`): a start that also misses is no better to fall back to than
  a result that flies closer (#680).
- **Breaking (behavior):** `COPTER_YAW_RATE_STEP` (and `COPTER_YAW_RATE_TEST_STEP`, built on
  it) is filtered at 10 Hz, as ArduPilot filters a yaw twitch (`AUTOTUNE_Y_FILT_FREQ`), and
  `SearchPlan::copter_yaw_rate` confirms a bracket point on 3 passing pairs. Under gyro noise
  the yaw search no longer reads noise as overshoot, and it lands within the step spec on the
  sim's 5 noise seeds. On fast-yaw frames it picks a higher P (sim `racer` 0.91 → 1.18) (#604).
- **Breaking:** `IdentifyConfig` has a `noisy: Option<IdentifyExtension>` field, how a
  window that reads noisy goes on exciting (amplitude and whole length); struct literals add
  it (`None` keeps the old behavior). `COPTER_IDENTIFY` extends a noisy window to 8 s at
  1.4 rad/s (#603).
- **Breaking (behavior):** `IdentifyProbe` fits a noisy window on the recorded moment through
  a grid of lags and half-tick delays, both sides integrated, at the delay with the least
  residual, so gyro noise in the moment no longer reads as the airframe: under the sim's gyro
  noise with 10 ms of delay the fit reads 3–4 ticks where it read 1, and designs rate P within
  0.88–1.08× the noise-free design's, against 2–2.9×. A quiet window (the least-squares fit
  leaving at most 0.017 rad/s unexplained, as on RealFlight's) keeps the least-squares fit and
  the 3 s window unchanged. The probe records its window, up to 8.2 s (26 KB), and fits once
  at the end (#551, #603).
- **Breaking:** `controllers::lateral::BRAKING_SHARE` is renamed `DEFAULT_BRAKING_SHARE`, the
  default of `LateralControllerConfig::braking_share`; `AltitudeControllerConfig`,
  `LateralControllerConfig`, and `tuning::autotune::Settle` have new fields, so struct
  literals add them or end in `..Default::default()` (`Settle` has no default: add
  `max_speed_mps`) (#626).
- **Breaking:** `FailsafeConfig` has a `touchdown` field (`TouchdownConfig`): struct literals
  add it or end in `..FailsafeConfig::default()`. `touchdown::STOPPED_MPS` and
  `TOUCHDOWN_HOLD_S` are renamed `DEFAULT_STOPPED_MPS` and `DEFAULT_TOUCHDOWN_HOLD_S`, and
  `waypoint::PLANE_ALTITUDE_ACCEPTANCE_M` is renamed `DEFAULT_PLANE_ALTITUDE_ACCEPTANCE_M`
  (#625).
- **Breaking:** `estimation::wind::INITIAL_SD_MPS` is renamed `DEFAULT_INITIAL_SD_MPS`, the
  default of `WindConfig::initial_sd_mps` (#624).
- **Breaking:** `CopterGuidance`'s fixed limits are `CopterGuidanceConfig` fields, with params
  and the old values as defaults (#621): `stick_yaw_rate_radps` (`GUID_STICK_YAW`, 1 rad/s),
  `idle_throttle` (`GUID_THR_IDLE`, 0.05), `heading_yield_rate_radps` (`GUID_YAW_YLD_RT`,
  0.1 rad/s), `altitude_leash_m` (`GUID_ALT_LEASH`, 1 m),
  `wind_heading_from_wind_rad` (`GUID_WND_HDG_OFF`, 80°), `wind_heading_max_sd_rad`
  (`GUID_WND_HDG_SD`, 15°), `wind_heading_deadband_rad` (`GUID_WND_HDG_DB`, 10°),
  `airborne_height_m` (`GUID_WND_AIR_HT`, 1 m), and `feedforward_hold_band_mps`
  (`GUID_WND_FF_BAND`, 0.3 m/s). `guidance::copter::IDLE_THROTTLE`, `ALTITUDE_LEASH_M`, and
  `AIRBORNE_HEIGHT_M` are renamed `DEFAULT_IDLE_THROTTLE`, `DEFAULT_ALTITUDE_LEASH_M`, and
  `DEFAULT_AIRBORNE_HEIGHT_M`; a `CopterGuidanceConfig` struct literal needs the new fields
  (or `..Default::default()`).
- **Breaking (behavior):** hover guidance with a drag model (`GUID_WND_BCOEF`/`MCOEF`) feeds
  a leg's drag forward: the drag the commanded velocity meets through the estimated wind, once
  it exceeds 0.3 m/s. The lateral I term then trims only the wind, and hover legs stop
  on their waypoint instead of overshooting by the drag the I learned on the way: the sim
  eXplora's 25 m legs overshot 1.0–2.5 m, now at most 0.25 m (#609). The RealFlight eXplora
  (`explora_vtol`) has a drag model, so it flies its legs differently.
- **Breaking:** `tuning::Tunable` is generic over the loop type (`Tunable<TunedLoop>` for a
  copter's loops) instead of naming it as `Target`, so a VTOL stabilizer hosts both sides'
  probes; on a VTOL, name the side (`Tunable::<TunedLoop>::probe(&stabilizer)`). The
  supervisor is `Supervisor<K: Side>`, with `Autotune` the copter's
  (`Supervisor<CopterSide>`); `StagePlan`, `AutotuneEvent`, and `AutotuneStatus` take the
  side's types, defaulting to the copter's (#534).
- **Breaking:** `tuning::LoopSignals` gains `alpha_rad` (0 outside a wing's pitch axis);
  `ProbeConfig`, `Measurement`, `AutotuneAbort`, and `DesignError` gain variants (#534).
- **Breaking (behavior):** a VTOL stabilizer's hover probe is interrupted when the setpoint
  leaves the hover side (a plane setpoint or a transition's blend), where it flew on before
  (#534).
- **Breaking:** `tuning::design_rate` and `design_angle_p` take the stabilizer's
  `GyroFilters` in place of the gyro cutoff (`GyroFilters::low_pass(cutoff_hz)` for the old
  call), so a design models the notch too; `CopterStabilizerConfig` gains `gyro_notch` (#597).
- **Breaking:** `IdentifyAbort::Saturated`: a window whose moments mostly sit at the rate
  loop's limit while the least squares leaves it noisy is no longer fitted. A design stage
  answers it on a rate loop by lowering its start, every gain ÷ 1.6, and fitting again at
  once, without waiting for the settle, up to eight times (#551, #598, #673). `IdentifyAbort`
  is now `#[non_exhaustive]`.
- **Breaking:** `BodyRateControllerConfig::max_integral` and `yaw_max_integral` (params
  `STAB_RATE_IMAX`, `STAB_RATE_IMAX_Z`) are the most moment the rate I terms hold, in
  normalized moment, not a limit on the integrated error in rad: the rate loop integrates
  `I·e·dt`, as ArduPilot's `AC_PID` and PX4's `RateControl` do. To keep what a config held,
  set the new value to its I gain × the old one; a value above 1 (as a saved 1 rad or 5 rad
  would read) fails validation (#374).
- **Breaking (behavior):** the rate I limits default to 0.5 of moment (ArduPilot's
  `ATC_RAT_*_IMAX`), not 1 rad and 5 rad: at the default gains the roll and pitch I terms
  hold 0.5 of trim, not 0.03; the yaw term holds 0.5, as before at the default yaw I. A change
  of rate I gain keeps the I term, as before, and an I gain of 0 drops it (#374).
- **Breaking (behavior):** the autotune's settle (`Envelope::settle`, a step plan's
  `COPTER_STEP_SETTLE`) reads roll and pitch from the attitude target guidance holds, a
  position hold's lean included, as ArduPilot's level check does
  (`AC_AutoTune::currently_level`), and waits for the vehicle to stand still over the ground
  (under 0.2 m/s); the envelope still reads tilt from level. The eXplora in RealFlight leans
  3.4° in calm air to hold its position, past the step settle's 2.5°, so no step started
  (#539).
- **Breaking (behavior):** `StagePlan::copter_design_search` searches yaw rate right after
  the designs, before the roll and pitch searches (index 4 of 9, not 8): a yaw start that
  rings spoiled their steps (#552).
- **Breaking (behavior):** a search whose start won't settle within
  `Envelope::settle_timeout_s` lowers it by its `factor` and commits it
  (`AutotuneEvent::Lowered`) instead of failing `NotSettled`, again at each timeout, up to
  eight times and down to its `min` (#552, #598).
- **Breaking (behavior):** `Acceptance::default` keeps a search's result whose steps settle up
  to 1.2 times the baseline's, not 1.1: under gyro noise a verify that overshoots within the
  overshoot margin of its start still settles up to 1.14 times slower, and the search kept its
  start as worse (#672).

### Fixed

- `WingDesign` designs a stiff axis (a wing's pitch) fitted with damping at or below 0 as
  undamped, with no feedforward, instead of failing: the sim eXplora's barely damped pitch
  fitted −0.72/s from three times its gains and the plane autotune stopped on
  `NoWingDesign` (#618).
- Plane design (#635): an attitude pair that overshoots and keeps more than half of it raises
  I, as a sag does, instead of slowing the time constant; one that swings back but still ends
  more than half the overshoot limit past raises both. A wing that rolls into its turns held
  30° steps 2–13% past and failed `Unverified` (RealFlight's Titan Cobra).
- Plane design (#537): a pair that holds or ends past its target doubles I, where a sag raises
  it by half. The X-Plane Alia 250, which rolls into its banks, ended 20° roll steps 9–22%
  past through all eight pairs as I climbed from 0.01 to 0.85, and failed `Unverified`.
- **Breaking (behavior):** the wind estimator counts each measurement by the drag's slope at
  the air its estimate predicts (or the measured air, if steeper), takes bluff drag on the
  airspeed with the climb counted in, and skips ticks climbing or sinking faster than 1 m/s.
  With a ballistic coefficient set, a wrong estimate in still air now comes back instead of
  staying: the sim tailsitter read −0.60 m/s in calm air after its takeoff, now −0.14 m/s
  (#608). Momentum drag alone estimates as before, apart from the climb skip.
- A rate step stage holds the integral of the angle or heading loop over the stepped rate
  loop: the step tilts the vehicle away from that loop's setpoint, and integrating it wound
  the loop up for the handoff. On the sim's `quad_x` at angle P 2 and I 0.25, the vehicle
  didn't settle within 10 s after a large rate step (#579).

## [0.2.0] - 2026-10-30

### Added

- `Tunable::probe_frame`: the frame a stabilizer's probed loops fly in (identity by default;
  `View` and `TailsitterStabilizer` report their view). `Autotune` reads its envelope and
  settle in it, so it runs on a tailsitter hovering nose up in its view, where it used to
  read 90° of pitch and fail every stage `Tilt` (#321).
- `StagePlan::large_copter_search`, `SearchPlan::large_copter`, `Envelope::large_copter`, and
  `LARGE_COPTER_RATE_STEP`, `LARGE_COPTER_TILT_STEP`, `LARGE_COPTER_MAX_SATURATED_S`: the step
  search for a full-size multirotor, on 0.2 rad/s rate steps over 1.5 s and 5° angle steps
  over 2.5 s, keeping the start's rate I, waiting 30 s to settle. It tunes the Alia 250's sim
  model, where the design search doesn't yet (#351, #572). `StepTestPlan::large_copter` and
  `StagePlan::large_copter_step_test` step-test on the same steps (#540).
- `StepSummary::overshoot_past_end`: each step's peak past where it ended, or past the step
  when it ended short (#564).
- `Autotune::set_state_stale`: while the host holds a stale vehicle state (a simulator link
  down), every tick is a freeze, probes stop as stalled, and settles and holds wait; past
  `Envelope::max_stale_s` (2 s) the stage fails `AutotuneAbort::HostFault`. **Breaking:** the
  new `Envelope` field and `AutotuneAbort` variant (#309).
- `Autotune::abort` ends a run from outside, as a breach would (the config as of the last
  kept stage, the probe stopped, `StageFailed`) (#309).
- `controllers::RATE_I_PER_P`: the copter rate I's share of P (#374).
- `controllers::YAW_RATE_I_PER_P`: the copter yaw rate I's share of P, 0.3 (#558).
- `StagePlan::copter_design_search` (#518): the copter autotune as a step search from a
  loop-shaping design. Roll and pitch rate, then angle, each fitted and designed
  (`Method::Design`, `DesignPlan`), then each loop's P searched by steps from its design
  (`SearchPlan::copter`). On the sim it tunes every copter airframe, clean
  and with 10 and 25 ms of actuator delay, from low and ×3 starts, in 152–380 s of simulated
  time, against the step search's 308–693 s on the rows that search passes.
  `AutotuneAbort::Design` reports a fit the design can't use, and `Outcome::Designed` a
  design stage's gains, which a failure puts back until the loop's search finishes.
  A design flies only once the vehicle holds the settle about its axis on it; one that
  rings (`AutotuneEvent::Unsettled`) or breaches the envelope is fitted again.
  `TunedLoop::inner` and
  `outer` name the rate loop under an angle loop and the angle loop over a rate loop.
- `tuning::design_rate` and `design_angle_p` (`LoopShapingConfig`, preset
  `autotune::COPTER_LOOP_SHAPING`) (#517): rate and angle gains from an identified
  `RateModel` by loop shaping. Rate D/P at the fitted motor lag and P for a 65° phase margin;
  angle P for a 65° margin on the angle loop, within the angle search's range. On the sim the
  designed gains meet the step spec on every copter airframe, clean and with 10 and 25 ms of
  actuator delay. `RateModel::response` gives the model's frequency response.
- `tuning::IdentifyProbe` (`ProbeConfig::Identify`, preset `autotune::COPTER_IDENTIFY`) (#516):
  fits a rate axis's `RateModel` (motor lag, delay, angular acceleration per unit moment) from
  a square wave added to its rate setpoint (0.7 rad/s, PX4's `MC_AT_SYSID_AMP`), every loop
  closed, in `f32` and fixed memory; an angle stage's fit runs on the rate loop under it
  (#561). On the sim, 3 s per axis recovers each copter's motor lag within 1% and its actuator
  delay, from low and ×3 starting gains. On the Titan Cobra in RealFlight roll fits 23 rad/s²,
  where a 4° wave on the angle setpoint fit 11 (#561).
- `TableMixer::config()`: the thrust factor and yaw ratio a mixer scales by, so a copter
  wiring can mix a quadplane's lift rotors at its config (#438).
- `Autotune::set_host_slow` (#438): while the host runs slow (its ticks further apart than
  their `dt`), the running probe stops at once and runs again later, counted as stalled, and
  settling waits without timing out. RealFlight runs at about 120 Hz for minute-long stretches,
  where a 63-tick rate step held for its ticks tilted twice as far (an autotune failed on
  `Tilt`) and settles timed out (`NotSettled`).
- `AutotuneEvent::Stalled` reports a probe the host's timing spoiled: stopped by
  `set_host_slow` (no measurement) or finished across a `note_stall` (its untimely
  measurement).
- `LateralControllerConfig::brake_mps2` (`GUID_LAT_BRK`, default 0: off): with shaping off
  (`GUID_LAT_ACC` 0), the position loop slows toward a waypoint along the braking curve at
  this deceleration instead of in proportion to the distance, which starts braking only
  `2 · v` out (#488). On the sim, uncapped 300 m quadplane legs that overshot 12–20 m stop
  within 1.9 m at 1.5 m/s².
- `WaypointFollower::with_wait_for_altitude`/`set_wait_for_altitude` (off by default), for
  wing-borne legs (#451): a waypoint reached or passed outside the altitude acceptance is
  emitted without a velocity until within it, then advanced past, so plane guidance loiters
  around it (PX4's fixed-wing behavior) instead of flying the line through it on and away. On
  the sim, a leg climbing steeper than `airframes::plane()` can stays within 52 m of its
  waypoint until at altitude, where it flew 390 m past it.
- `WaypointFollower::route_end` reports what the follower does after the last waypoint.
- `TecsConfig::pitch_integrator_gain` (`PGUID_PTCH_INTEG`, default 0.2): the pitch loop's
  integral gain, apart from the thrust loop's, as PX4 splits `FW_T_I_GAIN_PIT` and
  `FW_T_THR_INTEG` (#503, #505).
- **Quadplane back transition deceleration** (#496): `LiftTransitionConfig` gains
  `back_decel_mps2` (`TRAN_VT_DEC`, 2 m/s²) and `back_decel_i` (`TRAN_VT_DEC_I`, 0.1),
  PX4's `VT_B_DEC_MSS` and `VT_B_DEC_I`. `QuadPlaneGuidance`'s back transition pitches the
  nose up, on both sides, while it slows less than the target, at most 0.3 rad; gain 0 keeps
  it level as before. On the sim the Alia's back transition from 45 m/s ends on speed in
  21 s, where at pitch 0 it reached its 28 s timeout at 17.7 m/s.
- **VTOL fallback below a plane minimum height** (#450): `TransitionConfig` and
  `LiftTransitionConfig` gain `plane_min_height_m` (`TRAN_FW_MIN_HGT`, off by default, as
  PX4's `VT_FW_MIN_ALT`). Plane flight below it falls back to copter through the back
  transition (a quadchute), reporting `ModeRefusal::BelowPlaneMinAltitude`, and a forward
  transition needs it to start. A quadplane's fallback gives its lift rotors all the lift at
  once, skipping the back ramp (#493). On the sim a plane leg sinking through 20 m hovers at
  most 3.3 m below it, and the Alia diving through it at 53 m/s 2.4 m below (7.0 m with the
  ramp); on `main` it flew into the ground.
- **Scripted maneuvers** (#342): `commanders::maneuver`.
  - A `Maneuver` is up to `MAX_SEGMENTS` (16) `Segment`s, `Copy` and fixed-size:
    `Segment::Rotate` holds a signed body rate about one `Axis` (`RateLaw::Constant`, or
    `RateLaw::Radius`, `V / R` each tick) until an angle has turned or a time has passed, at
    the maneuver's or the cruise `Thrust`; `Segment::Pause` holds zero rate. The angle is the
    attitude's twist about the axis, unwrapped, not Euler angles.
  - Catalog: `Maneuver::roll`, `Maneuver::loop_` (negative radius: outside),
    `Maneuver::doublet` (`+rate`, `−rate`, a `DOUBLET_PAUSE_S` pause, at cruise thrust: a step
    response in flight). `Maneuver::new` refuses out-of-range segments with `ManeuverError`.
  - `ManeuverRunner` flies one as `ControlInput::AbsoluteRate`, then a level
    `AbsoluteAttitude` recovery (`RecoveryConfig`), then hands back; `ManeuverConfig` sets the
    thrusts, the angle timeout, the path hold, and the recovery. `abort` recovers at once.
  - Each `Segment::Rotate` holds a `Path` (#481): a roll its line, a loop its circle, a
    doublet none (`Path::Free`). The runner steers back onto it with pitch and yaw rate, a PD
    on the error across the path (ArduPilot's scripted aerobatics, gains 2 and 2.8), plus
    half the lift a rolling wing loses on a line (`PathConfig`). On the sim, rolls lose at
    most 3.5 m (rates alone: 37 m) and loops 1.1 m (6.4 m).
- `PlaneRateControllerConfig::trim` (`PSTAB_RLL_TRIM`, `PSTAB_PIT_TRIM`, `PSTAB_YAW_TRIM`,
  default 0, #342): a per-axis moment added to the plane rate loop's output, scaled by the
  airspeed scale squared like the feedback (PX4's `TRIM_ROLL`/`_PITCH`/`_YAW`), in attitude
  and rate flight alike, so rate flight at zero rate holds the wing's steady moment.
  **Breaking:** a `PlaneRateControllerConfig` struct literal needs `trim` (or
  `..Default::default()`).
- `CopterGuidanceConfig::wind_heading_min_mps` (`GUID_WND_HDG_SPD`, default 0: off, #470):
  holding a waypoint or landing, a wind at least this fast, its direction known within 15° by
  the hover wind estimate, turns the heading to put the wingtip nearer the heading into the
  wind (the vehicle's `x` axis 80° off where it comes from, 10° short of square), at
  `heading_rate_radps`; a waypoint's
  `heading_rad` wins, and longer legs keep their heading until within
  `waypoint_yaw_min_leg_m` of the waypoint. **Breaking:** a `CopterGuidanceConfig` struct
  literal needs `wind_heading_min_mps` (or `..Default::default()`).
- **Hover wind estimate** (#473): `estimation::wind::{WindEstimator, WindConfig,
  WindEstimate}`.
  - It inverts a per-axis drag model (bluff-body `½ρv²/B` plus momentum `μv`, as ArduPilot's
    and PX4's drag fusion) to air velocity, and runs a two-state linear Kalman filter on world
    wind, each axis's noise scaled by the drag's slope.
  - `CopterGuidance` runs it while airborne, more than `AIRBORNE_HEIGHT_M` (1 m) above where
    it was primed on the ground, on ticks tilted no more than 45°. A tailsitter's hover view
    is its thrust frame. `TailsitterGuidance` and `QuadPlaneGuidance` pause it outside copter
    flight, and the quadplane while its pusher runs.
  - `CopterGuidanceConfig::wind` sets it: `GUID_WND_BCOEF_X/_Y`, `GUID_WND_MCOEF_X/_Y`,
    `GUID_WND_F_NSE`, `GUID_WND_P_NSE`. Off by default, as in both stacks.
  - `Guidance::wind` reports it (default `None`). `View`, `TailsitterGuidance` and
    `QuadPlaneGuidance` forward it, and `FlightLoop` puts it in `TelemetryRecord::wind`
    (and `RecordedTick::wind`).
  - `estimation::wind::specific_force_ned`: what an accelerometer reads, from the state.
  - **Breaking:** `TelemetryRecord` and `CopterGuidanceConfig` struct literals need `wind`.
- **Waypoint heading** (#470): `WaypointCommand::heading_rad`, a heading for copter
  waypoint flight to turn to at `CopterGuidanceConfig::heading_rate_radps` (`GUID_HDG_RATE`,
  default 60°/s, ArduPilot's waypoint yaw rate) instead of along the leg, never yielded; on a
  tailsitter it is the belly's direction. PX4 likewise flies a mission item's yaw over its yaw
  mode. **Breaking:** a `WaypointCommand` struct literal needs `heading_rad` (`None` keeps
  the old behavior), and a `CopterGuidanceConfig` literal `heading_rate_radps` (or
  `..Default::default()`).
- `view::tailsitter_rotation()` (#333): the tailsitter hover view's rotation, which
  `View::tailsitter` flies in, for showing hover attitude elsewhere (the bridge).
- **Waypoint yaw** (#452): copter waypoint flight turns the heading-hold target along each
  leg, from where the vehicle was when the waypoint began to the waypoint, at
  `CopterGuidanceConfig::waypoint_yaw_radps` (`GUID_YAW_SLEW`, default 60°/s, ArduPilot's
  and PX4's; 0 holds the heading), on legs longer than `waypoint_yaw_min_leg_m`
  (`GUID_YAW_MIN_LEG`, default 3 m), as ArduPilot's `WP_YAW_BEHAVIOR` and PX4's
  `MPC_YAW_MODE` face the next waypoint by default. Offboard position targets, flown as
  waypoints, turn too; land flight, sticks, and absolute attitudes' headings are unchanged.
  **Breaking (behavior):** on by default.
- **Heading yield** (#431): a waypoint heading stuck more than
  `CopterGuidanceConfig::heading_yield_rad` (`GUID_YAW_YLD_ERR`, default 30°) off its target,
  not yawing toward it, for `heading_yield_s` (`GUID_YAW_YLD_S`, default 1 s; 0: never) is
  yielded: the target follows the vehicle's heading until the waypoint changes, so a
  quadplane's fin turning it into the wind isn't fought. **Breaking:** a
  `CopterGuidanceConfig` struct literal needs the four new fields (or
  `..Default::default()`).
- **Off-nose speed** (#437): `guidance::vtol::OffNoseSpeed` (`OffNoseSpeedConfig`,
  `DEFAULT_OFF_NOSE_SPEED_MPS`) caps a quadplane's waypoint speed in copter flight while the
  nose is more than 20° off the bearing to the waypoint, as ArduPilot's quadplane
  (`get_scaled_wp_speed`): `speed_mps` (`OFFNOSE_SPD`, default 15 m/s; 0: off) divided by 1
  rising to 3 from 20° to 160°. `QuadPlaneGuidance` flies it on waypoints, so offboard position
  targets too. **Breaking (behavior):** on by default. **Breaking:** a `QuadPlaneGuidanceConfig`
  struct literal needs `off_nose` (or `..Default::default()`).
- `TableMixer::with_reversed_yaw()` and `MixRow::with_reversed_yaw()`: a preset for a model
  whose props spin the other way (the X-Plane Alia 250 on `quad_x` and `quadplane`, #351,
  #392); the mixer's servo rows keep their yaw.
- `TableMixer::quadplane_vtail()`: `quadplane` with two ruddervators in place of the elevator
  and rudder (pitch alike, yaw opposite ways); an A-tail flies it with its panels swapped (#433).
- **Lift+cruise guidance and stabilizer** (#391): `guidance::vtol::QuadPlaneGuidance`
  (`QuadPlaneGuidanceConfig`) flies a quadplane's hover on `CopterGuidance`, its plane flight
  on `PlaneGuidance`, and the transitions under a `LiftTransition` as a `Setpoint::Blend`
  (`BlendSetpoint`: hover and plane attitudes and the lift share). Forward, the hover side
  holds altitude while the pusher flies the plane guidance's thrust and both sides its pitch,
  within ArduPilot's transition limits; back, the pusher is cut. `stabilizers::vtol::
  QuadPlaneStabilizer` (`QuadPlaneStabilizerConfig`) flies hover setpoints on the lift
  rotors with the surfaces neutral, plane setpoints on the surfaces and pusher
  (`ControlOutput::cruise`), and a blend on both, the lift rotors weighted by their share.
  `LiftTransitionConfig` gains the pusher's `forward_thrust` and `pusher_slew_per_s`,
  `handoff_s`, and `roll_limit_rad` (`TRAN_FW_THR`, `TRAN_PSH_SLEW`, `TRAN_HANDOFF`,
  `TRAN_ROLL_MAX`).
- **Quadplane forward thrust** (#427): `guidance::vtol::ForwardThrust` (`ForwardThrustConfig`,
  `ForwardSplit`), ArduPilot's `Q_FWD_THR_GAIN`/`Q_FWD_PIT_LIM`: in copter flight on a
  waypoint or land, `QuadPlaneGuidance` holds nose-down pitch to the limit (default 3°) and
  flies the pusher on `gain · tan(pitch)` the hover asked for, as a `Setpoint::Blend` at lift
  share 1, so the wing isn't flown at negative α. `QuadPlaneGuidanceConfig::forward`; params
  `FWD_THR_GAIN` (default 0: off) and `FWD_PIT_LIM`, with metadata.
- **Lift+cruise transition** (#391): `guidance::vtol::LiftTransition` (`LiftTransitionConfig`,
  `LiftTransitionStep`), a quadplane's copter ⇄ plane state machine. Forward, the lift rotors
  hold hover until a valid airspeed reaches the gate (default 9 m/s), then their lift share
  ramps to 0 (5 s); without airspeed it times out to copter (15 s waiting). Back, the share ramps to 1
  (3 s), completing below a forward speed (5 m/s) or after 10 s. Params `TRAN_ASPD_MIN`,
  `TRAN_FW_RAMP`, `TRAN_TIMEOUT`, `TRAN_MIN_HGT`, `TRAN_VT_RAMP`, `TRAN_VT_SPD`,
  `TRAN_VT_TIMEOUT`, with metadata.
- **Lift+cruise mixing** (#391): `MixRow::pusher` (a forward motor flying the cruise thrust,
  not desaturated with the lift motors; `MixRow::is_pusher`) and the `TableMixer::quadplane()`
  preset (`quad_x` lift rotors on motors 0–3, pusher on 4, `plane` surfaces on servos 0–2).
  With `ControlOutput::cruise` set, servo rows fly its moments; without it, they fly
  `moments` as before and pushers stay stopped.
- Tailsitter back-transition sink guard (#343): `TransitionConfig::back_sink_limit_mps` and
  `back_sink_gain` (`TRAN_VT_SINK_LIM`, `TRAN_VT_SINK_GN`; default 1 m/s and 0.4 per m/s)
  raise the back ramp's thrust while it sinks, so a ramp too weak to hold the nose up doesn't
  stall and fall. Thrust saturation is flagged while it acts.
- `FlightLoop::vehicle()`, beside `commander()`, `guidance()`, and `stabilizer()` (#348).
- `TableMixer::plane()`: a conventional airplane preset (motor 0; servos 0 ailerons,
  1 elevator, 2 rudder), flown by the simulator's fixed-wing model (#348).
- `TableMixer::rows` and `MixRow::{roll, pitch, yaw}`: read a mixer table back, e.g. for a
  simulator that derives motor torques from it (#347).
- **Plane waypoint navigation** (#124): `PlaneGuidance` flies `Waypoint`s. It follows the
  leg's line with L1 (ArduPilot's lateral acceleration, from the ground velocity so a
  crosswind crab is flown), loiters clockwise around a waypoint with no leg, holds the
  waypoint's altitude with pitch (PI), and its `cruise_speed_mps` as airspeed with throttle
  (PI around cruise; cruise plus a climb share without airspeed). New `PlaneGuidanceConfig`
  fields and `PGUID_*` params.
- **Tailsitter wiring** (#124): `guidance::vtol::TailsitterGuidance` (hover guidance in the
  tailsitter view and `PlaneGuidance` under a `Transition`: the forward ramp on the hover side,
  the back ramp on the plane side, `Land` asks for copter, a roll past the limit cuts a
  transition short, a thrust blend at each handoff, and stick throttle held at cruise after
  the handoff into plane until the stick reaches it) and `stabilizers::vtol::TailsitterStabilizer`
  (each setpoint on its side, the incoming side primed). `Transition::cut_short`;
  `TransitionConfig` gains `forward_thrust`, `back_thrust`, `handoff_s`, `roll_limit_rad`;
  `Setpoint::with_thrust`.
- **Params** for the plane and transition configs (`PSTAB_*`, `PGUID_*`, `TRAN_*`, with
  metadata); the tailsitter composites chain their parts' tables.
- **Plane control** (#124): `stabilizers::plane::PlaneStabilizer` (PX4's fixed-wing
  structure: yaw-free attitude error over a time constant, level-turn feedforward on pitch and
  yaw rate faded past 70° bank, and `controllers::PlaneRateController`, a PI + feedforward rate
  loop scaled by airspeed with its integral held below minimum airspeed) and
  `guidance::plane::PlaneGuidance` (FBWA sticks, acro rate sticks, absolute attitude and rates,
  a wings-level placeholder for waypoints). New setpoints `Setpoint::Plane(PlaneSetpoint)` and
  `Setpoint::PlaneRate(BodyRateSetpoint)`; `PlaneRate` flies at any attitude (rolls, loops).
  `FlightModeReport::plane_only`; `ModeRefusal::RollError`.
- **Absolute rates** (#124): `ControlInput::AbsoluteRate(AbsoluteRateCommand)` (rad/s and
  thrust, a stream; `ControlMode::AbsoluteRate`) for maneuvers and offboard rates.
  `CopterGuidance` flies it as the new `Setpoint::BodyRate(BodyRateSetpoint)`, which
  `CopterStabilizer` tracks at absolute rates saturated to its full-scale rates.
- **`guidance::vtol`** (#181): `Transition`, the copter ⇄ plane state machine a VTOL
  guidance owns. It moves toward the requested `FlightRegime`, ramps a frame-free tilt target
  (the nose's angle from vertical) through `ToPlane`/`ToCopter`, completes on tilt (and a
  minimum airspeed when valid), flags the controller handoff, and refuses below a height
  above the arming point. A forward timeout falls back to copter until copter is requested;
  a back timeout completes. `ThrustHandoff` blends thrust across a handoff. Defaults follow
  ArduPilot's tailsitter (50°/s, 45°) and PX4's 15 s timeout. Not wired into a guidance
  yet (#124).
- **Flight regimes** (#181): `Command::regime` requests a `FlightRegime` (`Copter`, the
  default, or `Plane`) every tick, like `arm`; `Command::with_regime` sets it. Guidance owns
  the flown `FlightMode` (`Copter`, `Plane`, `ToPlane`, `ToCopter`) and reports it with an
  optional `ModeRefusal` as a `FlightModeReport` through `Guidance::flight_mode` (default
  `None`: copter only, recorded as `FlightModeReport::copter_only`, which refuses `Plane` as
  `Unsupported`). `TelemetryRecord::flight_mode` carries it; `View` forwards it.
- **`VehicleState::airspeed_mps`** (`Option<f32>`): speed relative to the air mass, `None`
  without air data; `valid_airspeed_mps` drops a NaN or negative reading. The conformance kit expects ground speed (still air) and passes a backend
  that reports `None`.
- **Autotune probes** (#149, #298): `Probe` excites and measures one loop inside the tick,
  fed the loop's `LoopSignals` and answering with the setpoint the loop runs on:
  `ProbeConfig::Step` (a `StepProbe`: holds a step for a fixed window and reports
  `StepMetrics`: overshoot, rise, settling, bounce-back, final value, clipped time;
  `StepSummary` aggregates them). It reports `ProbeStatus` and, when done, a `Measurement`. The `Tunable` trait (`start_probe`, `probe`,
  `stop_probe`), implemented by `CopterStabilizer` on a `TunedLoop` (roll/pitch/yaw rate,
  roll/pitch angle, or heading), hosts one; the loop is handed back, its I term kept and its
  derivative history cleared, when the probe finishes, on `stop_probe`, or when a rate tick interrupts an angle
  or heading probe. `prime` ends a probe. `FlightLoop` forwards the three calls, and adds
  `armed()`. `TunedLoop::gains`/`gains_mut` read or retune a loop's gains in a
  `CopterStabilizerConfig`.
- **`tuning::autotune::Autotune`** (#149, #298): executes a plan of stages between ticks
  (`StagePlan`: a `TunedLoop` and a `Method`; `Method::StepTest(StepTestPlan)` measures alternating steps and
  keeps the gains, repeating clipped or stalled steps (`Autotune::note_stall`) up to
  `max_invalid` and `max_stalled` in a row (`AutotuneAbort::Invalid`, `Stalled`);
  `Method::Search(SearchPlan)` finds the largest gain of one `Term` whose ± step pairs meet a
  `Criterion`, by bracketing and bisection from the start gains, and keeps it only if its
  verify flies no worse than a baseline on the start gains (`Acceptance`); rate P
  (`SearchPlan::copter_rate`, step overshoot) and angle P (`SearchPlan::copter_angle`, 5°
  steps: `COPTER_ANGLE_SEARCH_STEP`); a
  bracket point passes on `SearchPlan::confirm` pairs in a row; candidate gains fly only
  during their step, and an `Envelope` breach while they fly fails only the candidate (the
  committed gains get `Envelope::recovery_s` to recover); presets
  `COPTER_RATE_STEP`, `COPTER_ANGLE_STEP`, `COPTER_STEP_SETTLE`). Each stage's decisions run as a pure procedure; the executor settles
  before each probe (`Envelope::settle`, or the method's `Settle`), aborts on an `Envelope` breach (back to the last committed config),
  commits each stage's gains through `set_stabilizer_config`, and reverts to the starting
  config on disarm; reports `AutotuneEvent`s for logging (`StageStarted`, `Measured`,
  `Tried`, `StageDone` with its `Outcome`, ...). Works with any `CopterTunable` stabilizer (`Tunable` on `TunedLoop` +
  `Configurable`). `FlightLoop`'s accessors and config setters no longer require the pipeline
  bounds.
- **`mixers::TableMixer`** (#245): one table-driven mixer for multirotors and
  thrust-and-servo frames. Each `MixRow` drives a motor or servo `Slot` with roll, pitch, and
  yaw factors; motors share airmode-style desaturation, servos clamp on their own (both
  reported in `Saturation`). `MixerConfig` (thrust factor, yaw ratio) is set at construction;
  `TableMixer::new` validates a custom table (`MixerError`). Presets: `quad_x`, `quad_plus`,
  `hex_x`, `hex_plus`, `octo_x`, `y6`, `x8`, `tri` (tail tilt servo), `bi` (tilting rotors),
  `tailsitter_2p` (2 motors and 2 elevons, airplane frame, #121).
- **`View`** (#122): runs a `Guidance` or `Stabilizer` in a body frame rotated by a
  constant: the state goes in rotated, a stabilizer's moments come back in the body frame, and
  config, params, and autotune probes pass through. `View::tailsitter` (90° in pitch) flies a
  tailsitter's nose-up hover on the copter controllers, as ArduPilot's tailsitter view does.
- **`VehicleState::rotate_body`:** the state in another body frame (attitude, body rates, Euler
  fields), for a constant mount or view rotation.
- **`ActuatorCommand::SLOTS`:** the number of motor and of servo slots (8).
- **`ThrustLimits`** (#123): `CopterGuidanceConfig::thrust` bounds guidance's thrust while
  flying, all off by default. **Thrust floor:** `min_thrust` (param `GUID_THR_MIN`, default
  0: none) holds every thrust at or above it while flying, so a tailsitter's elevons keep the
  propwash they need to hold the nose up (as ArduPilot's `Q_TAILSIT_MIN_VO`). A piloted
  throttle at or below `IDLE_THROTTLE` (0.05) passes through, so the motors can idle on the
  ground; waypoint and land flight always get it. Raising a thrust flags `thrust` saturation.
  **Sink guard and boost ceiling:** piloted flight sinking faster than `sink_limit_mps`
  (`GUID_SINK_LIM`) gets `sink_gain` (`GUID_SINK_GAIN`) more thrust per m/s past it, since
  direct throttle can't hold a descent rate and a sinking tailsitter loses its elevons; `max_boost_thrust` (`GUID_BOOST_MAX`) stops the attitude-mode
  tilt boost short of full thrust, keeping motor headroom for the moments.
- **`Setpoint::thrust`:** the linear thrust either variant carries.

### Changed

- `RateModel::lag_s` reads a fitted pole at or below 0 as a lag under a tick (0 s), and
  `accel_radps2` takes the pole as 0. `design_rate` then designs D 0 rather than failing with
  `DesignError::NotALag`, which now means only a pole at or past 1. In RealFlight half the
  Titan Cobra's and QuadCopterX's fits landed at or below 0, and three in a row failed the
  Cobra's design search (#563).
- **Breaking:** `Criterion::Overshoot` has a `settled_past: Option<f32>`. When it's set,
  overshoot counts from where each step ended (`StepSummary::overshoot_past_end`), and no step
  may end more than that past the step. `SearchPlan::copter_angle` sets it to its settle band
  (0.1), so a disturbance holding an angle past its step, without ringing, no longer walks the
  angle search's P down: it walked the Titan Cobra's pitch P to 1.3 in RealFlight (#564). The
  rate searches keep judging from the step (`None`).
- **Breaking (behavior):** `StagePlan::copter_design_search` searches yaw rate as its ninth
  stage (`SearchPlan::copter_yaw_rate`: P from the start, I at `YAW_RATE_I_PER_P` of P, D kept,
  0.5 rad/s steps watched 0.25 s, `COPTER_YAW_RATE_STEP`), and `StepTestPlan::copter(YawRate)`
  steps 0.5 rad/s watched 1 s (`COPTER_YAW_RATE_TEST_STEP`), so a yaw as slow as QuadCopterX's
  rises and settles in the step test (#296, #558). Yaw rate and heading stages settle on the yaw
  rate too; roll and pitch stages still leave it out. `MAX_STAGES` is 14 (#296).
- **Breaking:** `BodyRateControllerConfig::yaw_max_integral` (param `STAB_RATE_IMAX_Z`,
  default 5 rad) limits the yaw rate integral; `max_integral` limits roll and pitch only. A
  yaw I of 0.3 of P holds a large yaw trim (0.40 on QuadCopterX from P 0.27) (#296, #558).
- **Breaking (behavior):** copter step tests allow 10 clipped ticks on every loop
  (`COPTER_MAX_SATURATED_S`, 0.042 s; angle loops 0.022 s before), and `StepTestPlan::copter`
  steps roll and pitch by 5° instead of 10°: the angle step test measures a tuned angle loop
  instead of failing `Invalid` on clipping (#310).
- **Breaking:** `COPTER_ANGLE_SEARCH_STEP` is `COPTER_TILT_STEP` (5°, roll and pitch, searched
  and step-tested), and `COPTER_ANGLE_STEP` is `COPTER_HEADING_STEP` (10°, heading only)
  (#310).
- **Breaking (behavior):** the copter rate loop's D acts on the measured rate instead of the
  error, so a rate setpoint step has no derivative kick (`D·A/dt` for one tick before); hand
  tunes keep their gains, and their setpoint steps follow P and I alone (#373).
- **Breaking (behavior):** `CopterStabilizerConfig::gyro_cutoff_hz` (param `STAB_GYRO_FLT`,
  default 40 Hz, `DEFAULT_GYRO_CUTOFF_HZ`): the rate loop flies the body rates through a
  two-pole low-pass; 0 turns it off (#373).
- **Breaking:** `design_rate` and `design_angle_p` take the gyro cutoff and model the filter in
  the rate loop, and the rate loop's D on its measurement; a fit whose moment pushes the axis
  the wrong way is `DesignError::NoCrossover` (#373).
- The autotune's settle reads the body rates through the stabilizer's gyro low-pass; the
  envelope still reads them raw (#373). On the sim robustness table `heavy_quad`'s CG offset
  from the high start and weak-motor rows now pass.
- **Breaking (behavior):** the copter roll and pitch rate loops have an I term by default, at
  `RATE_I_PER_P` (0.2/s) of P (0.03), so a steady trim moment (a CG offset, a weak motor) is
  held without waiting on the attitude loop's I (#374). Airframes that set their own rate gains
  keep them.
- `BodyRateController` holds its integral while its moment is clipped in the error's
  direction (it may still shrink), as ArduPilot's `AC_PID` does on the mixer's limit flags;
  the controller sees only its own ±1 clip, not a mixer limit below it (#374).
- **Breaking:** `SearchPlan` has `i_per_p` and `DesignPlan` `rate_i_per_p`: the copter rate
  search and design set I at `RATE_I_PER_P` of each P they set (`None` keeps the start's I).
  `design_angle_p` models the rate loop without its I (#374). On the sim robustness table
  `quad_x`'s weak-motor and high-start CG offset rows and `racer`'s weak-motor rows now pass.
- **Breaking (behavior):** the TECS pitch integral acts on the energy balance rate error, as
  ArduPilot's and PX4's, instead of the balance error (#505): it pulls the nose up once a sink
  passes `PGUID_SINK_MAX`. The kinetic energy rate is high-passed (1 s), so a steady
  acceleration isn't a rate error; the integral fades while pitch is pinned at a limit; the
  pitch demand's airspeed part is no longer held to half the climb's energy rate.
  `QuadPlaneGuidance`'s forward transition passes its pitch limits into the TECS. On the sim
  Alia, a 100 m descent at 50 m/s from a 45 m/s entry sinks 4.5 m/s (4.7 before), the forward
  transition loses 7 m entering plane flight (11 m), and reaches its airspeed gate at 36 s of
  its 45 s timeout, where with the transition's limits passed to the old integral it timed out.
- `IdentifyProbe` fits only delays whose moment pushes the axis the right way, falling back
  to all when none does (#529). In RealFlight, noise had picked delays with negative moment
  effects that the design can't use: 10 of 67 QuadCopterX fits read under 20 rad/s², 5
  replayed with the filter.
- A design stage's fit and hold run through a slow host (`Autotune::set_host_slow`) instead of
  stopping (#524): on RealFlight they stopped at every dip to 222–225 Hz and failed the stage
  `Stalled`; a fit 12% slow designs rate P 5–13% lower on the sim. `Autotune::note_stall`
  marks a freeze: breaches for `Envelope::recovery_s` after it don't count, and a probe that
  aborts across it runs again.
- **Breaking:** the autotune settle (`Settle::rate_radps`) holds the roll and pitch rates
  only: the untuned yaw loop can ring on its start gains without tilting the vehicle (#518).
  An identification starts at the settle timeout instead of failing the stage.
  New `AutotuneAbort::Design`, `Outcome::Designed`, and `AutotuneEvent::Unsettled` variants
  break exhaustive matches.
- **Breaking (behavior):** a search that keeps no result keeps its start gains only if their
  steps met the criterion, and otherwise puts back the loop's gains at the run's start: a design
  it was seeded with doesn't outlive it (#518).
- **Breaking:** `LoopSignals` carries the probed axis's `rate_radps` and `last_moment`, which
  a host fills for an identification probe (#516).
- `AutotuneEvent::Measured` reports only probes the host kept time for; a stalled one comes as
  `AutotuneEvent::Stalled` (#438).
- **Breaking:** `TecsConfig::integrator_gain` (`PGUID_INTEG`) sets the thrust loop's integral
  gain only; the pitch loop's is `pitch_integrator_gain` (#503).
- **Breaking (behavior):** the TECS height demand starts moving at the aircraft's climb rate,
  within the climb and sink limits, as PX4's reference model does, instead of level (#503).
  Entering plane flight sinking, it no longer pitches up to stop the sink and then sinks past
  `PGUID_SINK_MAX` catching up. With `pitch_integrator_gain` 0.15, the X-Plane Alia's sink after
  a descending entry peaks at 5.0–5.1 m/s, against 6.0–6.1 m/s before.
- `PlaneStabilizer` saves its rate integrals when a `Setpoint::PlaneRate` follows another
  setpoint and restores them when a `Setpoint::Plane` follows (#342): what acro or a maneuver
  winds up no longer carries into the attitude flight after it.
- **Breaking (behavior):** copter waypoint descents speed up from hover at
  `CopterGuidanceConfig::descent_accel_mps2` (`GUID_DESC_ACC`, default 1 m/s², ArduPilot's
  `WP_ACC_Z`) instead of stepping to `max_descent_mps` (#417): the start no longer cuts thrust
  at once (on the sim quad, a 0.03 dip instead of 0.52). A descent reaches 3 m/s 3 s after it
  starts.
- **Breaking (behavior):** a copter waypoint descent or land latched while the vehicle climbs
  starts its altitude target at that climb and sheds it at the new
  `CopterGuidanceConfig::climb_decel_mps2` (`GUID_CLIMB_DEC`, default 2.5 m/s², ArduPilot's
  `Q_PILOT_ACCEL_Z`), instead of holding the target while the vehicle climbs past it (#462). A
  sink still starts it at rest. A tailsitter handed over from a back transition no longer cuts
  thrust to stop its climb: on the sim tailsitter at +3.4 m/s with a 1.5 m/s descent limit, it
  sinks 1.61 m/s instead of 1.98 and rises 2.6 m instead of 0.9. **Breaking:** a
  `CopterGuidanceConfig` struct literal needs `climb_decel_mps2` (or `..Default::default()`).
- **Breaking:** `LinkedCommander::sync_regime` (#333): `FailsafeCommander` hands control back
  in the regime the fallback flew (copter, for `HoldCommander`), syncing the primary to it, so
  a plane request from before a link outage doesn't transition the vehicle on the link's
  return. The handover tick also keeps that regime rather than dropping to the default.
- **Breaking:** `PlaneGuidance` flies waypoint altitude and airspeed by total energy control
  (#454), as ArduPilot's and PX4's TECS: thrust for the total energy (height and airspeed
  together), pitch for the balance between them. A climb the pitch limit can't make now runs
  full thrust, where the airspeed loop took its power and the aircraft sank; and the two
  loops no longer limit-cycle through the airframe's coupling (the Alia 250: ±10–15 m in
  X-Plane). New `PlaneGuidanceConfig::tecs` (`TecsConfig`, ArduPilot's defaults): time
  constant, climb and sink limits, damping, integrator gain, speed weight, roll compensation,
  and the least and most airspeed, which also latches underspeed (full thrust, pitch for
  airspeed) below 0.9 of the least (`PGUID_TCONST`, `PGUID_CLMB_MAX`, `PGUID_SINK_MIN`,
  `PGUID_SINK_MAX`, `PGUID_THR_DAMP`, `PGUID_INTEG`, `PGUID_PTCH_DAMP`, `PGUID_SPDWEIGHT`,
  `PGUID_RLL2THR`, `PGUID_ASPD_MIN`, `PGUID_ASPD_MAX`). The airspeed loop's `speed_p`,
  `speed_i`, and `speed_max_integral` (`PGUID_SPD_P`, `_I`, `_IMAX`) are gone; the altitude
  loop (`PGUID_ALT_*`) and `climb_thrust_per_rad` fly only without an airspeed. An airframe
  sets `max_climb_mps` and `min_sink_mps` to its climb at full thrust and sink at least
  thrust, and the airspeeds to its stabilizer's.
- **Breaking (behavior):** `TableMixer` pusher rows fly the cruise thrust over their full range,
  no longer scaled by `MixerConfig::thrust_factor` (the lift motors' moment headroom; a pusher
  carries no moments, and ArduPlane's throttle spans 0–100%). For the same cruise thrust the
  pusher runs `1 / thrust_factor` harder; an airframe tuned on the scaled pusher multiplies its
  pusher values (`PGUID_CRUISE`, `TRAN_FW_THR`, `TRAN_PSH_SLEW`, `FWD_THR_GAIN`) by its thrust
  factor to keep its commands (#448).
- **Breaking:** `ControlOutput` has a `cruise` field (`Option<CruiseOutput>`, #391): a
  lift+cruise VTOL's pusher thrust and control-surface moments, flown alongside the lift
  rotors' `thrust` and `moments`. Struct literals add `cruise: None` or
  `..Default::default()`; `ControlOutput::new` sets `None`. `View` rotates the cruise moments
  with the others.
- **Breaking:** `CopterGuidanceConfig` has a `descent_accel_mps2` field (`GUID_DESC_ACC`,
  #445); struct literals add it.
- **Breaking:** `LateralControllerConfig` has a `max_accel_mps2` field (`GUID_LAT_ACC`,
  #418), 0 (off) by default; struct literals add it. Set, the lateral loop's velocity target
  starts at the measured velocity and moves toward the position loop's demand at that rate,
  its change fed forward (PX4 `MPC_ACC_HOR`), so a new hover leg asks for
  `atan(max_accel_mps2 / g)` of tilt at first rather than the tilt for its whole speed.
- **Breaking:** `MixerError::PusherBeforeMotor` (the enum is `#[non_exhaustive]`).
- **Breaking:** `guidance::copter::LAND_LEASH_M` is now `ALTITUDE_LEASH_M`: it leashes waypoint
  descents as well as lands (#400).
- **Breaking (behavior):** tailsitter back transitions add thrust while sinking by default (the
  sink guard, #343): a `TransitionConfig` built on `..Default::default()` gets it with no
  change. `back_sink_limit_mps: 0.0` restores the fixed `back_thrust`.
- **Breaking:** `AttitudeSetpoint`, `RateSetpoint`, and `BodyRateSetpoint` have an `idle`
  field, read through `Setpoint::idle()` (#326): struct literals add `idle: false` or
  `..Default::default()`. `CopterGuidance` sets it while a piloted throttle is at or below
  `IDLE_THROTTLE` (or NaN), and `CopterStabilizer` clears its integrals on it instead of on
  zero thrust. A disarmed tick's telemetry setpoint is idle.
- **Breaking:** `AttitudeSetpoint` and `PlaneSetpoint` have a `transition` field (#388):
  struct literals add `transition: false` or `..Default::default()`. A tailsitter ramp sets it,
  and the stabilizer saturates its pitch at ±π/2 instead of `max_angles_rad` or
  `max_pitch_rad` (ArduPilot ramps past its limits the same way).
- **Breaking:** `AutotuneEvent::Lowered`. A search whose start is above its maximum lowers it
  to the maximum and commits it before anything else flies, so the vehicle settles on it and
  it stays if the stage keeps or fails; a gain that high could ring once disturbed and fail
  the stage `NotSettled` (#375).
- **Breaking:** `AutotuneEvent` is `#[non_exhaustive]`: a `match` on it needs a wildcard arm,
  and new events stop being breaking.
- **Breaking (behavior):** `WaypointFollower` reaches a waypoint only within an altitude band as
  well as the horizontal radius (or past it), as PX4 does: default
  `DEFAULT_ALTITUDE_ACCEPTANCE_M` 0.8 m, `with_altitude_acceptance`/`set_altitude_acceptance` to
  change it, and `PLANE_ALTITUDE_ACCEPTANCE_M` 10 m for wing-borne legs.
- **Breaking:** `LateralController::control` takes `limit`, the acceleration the caller last
  capped; the integral doesn't grow along it. `CopterGuidance` passes its capped tilt request
  (#357).
- **Breaking (behavior):** `LateralControllerConfig::default()` has a velocity I of 0.4 and
  `max_integral` 12.5 m (±5 m/s², the default tilt cap), so a waypoint hold trims a steady wind
  instead of settling downwind (#357).
- `PlaneStabilizerConfig`, `PlaneGuidanceConfig`, and `TransitionConfig` check each field on
  its own (no cross-field rules), so each param's range is fixed; out-of-order airspeeds
  clamp, and a `forward_max_tilt_rad` below `forward_done_rad` leaves the forward transition
  to its timeout.
- **Breaking (behavior):** `CopterStabilizer` takes its attitude error from the attitude
  quaternion (#124): the shortest tilt of the thrust axis onto the setpoint's (roll and pitch
  relative to the current heading), then the heading error weighted by the cosine of the tilt,
  as body rates. Near level it matches the per-axis Euler difference it replaces; far over (a
  tailsitter's view in transition, view pitch toward ±90°) it stays defined and no longer treats
  Euler rates as body rates.
- **Breaking:** `Guidance::guide` takes the requested `FlightRegime` after `dt` (#181). A
  copter-only guidance ignores it.
- **Breaking:** `Command`, `VehicleState`, `TelemetryRecord`, and `testing::RecordedTick` have
  new fields (`regime`, `airspeed_mps`, `flight_mode`); struct literals need them or
  `..Default::default()`.
- **Breaking (behavior):** `CopterStabilizer` clears its integrals at zero thrust (#123): a
  setpoint with thrust 0 (or NaN) zeroes the rate, attitude, and yaw I terms after the tick, so
  they don't wind up against a resting attitude on the ground and kick at liftoff (as ArduPilot
  does at zero throttle).
- **Breaking:** `CopterGuidanceConfig` has a new `thrust` field (`ThrustLimits`, #123); struct
  literals add `..Default::default()` (no limits, the previous behavior).
- **Breaking:** roll and pitch have separate gains in the rate and attitude loops (#289).
  `BodyRateControllerConfig` and `AttitudeControllerConfig` replace `gains` with `roll_gains`
  and `pitch_gains`, and the params `STAB_RATE_P/I/D` and `STAB_ATT_P/I/D` become
  `STAB_RATE_RLL_*`, `STAB_RATE_PIT_*`, `STAB_ATT_RLL_*`, and `STAB_ATT_PIT_*`. To keep a
  shared tune, set both to the old value.

### Removed

- **Breaking:** `AttitudeCommand::mode` and `RateCommand::mode` (unspecified, never read)
  and `WaypointCommand::roll_rad` (never read) (#181). The regime is `Command::regime`.
- **Breaking:** `mixers::QuadCopterMixer` (#245). Use `TableMixer::quad_x()`, which mixes the
  same; its type is `TableMixer<4>`.
- **Breaking:** the `mixers::TailSitterMixer` placeholder (#121). Use
  `TableMixer::tailsitter_2p()`.

### Fixed

- `QuadPlaneGuidance`'s forward transition flies the wing toward the altitude the transition
  holds, not a waypoint's (#491). Toward a lower waypoint it pitched the wing nose down while
  the lift rotors held, entered plane flight sinking and unloaded, and stalled pulling out:
  the sim Alia 250 sank 19–23 m/s, past its 5 m/s `PGUID_SINK_MAX`, and through its 20 m
  `TRAN_FW_MIN_HGT` to the ground. It now sinks at most 4.8 m/s and falls back above the
  floor. PX4 likewise flies the transition at the wing's trim pitch whatever the altitude.
- After a fallback (a forward transition timed out or cut short, or plane flight below its
  minimum height), `TailsitterGuidance` and `QuadPlaneGuidance` fly a waypoint as a hover
  where copter flight took over until `Copter` is requested, instead of chasing it (#453): a quadplane
  timing out toward a plane waypoint 100 km off chased it on its lift rotors at 15 m/s,
  265 m in 20 s. `ToCopter` no longer returns to `Plane` after a fallback.
- `LateralController` with `max_accel_mps2` set (`GUID_LAT_ACC`) brakes onto its target along
  a braking curve at `BRAKING_SHARE` (0.7) of the limit, instead of in proportion to the
  distance under the rate limit (#466): a 260 m quadplane leg on the sim overshot by 193 m
  uncapped and 37 m at 10 m/s at 1 m/s², now under 1 m.
- `CopterGuidance` lands (`ControlInput::Land`) speed up to `land_speed_mps` at
  `descent_accel_mps2`, as waypoint descents do, instead of stepping to it: the step cut the
  RealFlight eXplora's thrust 0.89 → 0.76 in one tick (#476).
- `CopterGuidance` waypoint descents brake onto the waypoint (#445, #403): the altitude
  target descends at up to `max_descent_mps` and slows near the waypoint so
  `descent_accel_mps2` (`GUID_DESC_ACC`, default 1.0 m/s², ArduPilot's `WP_ACC_Z`) stops it
  there, its descent rate fed forward.
- The descent feedforward no longer steps where the waypoint takes over (#445, #403). A hold
  pushed past the leash above its target, as a quadplane transition the wing lifts, stepped
  half of full thrust in one tick, and arrivals sank past the waypoint: 0.52 m from 30 m on
  the sim quad and 1.16 m after a tailsitter's back transition, now 0.11 m and 0.06 m.
- `CopterGuidance` waypoint descents keep their altitude target at most `ALTITUDE_LEASH_M`
  (1 m) below the vehicle (#400). A hover that starts its descent still climbing, as a
  tailsitter does after a back transition, no longer sinks past `max_descent_mps` once the
  climb stops (sim fast ramp: 3.89 → 3.35 m/s against a 3 m/s limit; 4.31 → 3.29 with the
  eXplora's thrust floor).
- `CopterStabilizer` keeps its integrals at zero thrust in flight (#326): the altitude loop
  shooting up past a waypoint no longer drops the yaw trim, and a tailsitter's thrust handoff
  after a back transition no longer steps the moments. A piloted throttle resting just above
  zero (up to `IDLE_THROTTLE`) on the ground now clears them.
- A tailsitter completes its transitions below its stabilizers' limits (#388): the back
  ramp no longer stops at the plane pitch cap (30° by default) and flies to the 15 s timeout,
  nor the forward ramp at the hover tilt cap.
- Autotune's gain search tunes down from a too-high start (#361): the result is held to the
  baseline only when the baseline met the criterion (a too-high rate P settles fast and kept
  itself as `Kept(Worse)`), a start above the search's maximum flies no baseline, and a
  baseline whose steps keep clipping no longer fails the stage `Invalid`.
- A waypoint straight over the vehicle is no longer reached on the ground: `RouteEnd::Land`
  climbs to it before landing (instead of staying armed on the ground), and `RouteEnd::Hold`
  completes at its altitude (#359).
- The attitude error recovers from exactly inverted: a 180° tilt turns about body `x` instead
  of giving no correction (#124).

## [0.1.0] - 2026-10-10

First release.

### Added

- **Pipeline traits and data:** `Commander`, `StateSource` + `Actuator` (blanket
  `Vehicle`), `Guidance`, `Stabilizer`, `Mixer`, `TelemetryPublisher`, and `Configurable`;
  `Command { arm, input }` with `ControlInput` (attitude, rate, waypoint, offboard absolute
  attitude, land; its kind as `ControlMode` via `mode()`), `Setpoint`, `VehicleState`,
  `ControlOutput`, `ActuatorCommand` (generic `motors` and `servos` slots, their meaning set
  by the mixer), and `TelemetryRecord`. Rustdoc specifies the backend
  frame contract (`VehicleState`) and timing contract (`Vehicle`).
- **`FlightLoop`:** runs one tick per `step(dt)` (command → estimate → guide → stabilize →
  mix → actuate → telemetry) with no clock or allocation. `Command::arm` gates the motors and
  re-primes on arming. Guidance and stabilizer configs can be retuned between ticks.
- **Copter guidance** (`CopterGuidance`):
  - waypoint flight: an altitude loop with gravity feedforward and tilt compensation, a
    position → velocity → acceleration lateral cascade capped at the waypoint's cruise speed,
    a waypoint tilt cap, and a descent limit (`max_descent_mps`: the altitude target slews
    down, so a low waypoint descends instead of cutting thrust);
  - land (`LandCommand`): hold position and descend at `land_speed_mps`;
  - piloted attitude mode with heading hold and throttle tilt boost (none when inverted);
  - rate passthrough;
  - absolute attitude (`AbsoluteAttitudeCommand`: angles flown as given, the heading as the
    heading-hold target, thrust not boosted);
  - heading carried across mode switches.
- **Copter stabilizer** (`CopterStabilizer`): cascaded attitude/heading → body-rate PID, with
  a thrust curve; a non-finite gyro axis zeroes only its own moment. **Controllers** (`controllers`): altitude, lateral, attitude, yaw, and body
  rate, with validated configs (`InvalidConfig`).
- **Mixers:** `QuadCopterMixer` with airmode-style desaturation (moments kept, collective gives
  way, no lift at zero thrust); `TailSitterMixer` placeholder.
- **Commanders:** `WaypointFollower` (allocation-free; loops, holds, or lands at the route's
  end, flies legs at cruise speed, advances past a waypoint missed wide; `RouteEnd::Land`
  disarms on touchdown). `TouchdownDetector` decides touchdown during a land from the vertical
  speed (a descent, then stopped for 1 s). `FailsafeCommander` flies a
  link-fed `LinkedCommander` and falls back to a `Fallback` (`HoldCommander`: hold position,
  or finish an armed land the link dropped)
  when it goes stale, returning after a recovery period; the fallback never arms, a disarm is
  always honored, the primary's arm is synced to the vehicle at the handover
  (`LinkedCommander::sync_arm`), and sticks take back an armed vehicle only once they move
  (`takeover_stick_delta`), reporting `FailsafeState::AwaitingSticks` meanwhile; an armed land
  disarms on touchdown, syncing the primary, whichever commander flies it.
  `ControlInput::is_sticks` names stick-style input and `is_stream` input that must keep
  arriving (sticks and absolute attitudes). `Commander::failsafe` reports the state into
  `TelemetryRecord::failsafe` (`FailsafeState`).
- **Params** (`params`): every guidance and stabilizer gain and limit readable, settable,
  and listable by index or by a MAVLink-sized name (`STAB_RATE_P`, `GUID_TILT_MAX`), with
  angles in degrees. Writes go through `set_config`, so an invalid value is rejected. `FlightLoop`
  exposes both components' params. Retuning an integral gain carries the I term over.
- **Timing** (`timing::Every`): dt-driven fixed-rate scheduling for streams slower than the
  loop, without drift.
- **Saturation reporting:** per-tick `Saturation` flags (tilt, thrust, rate-loop moments,
  mixer) from each stage, merged into `TelemetryRecord`.
- **Composition:** `ComposedVehicle` (separate state source + actuator) and tuple fan-out of
  telemetry publishers.
- **`testing` feature:** allocation-free doubles (`NullVehicle`, `ConstantCommander`,
  `RecordingTelemetry`), `conformance` scenarios with `conformance_tests!` for backends, and
  `settled_yaw_rate` for checking rate gains.
- **`param-metadata` feature:** `params::metadata` describes every guidance and stabilizer
  param for ground stations: description, units, category and group, and the valid range
  (`ParamMeta`, `Bound`, `ParamMetadata`), checked against `validate` by tests. Stays `no_std`;
  firmware leaves it off.
- **`serde` feature:** `Serialize`/`Deserialize` on the pipeline data (`Command`,
  `ControlInput`, `Setpoint`, `VehicleState`, `ControlOutput`, `ActuatorCommand`,
  `Saturation`), for wire protocols such as `stable-flight-link`. Stays `no_std`.
- **Math:** `Vec2`/`Vec3`, `GRAVITY`, NaN-safe `euler_angles`, `wrap_angle`, and a `nalgebra`
  re-export.
- **`no_std`**, including the `testing` feature; builds for `thumbv7em-none-eabihf`. The tick
  never panics on bad input (saturate, NaN as neutral), only on `dt <= 0`.

[unreleased]: https://github.com/wboayue/lapwing/compare/lapwing-v0.6.0...HEAD
[0.6.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-v0.6.0
[0.5.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-v0.5.0
[0.4.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-v0.4.0
[0.3.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-v0.3.0
[0.2.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-v0.2.0
[0.1.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-v0.1.0
