Part of the [architecture overview](../../architecture.md).

## Flight Loop and Runners

`FlightLoop` (core) owns the six components and runs one tick per `step(dt)`, with no notion of
time. A runner decides when ticks happen: `RealTimeRunner` (sitl) paces them on the wall clock
until a `ShutdownSignal` is set; a lockstep simulator runner or a hardware timer can drive the
same `FlightLoop`. Shutdown, pacing, and tick sequencing are separate pieces, so each runner only
supplies pacing.

## Core Components

* **Commander**: produces a `Command` (arm flag, requested `FlightRegime`, and `ControlInput`)
  each tick, from joysticks, scripts, the link, or navigation.
* **Vehicle**: `StateSource + Actuator` (blanket-implemented), so sensing and actuation can be
  separate components on hardware (IMU/estimator, ESC output) while a simulator client implements
  both on one type. `ComposedVehicle<S, A>` joins a separate state source and actuator.
* **Sensors and estimator**: where no simulator reports the true state, the `StateSource` is
  `estimation::Fused<S, E>`: `Sensors` (a board's drivers) reads a `SensorFrame`, an `Estimator`
  fuses it into the `VehicleState`. The split sits under `StateSource`, so `FlightLoop` and the
  simulator backends don't know about it. `Sensors` hands over calibrated readings in the body
  frame, so an estimator doesn't depend on the board; the estimator owns gyro bias, which only
  fusion can see. Health is one flag per quantity (tilt, heading, vertical, horizontal), because
  a copter without a position source can still hold its height and land; it is read through
  `FlightLoop::vehicle()`, and the [estimator failsafe](#estimator-failsafe) acts on it. What
  was never measured reads NaN, which the input policy flies level. `ComplementaryFilter` is the
  reference estimator, for tests and first flights; the board's is `FusionNav` (core's
  `fusion-nav` feature), fusion-nav's error-state Kalman filter behind the same trait. Both
  report nothing healthy until they have [aligned](../glossary.md) from 2 s of readings at
  rest. `ComplementaryFilter` starts its tilt, heading, and gyro bias from the averages,
  leaving accelerometer readings outside its gate out of the tilt rather than starting over: on
  RealFlight's ground about one in five ticks leaves it, so a restart never aligned
  (`docs/findings/realflight-ground-acceleration.md`). On the
  sim, armed once aligned, a climb read the tilt at most 0.65° off and the heading 1.3°, against
  2.4° and 5.8° armed 5 s after a start from the first reading, and 16° and 44° on 8 times the
  gyro bias (#728). Rejected for its start: high gains for the first seconds, as ArduPilot's DCM
  runs while disarmed (`use_fast_gains`; the heading still 4.9° off, as they learn bias from
  magnetometer noise); averaging the gyro alone, as ArduPilot's `INS_GYR_CAL` does (the heading
  still from one magnetometer reading, 5.8° off); a fixed wait (30 s left 3.3° of heading on 8
  times the bias); and a settled signal from the size of the corrections (sensor noise holds
  them at 0.7° of tilt and 4.5° of heading, settled or not). FusionNav's health follows
  fusion-nav's validity except where this contract differs: horizontal counts only once GNSS
  aids it (fusion-nav counts a static start's position as known), and only while fixes keep it
  within fusion-nav's accuracy bars (5 m, 1 m/s) and its dead-reckoning timeout (5 s, PX4's
  `EKF2_NOAID_TOUT`), height counts while
  barometer readings are accepted (fusion-nav calls a moving start's height unknown until GNSS),
  and heading counts only while the magnetometer agrees with it: fusion-nav's validity reads the
  heading's covariance, which a gyro bias it hasn't learned doesn't widen, so a heading standing
  14° off read valid (#729). The heading innovation through a 5 s low-pass must stay within 10°,
  as PX4's `ekf2` holds its heading and its low-passed innovation within `EKF2_HEAD_NOISE` before
  it calls the magnetometer consistent (`Ekf::checkMagHeadingConsistency`); PX4 acts on that in
  its magnetometer fusion, not in its health. Horizontal also goes once the innovation gate has
  rejected the GNSS position or velocity for 2 s (`gnss_rejection_timeout_s`), and comes back
  only after 10 s with no rejection (`gnss_retrust_s`, ArduPilot EKF3's pass time in
  `NavEKF3_core::calcGpsGoodForFlight`); and a solution that exactly repeats the last is
  dropped, so a receiver stuck on one reads as a silent one. fusion-nav adopts a fix its gate
  has rejected for 7 s (`recovery.gnss_position`, PX4's `reset_timeout_max`), as PX4's EKF2
  does, and with velocity still accepted its validity never drops through that: on `main` a
  50 m jump lasting 15 s became the position with horizontal healthy throughout, and a stuck
  receiver's velocity, passing the gate, dragged the estimate 74 m before the position was
  rejected, the height 15 m with it (#812). Now a lasting jump is flagged 1.82 s in and a
  stuck receiver 1.55 s in, the estimate still on the truth, and the failsafe lands before the
  adoption; a 1 s glitch of either is flown through. A lasting jump is still the receiver's
  new truth once adopted: the flag says the estimate and the receiver disagreed, not which was
  right, and the retrust time is the receiver's to show it agrees again. Neither PX4 nor
  ArduPilot detects a frozen solution in flight. Rejected: the rejection timeout alone (a
  stuck receiver still dragged the estimate 20 m before it, as its stale velocity passes the
  gate); GNSS recovery off (a jump stays rejected and the estimate right, but a stuck receiver
  went 83–321 m off, and a real lockout, #874's, would never recover in flight); PX4's
  kinematic consistency check (`GNSS_REQ_HKIN`) in flight (a 1 s jump tripped it, and a
  receiver frozen in hover, reporting no velocity, passed it: flagged 6–21 s later or never,
  up to 449 m off while healthy, no better than without it); and exempting a repeat that
  reports zero velocity (a receiver frozen at rest before takeoff was then never dropped, 42 m
  off while healthy). A 1 s timeout (ArduPilot's fail time) flagged a 1 s jump.
  Rejected: 0 for an unknown position (on the sim, a waypoint 10 m away flew the copter 489 m off in
  30 s, tilted up to 39°, as the 0 never moved); a single health level (it can't say which fallback
  still works); `health` with a healthy default (an estimator that forgot it would pass an arming
  check); raw pressure in `BaroSample` (every estimator would repeat the conversion and need a
  ground reference).
* **FusionNav sheds a tilt error through GNSS.** In flight a multirotor's accelerometer reads
  its thrust along body z whatever the lean, so it can't show a tilt error; a tilt error instead
  accelerates the estimate sideways, and the velocity it drifts off the receiver's corrects it.
  PX4's EKF2 levels on the accelerometer only with no horizontal aiding
  (`Ekf::controlGravityFusion`, `EKF2_IMU_CTRL`) for that reason. In a QuadCopterX hover on the
  sim, a 5° error falls under 1° in 4.1–6.1 s and an 8° one in 5.0–6.9 s (medians by direction:
  a knock that adds to the hover's standing error takes longest), against 6.8 and 7.6 s for EKF2
  and 6.6 and 7.4 s for ArduPilot's EKF3 at their defaults, from a model of their tilt and GNSS
  fusion (`docs/findings/fusion-nav-tilt-recovery.md`). Rejected: halving fusion-nav's
  accelerometer white noise (`accel_white`) sheds it 0.8–1.6 s sooner, but replaying fusion-nav's
  real logs on lapwing's config, a vibrating airframe's tilt peaked at 4.2° against 2.7° and a
  flight's GNSS rejections doubled (795 against 392); at 0.8× still 3.0° and 465. More gyro
  noise: at `gyro_white` ×1.5 a silent receiver leaves the position 7 m off while still called
  healthy, and at ×2 nine core estimator tests fail, among them the tilt's trust at rest and after a
  restart. Raising the tilt's covariance on
  a lasting velocity innovation sheds it in 2.3 s, but through `Eskf::initialize_from` it drops
  health for up to 1.8 s and nearly doubles the vehicle's worst drift; a clean version needs
  fusion-nav to raise it ([#1037](https://github.com/wboayue/lapwing/issues/1037)). Without GNSS
  the tilt takes 15–19 s ([#1036](https://github.com/wboayue/lapwing/issues/1036)).
* **FusionNav fuses one reading a tick.** On the ARK FPV a fuse costs about as much as the
  predict (fusion-nav's Joseph-form update is two dense 15×15 products): at worst GNSS position
  772 µs, GNSS velocity 619 µs, barometer 313 µs, magnetometer 321 µs, against the predict's
  267 µs. A tick that took a predict, a barometer or magnetometer reading, and both halves of a
  GNSS solution ran the estimate 2,001 µs, past a 2 ms tick (#942). So `FusionNav` fuses at
  most `max_fuses_per_tick` (1) readings a tick, the one waiting longest first, each at the time
  it was measured: fusion-nav's history (32 entries 10 ms apart, `LATENCY_HORIZON` 0.3 s)
  judges a reading against the state when it was taken, and on the synthesized sensors at
  250 Hz a barometer or magnetometer reading waits at most 16 ms, a GNSS solution 8 ms (12 and
  4 ms but for a position hold's tick in an unaided spell). A
  solution's position and velocity are two fuses: together they cost 1,391 µs. A source's newer
  reading replaces its waiting one and keeps its place in line, so at most one reading per
  source waits, and a barometer and magnetometer both read every tick take turns. A GNSS
  solution's place is when it was measured, its age before it arrived, so it goes ahead of
  both: at a receiver's rate (a solution every 20 ticks or more) they take the ticks between,
  but solutions every 2 ticks left them 38 fuses each in 1,000 ticks. A restart's
  magnetometer heading and a predict in which fusion-nav accepted its position hold (an update
  every 0.2 s while nothing aids the filter: 565–579 µs against 267 µs) each count as one of
  the tick's fuses, so the first GNSS fuse after an unaided spell waits out a hold's tick. A
  rejected hold doesn't count: fusion-nav's `update` gates before it forms the gain, so it
  stops at a 2 × 2 factorization. On the sim (20 seeds, 250 and
  500 Hz: hover, figure-eights with and without GNSS, a start turning, a takeoff from the
  start) every error's RMS stays within 2% of fusing everything on its tick, and each trust
  comes at most 8 ms later. PX4's `ekf2` fuses every due source in one filter step
  (`Ekf::update`, `controlFusionModes`); ArduPilot's EKF3 does too, except that with an IMU
  period under 5 ms a step that fused the magnetometer leaves position, velocity, height, and
  the other sources to the next step, at most once (`NavEKF3_core::SelectVelPosFusion`,
  `magFusePerformed`). Rejected: two a tick (both GNSS halves together keep the worst near
  1,700 µs); GNSS first (the same as longest waiting, since a solution's age puts it first);
  a fixed source order, and a newer reading going to the back of the line (on a figure-eight
  with the barometer and magnetometer read every tick at 250 Hz, the first starved every source
  behind the barometer, GNSS never trusted and the heading RMS 1.68° against 0.40°, and the
  second starved the magnetometer, 0.51°); a filter step
  at a lower rate with an output predictor at the loop's (fusion-nav has no output predictor:
  ours to build, for the same bound).
* <a id="estimator-failsafe"></a>**Estimator failsafe**: `commanders::EstimatorFailsafe` wraps any
  commander, and the application hands it the health between ticks (`Sensed::health` in
  simulation), as it does the autotune's stale state and a copter's ground reading
  ([link failsafe](link.md#link-failsafe)). It refuses an arm request until the tilt,
  heading, and height are trusted, as ArduPilot's and PX4's arming checks do, and holds disarmed
  until the request drops; once armed it never disarms on health. Rejected: holding the request
  and arming once trusted (the bridge had already told QGC the arm failed, so the vehicle armed
  on its own later). A link latches its request, so the application syncs it to disarmed while
  the failsafe holds (`holds_disarmed`), and the ground station's next arm counts. After its
  land or descend touches down, the hold ends only once the request has stayed dropped for
  `rearm_quiet_s` (1 s), so a companion repeating its arm request every pass can't re-arm the
  landed vehicle ([#925](https://github.com/wboayue/lapwing/issues/925)): ArduPilot's land
  mode refuses arming (`ModeLand::allows_arming`), and a new arm there needs a mode change.
  Rejected: a change of input kind as that mode change (a mission flies waypoints from its
  start, so restarting one couldn't arm), and only an arm edge on the link (a disarm, then an
  arm: QGC offers no disarm to a disarmed vehicle). The link failsafe holds the same quiet
  after its land ([link failsafe](link.md#link-failsafe)); nested, each holds its own, so the
  longer quiet wins. A
  waypoint or land to a position that has gone 1 s without a trusted one lands without one, as
  ArduPilot's EKF failsafe lands after 1 s of bad estimates (`Copter::ekf_check`,
  `FS_EKF_ACTION` 1). The land runs to touchdown unless the pilot takes over in an input that
  needs no position, as ArduPilot's `Copter::set_mode` still enters such a mode after its EKF
  failsafe; a link fallback's hold at no position doesn't end it. Started on the ground, it never
  descends, and disarms a copter once it has rested there for 1 s by guidance's ground reading,
  handed over with the health ([Landing](link.md#link-failsafe)). An altitude hold, waypoint,
  or land that has gone 1 s without a trusted height descends (`ControlInput::Descend`), a land
  included, and so does a flight that lost both; only attitude or rate sticks end it. Under an
  outer hold (an autotune's `AutotuneHold`, which tells it what it flies through
  `Commander::flown_instead`) it judges the hold's input rather than the pilot's, and a land or
  descend started there ends only once a stick moves `takeover_stick_delta` (0.1) from where it
  rested: the sticks under a hold never flew and may rest at zero throttle. A land
  flies the altitude loop on the height it lost: on the sim one held its estimated sink while
  the vehicle stayed 5–11 m up, and a hold on it climbed past 30 m. The climb rate the
  accelerometer integrates stays close for tens of seconds where that height doesn't, so copter
  guidance's descend sinks at a steady rate on it, level, with the thrust held within 2 m/s² of
  the hover the altitude loop trimmed. On the ground, drag and the ground both read as no
  vertical acceleration, so `DescendTouchdown` asks: still for 1 s, it cuts the thrust for
  0.2 s, and a vehicle that doesn't fall is down and disarms. The ground jolts the
  accelerometer in one-tick spikes (in RealFlight, past the still band in 37% of ticks on the
  ground), so stillness reads the acceleration through a low-pass and the fall reads its mean
  over the cut, never one tick. Its tilt boost stops at a 30° tilt's: the descend flies level,
  so more tilt is the ground's, and in RealFlight a full boost flipped a quad that touched
  down on a bush. A known ground speed or airspeed
  past PX4's land-detector limits isn't still: a VTOL's wings hold it up through a cut in the
  back transition, which on the sim read as touchdown 30 m up. A lost tilt or heading lands
  nothing: a land can't fly without a tilt, and a copter holds its height and level without a
  heading. Rejected: gating arms in `FlightLoop` from a `StateSource::health` (policy in the loop,
  and the record's arm request would then differ from the loop's armed state, #190); disarming
  on a lost tilt (neither ArduPilot nor PX4 disarms a flying vehicle on a bad estimate; PX4's
  last resort is flight termination); a land at the last position when the position was what
  was lost; for the descend
  ([#736](https://github.com/wboayue/lapwing/issues/736)), PX4's thrust alone, 0.3 m/s²
  below hover (`FlightTaskDescend`: on the sim it touched down at 2.8–3.8 m/s, 3.9–8.2 m/s
  without drag), a thrust band whose top is hover (with little drag it can't take back the sink
  each thrust cut in the air adds: 1.7–3.9 m/s), and the land's `TouchdownDetector` (on the
  ground the drifted climb rate reads 0.13–0.56 m/s, outside its 0.1 m/s band). Its limit: once the climb rate has drifted as far as the sink rate, the descend
  stalls (or doubles its speed, drifted the other way), about 75 s in at the sim's 0.013 m/s²
  drift.
* <a id="crash-check"></a>**Crash check**: `commanders::CrashDisarm` wraps any commander and
  disarms a copter that has crashed, as ArduCopter's `Copter::crash_check` does
  (`FS_CRASH_CHECK`): its tilt more than 30° off the attitude setpoint's
  (`CRASH_CHECK_ANGLE_DEVIATION_DEG`), leaning past 15° (`CRASH_CHECK_ANGLE_MIN_DEG`), its
  acceleration through a 1 Hz low-pass under 3 m/s² (`CRASH_CHECK_ACCEL_MAX`,
  `LAND_DETECTOR_ACCEL_LPF_CUTOFF`), and its speed under 10 m/s (`CRASH_CHECK_SPEED_MAX`), all
  without a break for 2 s (`CRASH_CHECK_TRIGGER_SEC`). The application hands it the setpoint
  the last tick flew between ticks, at the stabilizer's tilt limits
  (`FlightLoop::limited_setpoint`, from `Stabilizer::limit_setpoint`), as it hands the
  estimator failsafe its health: ArduCopter too measures the error against its controller's
  limited attitude target, and against guidance's own a companion's absolute roll past the
  45° limit read as an error while the copter hung at the limit into a headwind, disarming it
  in the air. With none, or a rate setpoint (acro, a body-rate stream, as ArduCopter skips
  ACRO), nothing counts. Each test alone fails in flight: a righting roll from upside down
  holds the angles for 1.69 s of the 2 s on the sim, but its acceleration never falls below
  4.7 m/s² while it does; at rest the 1 Hz filter carries the count through the ground's
  one-tick jolts (25 m/s² in RealFlight). It latches `crashed` (the recorder's column, the
  heartbeat's flag, one "Crash: disarmed" status text) and holds disarmed until the arm
  request has stayed dropped for `rearm_quiet_s` (1 s, `FS_CRASH_QUIET`), as the estimator
  failsafe's land does; a fresh request arms again, once the copter is [righted](#arming-lean),
  and clears `crashed`. A NaN acceleration counts no tick, so an estimate without one never
  disarms. Off for a copter flown in `View::tailsitter`: its
  setpoint is in the viewed frame and the state isn't. Rejected
  ([#986](https://github.com/wboayue/lapwing/issues/986)): the angles alone, 30° for 2 s (on
  RealFlight's Quail X4 crash it met them 2.56 s after arming, still in the air, and a sim
  righting roll held them 1.69 s); 1 s at 30°, and PX4's 60° for 1 s with no other test
  (righting rolls trip both; PX4 only flags it); a lean past 60° alone (1.55 s of 2 s in a
  righting roll, and it ignores the setpoint); a latch in `FlightLoop` reading the stabilizer's
  error (policy in the loop, #190); and skipping it while landed, as ArduCopter does
  (`ap.land_complete`: guidance took the upside-down Quail X4 for landed, its thrust 0, and a
  level vehicle on the ground leans under 15°).
* <a id="arming-lean"></a>**Arming lean**: `CrashDisarm` refuses to arm a copter leaning more than
  30° from level (`FS_ARM_LEAN`), as one lying where it crashed does
  ([#993](https://github.com/wboayue/lapwing/issues/993)). ArduCopter's "Leaning" check does the
  same at arm time, not among its pre-arm checks (`AP_Arming_Copter::arm_checks`), past its
  largest flight lean (`ATC_ANGLE_MAX`, 30° by default), unless `ARMING_SKIPCHK` skips the INS
  checks or the arm is forced. PX4's `failureDetectorCheck` refuses past 60°: up to 1.18, of roll
  or pitch held 0.3 s (`FD_FAIL_R`, `FD_FAIL_P`); on its `main` since, of tilt off the attitude
  setpoint, or off level without one, held 1 s (`FD_TILT_ERROR`, `FD_TILT_ERROR_T`). A refused
  request holds the vehicle disarmed for
  `FS_CRASH_QUIET` as a crash does, longer than the estimator failsafe's refusal: a companion
  repeating its request would otherwise arm the copter in the hands of whoever rights it. The
  lean is judged only while disarmed, so it never disarms, and only on a vehicle that is still by
  the crash check's own limits (under 3 m/s² filtered, under 10 m/s), so one disarmed in the air
  arms again at any lean. A fall takes a moment to show: the motors spin down, and the filter
  still holds what the copter flew. On the sim a disarmed copter read as still for up to 0.08 s
  from a steady lean into the wind, 0.21 s after a full-throttle pull-up, and 0.29 s with 0.17 s
  motors. So a disarm starts the filter over from an assumed fall of 20 times `FS_CRASH_ACCEL`,
  which a real fall keeps up and a copter at rest loses in three of the filter's time constants
  (0.48 s at the default `FS_CRASH_FILT`); the lean is judged from then on. With it the sim's
  copters never read as still in the air at the default limit, with filters from 0.05 to 2 s; at
  0.03 s ones with 0.17 s motors did for up to 0.16 s. A higher `FS_CRASH_ACCEL` reads some falls
  as still whatever the filter: 4 of 96 at 6 m/s², a third at 9 m/s². An acceleration that reads
  NaN from the disarm on leaves the lean unjudged. Armed again within that time, a crash is counted
  from its end, so the crash disarm comes up to 0.48 s later, or three time constants of a longer
  filter: at 100 s, minutes. An `FS_CRASH_ACCEL` past 1e37 overflows the assumed fall and leaves the
  crash check off until a disarm at a lower one. A copter disarmed leaning on the
  ground can be armed there for that long, the crash check and the liftoff guard watching it; after
  a crash or a tip nothing waits. Still refused in the air: a fall that has settled at a steady
  speed under `FS_CRASH_SPD`, or at an unknown one. The sim's frames fall faster, and telling such
  a fall from rest takes more than speed and acceleration. An unreadable attitude refuses too, as
  ArduCopter's unhealthy AHRS does.
  `CrashDisarm::arm_blockers` adds `Leaning` to the estimator failsafe's for the
  [health report](link.md#diagnostics-over-the-link). The check reads the body frame, where a
  tailsitter rests at 90°: an airframe that rests nose up, or flies in `View::tailsitter`, sets
  180° beside switching the crash check off, and is then refused only on an unreadable attitude.
  Rejected: the rule in `EstimatorFailsafe`, beside the other refusals (it would need the crash
  check's stillness, serves no params, and script-only stacks fly without it); guidance's ground
  reading for "in the air" (it can read a falling copter as landed for a moment,
  [#1067](https://github.com/wboayue/lapwing/issues/1067), and a winged vehicle hands none over);
  PX4's 60° (the crash check reads a still copter 30° off level as crashed); judging it from the
  first tick disarmed (it refused a copter disarmed for 0.07 s in the air); a clock of its own for
  the wait (no better, and one more field in the loop's state cost 0.5 KB of flash); and tying it to
  `FS_CRASH_CHECK` (switching off a check that disarms in the air shouldn't let a copter arm on its
  back).
* <a id="liftoff-guard"></a>**Liftoff guard**: `CrashDisarm`'s second rule
  (`commanders::LiftoffGuard`, `FS_TKO_CHECK`), for a liftoff that tips. On RealFlight the Quail X4
  tips at about 1 liftoff in 10, the ground holding a corner of its box down
  ([finding](../findings/quail-x4-corner-hold.md)), and the crash check acts only on the wreck.
  From arming until the copter is 0.5 m from where it stood, it disarms one more than 30° off its
  setpoint, leaning past 15°, and not closing on the setpoint, for 0.1 s, then holds it disarmed as
  after a crash. PX4 has the same idea (`Failsafe::checkStateAndMode` disarms on a critical failure
  early after arming, where later it terminates) but waits for 60° for 1 s (`FD_TILT_ERROR`,
  `FD_TILT_ERROR_T`). Replayed on 281 recorded RealFlight liftoffs, the defaults cut 13 of 17
  upsets (over 10° of tilt), at 0.22 m or lower, and none of the 264 others; the four left peaked
  at 21° or less and recovered. Most cuts aren't of wrecks: 10 of those 13 recovered and climbed
  away uncut, and 3 crashed. The guard cuts them all because by 30° the props are close to the
  ground; sorting out the wrecks takes waiting for about 75°. It doesn't keep the vehicle upright:
  on the sim one cut at 0.13 m still rolls over, its motors off. The lean leaves out a level copter
  whose setpoint leans (into the wind, or by the sticks), and the closing test a stick let go near
  the ground. The height starts from the last idle tick, so barometer drift on the ground doesn't
  end the guard, and each arming is guarded once, since guidance can read a copter falling through
  the air as landed for a moment ([#1067](https://github.com/wboayue/lapwing/issues/1067)). It can still trip a full stick
  reversed stop to stop under 0.5 m (8 of 42 sim liftoffs), and QuadCopterX blown over by a gust to
  24 m/s. Rejected ([#985](https://github.com/wboayue/lapwing/issues/985)): the error alone (every
  full-stick sim liftoff trips, and 3 of 56 waypoint ones in wind); the error and lean without the
  closing test (25 of 42 stick releases); PX4's values (1 of the 10 large upsets they were tried
  on); about 75° (the three recorded wrecks and little else, but a threshold resting on three
  flights); ending on guidance's airborne reading (0.04–0.14 s before the corner clears); and
  holding the integrators through the liftoff to prevent the tip (PR #1006: upsets in 1 of 20 and 3
  of 29 liftoffs, against 5 of 50 without it). Off, like the crash check, for a copter flown in
  `View::tailsitter`.
* **Guidance**: the outer loop. Turns a `ControlInput` into a `Setpoint` (attitude or rate) in
  the requested regime, and owns the flight mode ([flight regimes](flight-regimes.md#flight-regimes)):
  position and altitude loops for waypoints, and stick interpretation that needs memory (the
  heading-hold target). `FlightLoop` calls guidance and the stabilizer every tick, and a guidance
  paces its own slow loops (`CopterGuidance`'s lateral loop); pacing inside guidance keeps pilot
  sticks read every tick, where a loop-level divider would add a guidance period of latency.
  A plane's waypoint altitude and airspeed are one total energy loop (`guidance::plane`
  `TecsConfig`, ArduPilot's and PX4's TECS): thrust sets the rate of total specific energy
  (height and airspeed together), pitch the balance between them. Separate pitch→altitude and
  thrust→airspeed loops each assume the other has margin: at the pitch limit the airspeed
  loop holds speed by taking the power the climb needs, and the Alia 250 sank asked to climb
  and limit-cycled ±10–15 m in level flight (#454). Rejected: keeping the pair and running
  full thrust while pitch is pinned (on the sim Alia it climbed, but a 30 m descent ran 235 m
  past its altitude); PX4's rates-only form with a trajectory generator (more state for the
  same behavior on these airframes); a synthetic airspeed when none is measured (core has no
  plane wind estimate, and ground speed reads fast in a tailwind: #456), so without an airspeed
  pitch holds altitude and thrust follows pitch, as ArduPilot does. The pitch integral acts
  on the balance rate error, against a high-passed airspeed rate, within the limits a forward
  transition passes in, and the pitch demand's airspeed part isn't held to half the climb's
  energy rate as thrust's is (#505). Rejected: an integral of the energy error (it winds
  nose-down through a descent's catch-up while the height error stays open, and the sim
  Alia's forward transition reached its airspeed gate only by its windup against the
  transition's pitch cap: with the cap passed in, it timed out); the held airspeed part (the
  transition pitches up against its rotors' acceleration and reaches its gate 3 s inside the
  timeout); ArduPilot's bound on the integral, 5° past the limits of the proportional term (at
  the transition's first few m/s that term sits far past a limit, and the bound winds the
  integral 70° up).
* **Wind estimate**: `CopterGuidance` owns a `estimation::wind::WindEstimator` and feeds it
  every airborne tick. Thrust acts along the thrust frame's `z`, so the specific force along
  its `x` and `y` is the air's push alone. Each axis inverts its drag model (bluff-body on the
  airspeed with the climb counted in, plus momentum, ArduPilot's and PX4's drag fusion) to air
  velocity, and a two-state linear Kalman filter on world wind fuses each axis with noise
  scaled by the drag's slope at the air the estimate predicts, or the measured air where that
  is steeper, as both stacks linearize at the state. Ticks climbing or sinking faster than
  1 m/s are skipped: a cambered wing climbing nose first lifts toward its belly, which the
  hover's drag model reads as wind (#608). A tailsitter
  hovers in `View::tailsitter`, so its thrust frame comes for free, and its span, with little
  drag, counts for little. Rejected: a full EKF with drag fusion, as both stacks run inside
  their navigation filters (the backends hand over a clean state, so inverting the model first
  leaves a linear filter); one isotropic drag model (a flat plate's push follows its normal,
  not the wind, which is what made the lean-chasing weathervane spin in #417); and estimating
  from the lateral loop's integral (it carries the push, not the wind, with the loop's lag);
  the slope at the measured air alone (bluff drag has none in still air, so a wrong estimate
  stayed there, #608).
  VTOL guidances pause it outside copter flight, and a quadplane while its pusher thrusts
  along the body. The estimate reaches telemetry through `Guidance::wind`, not the link yet.
* **Stabilizer**: the inner loops, attitude then body rate, from setpoint error to
  `ControlOutput` (setpoint units: `Setpoint` rustdoc; each loop's form:
  [loop shapes](../../crates/lapwing/src/controllers/README.md#loop-shapes)).
* **Mixer**: maps thrust and moments to `ActuatorCommand`'s generic motor and servo slots. The
  mixer sets what each slot means; the backend's mapping (e.g. `ActuatorMapping`) sets which
  channel it drives. `TableMixer` covers multirotors and thrust-and-servo frames with one table
  per frame (a row per slot). A lift+cruise VTOL flies two actuator sets at once, so
  `ControlOutput::cruise` carries the pusher's thrust and the surfaces' moments beside the lift
  rotors' `thrust` and `moments`, and the table's pusher and servo rows take it (PX4 splits
  rotor and surface torque the same way, `Standard::fill_actuator_outputs`). It's an
  `Option`, `None` for every other frame, so their stabilizers and tables don't change.
  Rejected: PX4's body thrust vector (`thrust: Vec3`), which still needs a second moment set
  and has no lateral-thrust consumer; and a composite mixer over two tables, which needs slot
  offsets on `TableMixer` and a second overlap check.
* **TelemetryPublisher**: receives each tick's `TelemetryRecord`. A tuple `(A, B)` fans out to
  both, and `()` is the no-op sink (`lapwing::composition`).
* **View**: `View<T>` runs any guidance or stabilizer in a body frame rotated by a constant: the
  state goes in rotated, and a stabilizer's moments come back in the body frame. A tailsitter
  hovers on the copter guidance and stabilizer in `View::tailsitter` (90° in pitch), where
  nose-up hover reads level, away from the airplane frame's Euler singularity, as ArduPilot's
  tailsitter AHRS view does (PX4 instead keeps a hover body frame and views its fixed-wing
  controllers). The view's Euler angles are singular at forward flight, which the transition
  pitches toward, so `CopterStabilizer` takes its attitude error from quaternions (tilt of the
  thrust axis, then heading, as PX4's multicopter attitude control does) rather than Euler
  differences, and its loops output body rates at any attitude.

## Flight Stabilization Loop

Each `FlightLoop::step` does the following; this section is the reference for tick ordering.

* The commander sees the **previous** tick's state; guidance and the stabilizer see this tick's
  **fresh** estimate.
* `FlightLoop::prime` runs once before the first tick: `state(Duration::ZERO)`, then
  `Guidance::prime` and `Stabilizer::prime` with that state.
* **`Command::arm` gates the motors.** A disarmed tick still runs the commander, the estimator,
  `actuate`, and telemetry, but skips guidance, the stabilizer, and the mixer: it actuates
  `ActuatorCommand::default()` (motors off) and records `armed: false`, a neutral, idle
  setpoint at the current heading with zero control and a copter flight mode, so nothing winds
  up on the ground.
  Each disarmed → armed edge (including the first armed tick) re-primes guidance, then the
  stabilizer, from the fresh estimate, so integrals start from zero and the heading hold latches
  where the vehicle points. Armed at [ground idle](../glossary.md), `CopterStabilizer` holds its
  integrals and keeps them out of the moments for the same reason, so they neither wind up
  against the ground nor push a trim into it, and a liftoff without disarming starts from the
  trim the last flight built ([#397](https://github.com/wboayue/lapwing/issues/397)); the
  heading target follows the vehicle, which can't turn to it on the ground
  ([#443](https://github.com/wboayue/lapwing/issues/443)). Guidance marks the setpoint
  `idle`, since only it knows the pilot's throttle and the mode: thrust alone can't tell,
  because the altitude loop asks for zero thrust in the air (shedding a climb) and a piloted
  idle throttle needn't be exactly zero. Altitude-hold, waypoint, and land flight read the
  ground themselves (`GroundConfig`): a descending target the vehicle doesn't follow for a
  second means the ground holds it up, unless that second starts with it crossing faster
  than 1.5 m/s, as PX4's ground contact requires (`LNDMC_XY_VEL_MAX`): at full tilt, a fast
  leg down to a low waypoint can't follow its target either, and idled at 0.66 m on the sim
  ([#720](https://github.com/wboayue/lapwing/issues/720)). Only the start: gated
  throughout, a landing in a 12 m/s crosswind slid past the limit and never idled. A VTOL's
  descent stopped while its [wing may carry it](../glossary.md#wing-may-carry) isn't the ground
  either (`Guidance::wing_may_carry`,
  [#1068](https://github.com/wboayue/lapwing/issues/1068)): in rising air the sim's quadplane read
  landed, its lift rotors idle, for up to 23.8 s in the air. On the ground in a wind that leaves a
  quadplane flying its land against its gear, its lateral, angle, and rate integrals winding up:
  X-Plane's Alia reared up 10 times past 8° in 160 s. So once it has flown exactly no
  collective, still, for the touchdown hold, it rests (`rests_under_a_wing`): level, at its present
  heading, idle, with the lateral loop cleared, and still read as in the air. In rising air a wing
  can hold it still in flight too, past the 0.3 s a false landed reading may last (#1067), and it
  rests there for as long as the wing does: the first sink ends it. On the sim that is 0.54 s at
  most over 1,728 lands through updrafts in 0–16 m/s of headwind, but 8.1 s, level, in 10 m/s of
  headwind and 1.5 m/s of updraft, which those lands leave out. On a land without an airspeed the
  [ground check](link.md#ground-check)'s pushes break the rest; the setpoint stays idle through
  them, so the integrals stay held. With no horizontal velocity, as after a lost position, a
  vehicle never rests there, since nothing says it stands still, but the
  [pushes](link.md#ground-check-position-lost) still tell the ground, and it disarms. Against the same land without the
  rest, it costs at most 1.13 m of height within 3 s and 4.6° more peak tilt, and none disarms in
  the air. On an airspeed sensor frozen at the cruise airspeed it costs at most 1.5 m and 8.8°, and
  lasts 2.0 s over the 1,728 lands (5.5 s with the CG 2 cm off in pitch) and 7.9 s in 10 m/s; with
  no reading, 0.73 s over them and less height. The wing starts a rest and the rest then holds by
  itself: ended by each lull under the airspeed limit, moments reached 1.00 in gusts, their limit.
  Rejected: counting a collective up to 0.15 of hover's as none, which idled for up to 11 s in the
  air. Rejected for the fast leg: no
  large tilt request, as ArduPilot's land detector requires (`LAND_CHECK_LARGE_ANGLE_RAD`, 15°),
  which kept a landing in an 8 m/s crosswind from ever idling; and low filtered acceleration
  (`LAND_DETECTOR_ACCEL_MAX`), which a steady cruise passes. Entering one of those flights, a
  vehicle whose last setpoint idled reads landed if it is at most 1 m (`airborne_height_m`) above
  the ground it last stood on, where it armed or last landed; a VTOL its wing hands to the rotors
  doesn't, unless a quadplane stands still within 1 m of that ground's height, with too little
  airspeed for its wing to carry it. A vehicle read as landed that sinks
  faster than 0.5 m/s for 0.1 s is in the air
  ([#1067](https://github.com/wboayue/lapwing/issues/1067),
  [#718](https://github.com/wboayue/lapwing/issues/718)): a throttle chopped below the arming
  height, or a landed vehicle off a ledge, which on the sim hit the ground at 7 m/s from 3 m
  without it. PX4's `MulticopterLandDetector` leaves landed on vertical speed too, past 0.625 m/s
  (2.5 times `LNDMC_Z_VEL_MAX`); ArduPilot's `Copter::update_land_detector` only on throttle. Each
  needs the other: a wing holds a VTOL level, so no sink shows (alone, the exit left the sim's
  quadplane idling up to 12.5 s in rising air). Rejected: requiring stillness on entry, which saves
  0.1 s in the air, and on the ground leaves a vehicle whose speed estimate is noisy that tick at
  hover thrust; and a 0.2 m/s exit, which `ComplementaryFilter` passes for 0.5 s after its
  barometer steps 0.5 m. A climb lifts it off; waypoint flight's climb must
  be a quarter of the leash, so a waypoint just over the ground idles there instead of
  flipping between idle and a spool-up on the altitude estimate's noise. **Only a land goes
  down to the ground.** A waypoint says to be at a height, not to come down until something stops
  the vehicle, and the height estimate is tenths of a meter off, so waypoint flight holds a
  waypoint at the known ground (where the vehicle armed, or last read landed) `GUID_GND_CLR`
  (0.5 m) over it, and so one up to a leash (1 m) under it; a deeper one is flown as given, into a
  valley below the takeoff ([#1104](https://github.com/wboayue/lapwing/issues/1104)). On
  `FusionNav`'s estimate, in winds to 25 m/s, 0.4 m touched the ground in 14 of 224 flights on the
  sim, 0.5 m in 4, and 0.6 m in 2 (in the strongest winds the lightest are blown off the waypoint
  and stay up on the slope). On the way there the target comes down no lower than a 1:10 slope from
  the waypoint, and never climbs for it: dropped there at once, a 100 m leg from 3 m met the ground
  at up to 1.7 m/s. Rejected: the straight line from where the leg began, as ArduPilot's and PX4's
  legs descend (`SCurve::calculate_track` under `AC_WPNav`, PX4's `PositionSmoothing`), since
  straight down the line has no length and the estimate's noise along it raised the hover by up to 9
  m. **A vehicle that touches the ground there by accident climbs off** (ground higher than known, a
  height drifting high): the ground is where it touched, so the known ground rises to it, and the
  vehicle hovers `GUID_GND_CLR` over that. Left on the ground it would stand near hover thrust,
  unable to tilt into the wind, its integrals building. Three things read as a touch: a descending
  target the vehicle doesn't follow, as under a land; for the touchdown hold, standing still 0.1 m
  or more over a target that has stood at its waypoint for 10 s, near the known ground; and as long,
  keeping its height while carried off the waypoint, more than 1 m from it and faster than 0.5 m/s,
  since in the air it would tilt into the wind and come back. The 10 s let a vehicle that came down
  gently settle first: after a climb overshoots, after a bounce, or while the altitude loop's
  integral from a fast leg unwinds, it comes down to its target slowly enough to look still. Without
  them RealFlight's QuadCopterX ended a 100 m leg to 0 m hovering 2.0 m up, and on the sim 95 of 675
  takeoffs to 0.3 to 0.6 m hovered up to 2.1 m up, none having touched; with them none of those did.
  Height noise can still pass for a rest ([limits](#limits-of-a-low-waypoint-hover)). A vehicle that
  came down with a jolt, from sinking faster than 0.4 m/s to still within 0.3 s, hit something, so
  it waits only the hold, while it stays within 0.1 m of there: made to settle too, RealFlight's
  stood on the ground for up to 12.9 s in 34 kph of wind, against 1.1 to 2.5 s. Its touches came in
  at 0.71 to 1.62 m/s and 22 of 23 stopped within 0.20 s; a hover brakes from 0.16 m/s at most in
  that time, though a stop allowed 0.4 s takes an arrival at the hover for a hit. The cost is a
  gentle touch only this reads, which waits on the ground up to 10 s longer. Rejected: 5 s (11 of
  the 675 still raised); needing 0.15 m or more over the target instead of the 10 s, or a height
  steady within 3 to 5 cm (after a real touch 7 to 53 of 432 still met the ground a minute on,
  against none); ignoring the 3 to 5 s after a climb (21 to 86 of 675); and, beside the 10 s,
  needing 0.15 m or a rest of 3 s: either raises none of 360 hovers of 10 min at 0 m, where noise
  otherwise raises 43, but leaves 37 or 30 of 432 flights standing on the ground from 25 to 30 s
  after the waypoint went low, against 14. Rising air that lasts can look like the first two, and
  more wind than the vehicle can fly against like the third; the climb then costs height, not lift.
  On `FusionNav`'s estimate the height reads up to half a meter off after a touch, so the hover over
  it isn't 0.5 m clear at once: the vehicle can meet the ground again, as 38 of 432 did 25 s after
  the waypoint went low, in still air; 55 s after, none did. The raises add up to at most
  `GUID_GND_RAISE` (2 m) until the next landing or arming; past that a touch sinks on and idles as
  under a land, and stays down until a land disarms it, a climb stick lifts it, or a waypoint is
  more than a quarter of the leash above both where it landed and where it now reads, so a height
  drifting low lifts nothing. Wind can carry one that touches past 10 m, and a tilted touch can
  throw a tailsitter up, where the estimate loses its velocity
  ([limits](#limits-of-a-low-waypoint-hover)). A land that touches down tilted waits until the
  estimated sink fades ([#1114](https://github.com/wboayue/lapwing/issues/1114)): of 1,200 lands
  from a raised or low hover, 21 took more than 15 s to disarm, 93 s at most, against 6 of 1,200
  lands from 3 m, 47 s at most. Of 10,800 low hovers through rising air none idled in the air, and
  the hover of a multirotor or quadplane ended up to 2.43 m high. Rejected: idling where it touched,
  since the wind drags a vehicle at low thrust along the ground before the touch is read: on the
  sim, of 100 flights of five multirotors on the true state, on ground 0.3 to 1 m higher than known
  in 4 and 6 m/s of wind, 20 slid past 10 m, one 104 m, against none climbing off, and without
  reading the drag, climbing off slid as many. Rejected: restarting the lateral and altitude loops
  at the climb, which changed nothing. Landing on such a waypoint, as guidance once did, needed a
  guess between landing and hovering low, and each rule that made it land better made a low hover
  worse: the designs tried are in [#1106](https://github.com/wboayue/lapwing/issues/1106).
  Rejected: reading the ground from low thrust, as ArduPilot's and PX4's land detectors
  do (`Copter::update_land_detector`, `MulticopterLandDetector::_get_ground_contact_state`),
  since a target at or just under the ground holds 78–92% of hover thrust
  ([#717](https://github.com/wboayue/lapwing/issues/717)). Spooling up for a liftoff
  flies, not idle: the yaw I term builds the trim against the ground still holding the
  heading. Rejected: clearing the integrals at idle restarts QuadCopterX's yaw trim at every
  liftoff (on the sim's second altitude-hold hop, a 4.6° heading swing against 1.0°, liftoff
  read at 5 cm); decaying them, as ArduPilot's piloted modes do
  (`reset_rate_controller_I_terms_smoothly`), swings 4.5°; and
  dropping the moments at idle, as ArduPilot's `GROUND_IDLE` mixes none, would also cut
  attitude control for a throttle chopped in the air, which ArduPilot only drops after 400 ms
  (`Copter::set_throttle_zero_flag`). Arming primes the I terms to zero, as PX4 resets its rate
  integral while disarmed (`MulticopterRateControl::Run`) and ArduPilot with the motors stopped
  (`AC_AttitudeControl::reset_rate_controller_I_terms`), so a trim the I terms hold restarts at
  the first liftoff after arming. A yaw trim large enough to swing the heading meanwhile goes
  in the airframe's `yaw_trim` (`STAB_RATE_TRIM_Z`), a constant the rate loop adds in flight and
  leaves out at idle, as ArduPilot's helicopter `H_YAW_TRIM` (`AP_MotorsHeli_Single::get_yaw_offset`):
  on the sim's QuadCopterX yaw the first altitude-hold liftoff swings 1.0° on it, against 4.1°.
  Rejected: keeping the I terms across a disarm, which neither autopilot does, swings 4.1° from
  a cold start all the same and carries one flight's windup into the next arming; seeding them
  from the last flight needs that flight's trim learned and saved, the same trim, set by hand
  ([#712](https://github.com/wboayue/lapwing/issues/712)). A land the
  commander disarms (a copter's about 1.9 s after touchdown, on its [pushes](link.md#land-push))
  idles first, once guidance reads the ground (about 1.4 s), but for the pushes still to come; one
  held armed (a link's) idles at zero thrust after them. `arm` is a level the commander
  returns every tick; arming checks are commander-side policy ([#136](https://github.com/wboayue/lapwing/issues/136),
  [link failsafe](link.md#link-failsafe)).
* **The copter's rate path** (`CopterStabilizer`): the rate loop flies the body rates through
  a two-pole Butterworth low-pass (`gyro_cutoff_hz`, 40 Hz, PX4's `IMU_GYRO_CUTOFF`), and its D
  acts on the filtered measured rate, not the error, so a setpoint step has no derivative kick
  (PX4's `RateControl`). The angle loop reads the attitude, so the filter sits in the rate loop
  alone. The filter's lag is the price: at 40 Hz it costs `quad_x`'s designed rate loop most of
  its margin unless the design models it (#373). On the sim's robustness noise (0.1 rad/s at
  90 Hz), 40 Hz passed the most rows; 20 Hz (ArduPilot's `INS_GYRO_FILTER`), 30 Hz, and 50 Hz
  and up lost clean ones. A D low-pass on the error, ArduPilot's `ATC_RAT_RLL_FLTD`, lost
  rows at 20 and 40 Hz. Ahead of the low-pass sits an optional notch for one vibration tone
  (`gyro_notch`, off by default), ArduPilot's fixed harmonic notch in form (`NotchFilter`,
  `INS_HNTCH_FREQ`/`_BW`/`_ATT`: a biquad of finite depth, its band edges geometric about the
  center) and in place (notch, then low-pass, as ArduPilot's `apply_gyro_filters` and PX4's
  `FilterAngularVelocity` order them). A low-pass barely touches a tone just above its
  cutoff: at `racer`'s 75 Hz the sim's 90 Hz tone kept the noise rows from settling. With a
  notch at the tone (90 Hz, half that wide, 40 dB) `racer`'s low start passes, and flown on
  every row it changes none; PX4's full notch (20 Hz wide) failed earlier. It notches roll
  and pitch only, where ArduPilot and PX4 notch all three axes: with yaw notched too, `quad_x`
  failed its yaw step spec on one seed of five from both starts (#597). The design models the
  notch with the low-pass (`GyroFilters`), since the rate loop's P and D act through it: on a
  `quad_x`-like axis a notch near the crossover (40 Hz) left out flies the loop 7.7° short of
  its margin.
* Telemetry is published after `actuate`, with the whole tick in one `TelemetryRecord`,
  including the limits it hit: guidance, the stabilizer, and the mixer each report a `Saturation`
  for their last call (only they know what they clipped), and the loop merges them (none while
  disarmed). It holds the estimator's health too (`StateSource::estimator_health`, `None` for a
  source with no estimator), so a log from the board says when its estimate was trusted. A
  default method keeps each simulator backend free of it; the cost is that a source wrapping
  another must forward it, which `ComposedVehicle` and `Sensed` do. Rejected: each host setting
  the health on the record itself, glue every host (examples, firmware, HIL) would repeat, as
  the failsafe's health glue is (#882).

```mermaid
sequenceDiagram
    participant FlightLoop
    participant Commander
    participant Vehicle
    participant Guidance
    participant Stabilizer
    participant Mixer
    participant TelemetryPublisher

    FlightLoop->>Commander: next_command(dt, state)
    Commander-->>FlightLoop: Command
    FlightLoop->>Vehicle: state(dt)
    Vehicle-->>FlightLoop: VehicleState
    Note over FlightLoop: disarmed: skip to actuate(default)
    FlightLoop->>Guidance: guide(dt, FlightRegime, ControlInput, VehicleState)
    Guidance-->>FlightLoop: Setpoint
    FlightLoop->>Stabilizer: stabilize(dt, Setpoint, VehicleState)
    Stabilizer-->>FlightLoop: ControlOutput
    FlightLoop->>Mixer: mix(ControlOutput)
    Mixer-->>FlightLoop: ActuatorCommand
    FlightLoop->>Vehicle: actuate(ActuatorCommand)
    FlightLoop->>TelemetryPublisher: publish(TelemetryRecord)
```

### Limits of a low waypoint hover

What waypoint flight doesn't hold at a waypoint at the known ground, measured on the sim with
`FusionNav` unless said ([#1104](https://github.com/wboayue/lapwing/issues/1104)):

- **Height noise raises a hover that touched nothing**, about 0.6 m each time: a second of it 0.1 m
  over the target reads as a rest. Of 6,264 takeoffs to 0.3 to 0.6 m, 137 pass 1.1 m within 60 s,
  1.6 m at most; of 360 hovers at 0 m, 43 do within 10 min, 1.8 m at most. It costs height only, and
  a land ends it.
- **A tailsitter can climb away after touching higher ground.** Sent back from a 20 m leg to 0 m
  over ground 0.7 to 1.5 m higher than known, 26 of 195 flights of the eXplora pass 5 m (21 m at
  most) and 9 of `tailsitter` (25 m). With the estimator failsafe on, 26 (6.5 m at most, then down)
  and 10 (51 m). It is the estimate after a tilted contact: it keeps a lean the ground has taken
  off, reads a false velocity, and the vehicle flies on that
  ([#1114](https://github.com/wboayue/lapwing/issues/1114)). The sim's flat contact levels a vehicle
  in one tick, which makes it worse: leveled at 60 or 120°/s instead, no flight passes 5 m. In one
  traced flight `tailsitter`, raised after standing for 10 s, leans from 6 to 56° within 0.2 s of
  lifting and touches again; why it leans so far isn't known.
- **Wind carries a vehicle along ground it brushes.** In 6 m/s, on ground 0.3 to 0.7 m higher than
  known, the Quail X4 and QuadCopterX pass 10 m in most flights. Over the five multirotors on flat
  contact, in still air and 4 and 6 m/s, 0.3 to 1 m higher, failsafe on, 172 of 1,000 pass 10 m, 191
  m at most; with the contact leveling at 60°/s, 115 still do, 23 m at most, their position never
  lost. None of 100 on the true state does, nor of 180 of the Quail X4 on its box corners.
  RealFlight's QuadCopterX passes 10 m in 0 of 6 flights in 22 kph at 0.3 to 0.5 m, where the sim's
  does in 36 of 48, and in none of 24 flights in 22 and 34 kph to 1 m, 5.0 m at most; its ground
  tips a vehicle level over 0.1 to 0.6 s, which the estimate follows.
- **Ground about 0.5 m higher than known can hold the vehicle for the whole hover**, in still air
  and in wind: that is the height it hovers at, so nothing reads a touch
  ([#1094](https://github.com/wboayue/lapwing/issues/1094)). RealFlight's QuadCopterX stands there
  for 55 s in still air, its moments up to 0.58 of full, and for 52 s in one of two flights in 22
  kph. A land from rest idles the motors, and the script's (`WaypointFollower`) then never disarms,
  since it waits for a descent. A land over the link does, except on a vehicle with a wing that isn't
  told it has landed ([#1069](https://github.com/wboayue/lapwing/issues/1069)).
- **Sinking air that lasts raises the hover:** of 80 drops from 3 m to 0 m, 21 are raised when it
  stops 9 s after the waypoint goes low and 46 when it stops after 15 s; of 80 legs of 100 m, none
  and 9.
- **A strong rising gust can tumble the eXplora.** In 6 m/s for 2 s, low over ground 5 m lower than
  known, one noise seed of five loses control: with no estimator failsafe it ends 141 to 156 m up,
  and with it one of three flights ends 70 m up.
- **A leg turned back short raises some vehicles that touched nothing:** sent back from a 20 m leg
  at 0 m, the eXplora and `tailsitter` in 24 of 40 flights each, 2.3 m at most, and the Alia in 28
  of 40, 2.4 m at most; the multirotors and `quadplane` in none.

## Real-Time Loop Management

`RealTimeRunner` (sitl) implements the timing around `FlightLoop::step`:

* Runs at a fixed frequency (e.g. 250 Hz) validated at construction (`RealTimeRunner::new`
  rejects non-positive or non-finite rates and periods that aren't a representable non-zero
  `Duration`).
* Primes the loop, then steps it (`FlightLoop::step_timed`) with the nominal period and the
  measured time since the previous step started, and sleeps to the next accumulated deadline.
  The pipeline steps by the nominal `dt`; the measured time rides on
  `TelemetryRecord::elapsed`, so a publisher pacing its streams on it keeps their rates through
  an overrun or resync, which nominal `dt`s undercount
  ([#81](https://github.com/wboayue/lapwing/issues/81)). The ARK FPV firmware measures it
  the same way, but its `dt` isn't nominal: the IMU's clock paces the loop, and its period
  against the MCU's (0.6% fast on the bench) is measured and smoothed (`SamplePeriod` in
  `lapwing-drivers`), so the estimator integrates the gyro over the tick's real length
  ([#130](https://github.com/wboayue/lapwing/issues/130)).
* Checks the `ShutdownSignal` before each tick; SIGINT or SIGTERM (Unix) / Ctrl-C or Ctrl-Break
  (Windows) set it once installed, and a second stop signal terminates the process.
* Catches up when up to 100 ms behind: deadlines accumulate, so simulator jitter is absorbed by
  back-to-back ticks and the sum of nominal `dt`s keeps tracking wall time (dropping those ticks
  would slow every `dt`-based clock: integrators, pacing, failsafe timeouts). After a longer
  stall (e.g. a simulator reconnect) it drops the missed deadlines and resyncs rather than
  replaying them, since a long burst would step stale state; heavy resyncing therefore slows
  `dt`-based clocks, unless they follow the simulator's (below). Feeding the pipeline the measured time instead was rejected: a stall would
  hand the integrators one huge step.
* Under `run_on_sim_clock`, each tick's `dt` follows the simulator's clock. RealFlight and
  X-Plane run their physics on their own clocks whatever pace the loop keeps: RealFlight's
  follows the wall's at any exchange rate
  ([finding](../findings/realflight-physics-follows-the-wall.md)), and X-Plane's runs ahead of
  it ([finding](../findings/xplane-long-frames-step-ahead.md)). On a host that ticks a 250 Hz
  loop at 190 Hz, a nominal `dt` covers 24% less physics than each tick saw, and the estimator
  undercounts every turn until it rejects the GNSS
  ([#874](https://github.com/wboayue/lapwing/issues/874)). So before each tick the runner
  reads the simulator's time from the loop, and `SimClock` measures the simulator seconds per
  second of the loop's own time (its ticks times the period) over the last second; the tick's
  `dt` is the period times that ratio, within [0.5, 5] (RealFlight's 60 Hz display lock reads 4.2), and the period while the window spans
  under half a second (after starting, a pause, or a jump in simulator time). Ticks stay paced
  on the host's clock. A resync doesn't restart the window: a host steadily too slow resyncs
  every few tenths of a second while the simulator steps the same each tick.
  Rejected alternatives:
  * Pacing ticks on simulator time gives the same loop time, but moves the wall rate
    (270–300 Hz at X-Plane's ratios) and the slow-host watch's nominal rate with it.
  * Stepping each tick by the simulator time since the last is exact over a lap, but the
    simulator's time arrives unevenly: X-Plane's in frame-sized jumps (`dt` swung 1.6–14 ms,
    [#789](https://github.com/wboayue/lapwing/issues/789)), and RealFlight's per-exchange
    steps from 0 to over 100 ms. A step of 0.2 s handed to the estimator whole lost the
    estimate on every seed of a simulated GNSS route, as its IMU timeout restarted it.
  * Measuring simulator seconds per host second, as X-Plane's examples did before, misses a
    slow host: the simulator keeps the wall's time, so the ratio reads 1 while each tick
    covers more of it.
  * Compensating in the estimator (gyro scale-factor noise growing with the turn rate) held the
    GNSS route on the sim but widened the tilt uncertainty past the 5° limit on real board
    logs, and ArduPilot's EKF3 and PX4's EKF2 carry no such term (#874).

  Stalls of 0.2 s or more still lose the estimate whatever the `dt`: the IMU never saw the
  rotation inside the gap. The tick-rate screen keeps catching them.
* Returns `RunStats` (ticks, elapsed, average rate, overruns, skipped ticks, slow stretches and
  time slow, and the loop time: the `dt`s summed). The examples write it beside the recording as a `RunSummary` sidecar
  (`<stem>.summary.json`), so a run's tick rate is screened from data, not log lines.

Wiring a vehicle means one implementation per trait (commander, `RealFlightVehicle`, guidance and
stabilizer with an airframe's gains, the airframe's mixer, `LinkPublisher` via `FcLink`), a
`FlightLoop`, and a `RealTimeRunner::run_with` whose callback polls the link so params are served
between ticks. Runnable code: the [`lapwing-sitl`
README](../../crates/lapwing-sitl/README.md#running-the-loop) and
`crates/lapwing-sitl-realflight/examples/`.

### Board runtime

On a board, scheduling and hardware access are split between two frameworks, each doing one job:

* **RTIC 2 owns scheduling:** the tasks, their priorities, what paces the flight task (the
  IMU's data-ready interrupt: a hardware task reads each sample and spawns a tick on every
  few samples' mean, so each tick takes the freshest motion with no phase drift against a
  second clock, [#130](https://github.com/wboayue/lapwing/issues/130)), and the channels between tasks
  (`heapless::spsc` queues, lock-free, on the flight task's paths; `rtic-sync` channels, which
  take short critical sections, elsewhere). The flight task preempts every other task (NVIC
  priorities) and RTIC checks priority ceilings at compile time, so a slow USB or log task can't
  delay a tick; only the drivers' short interrupt handlers run above it.
* **`embassy-stm32` owns the hardware:** clocks, GPIO, SPI, I2C, UART, USB (`embassy-usb`),
  timers, and DMA. Its async drivers are awaited inside RTIC's async tasks; their interrupts are
  bound with `bind_interrupts!`, and RTIC's dispatchers take only interrupts no driver uses.
  `embassy-time` runs on its own hardware timer (TIM12, named rather than `time-driver-any` so
  a release can't move it onto a motor timer) for the drivers' timeouts and never paces the
  flight task. Its timers wait in a generic queue: the default queue lives in the Embassy
  executor's tasks and doesn't link without it. `embassy-stm32` enables its interrupts at the highest NVIC priority by default;
  the firmware sets each one to a level just above the flight task instead. Their handlers are
  short, and the levels above stay free for hard timing such as DShot
  ([#135](https://github.com/wboayue/lapwing/issues/135)).
* **`FlightLoop` stays sync:** the flight task reads the latest sample and hands commands to the
  output driver; async I/O happens in other tasks, outside `step`.
* **Autotune in the flight task:** the supervisor runs between ticks in the flight task, after
  the link's poll (`lapwing_link::autotune::serve`), and work a tick can't hold whole (a noisy
  window's fit, an angle design) runs a slice a tick there too, not in a lower-priority task
  (rationale: [autotune](autotune.md#autotune)). Each tick dropped to an overrun is a stall
  the supervisor is told of (`Autotune::note_stall`).
* **One blocking task, at priority 0:** the on-board flight log (#408) writes FAT32 files,
  `embedded-sdmmc` keeping the directory and `lapwing_drivers::fat_log` the data, both
  synchronous, over embassy's SDMMC driver, whose commands and card-busy waits spin anyway. Its
  task runs each driver call to completion with `block_on` at RTIC priority 0, below every other
  task (the firmware has no `#[idle]`, which would take that level), so it only ever runs in time
  nothing else wants: a card's 216 ms write delays no tick and no sensor read, and a card that
  never answers stalls only the log. The flight task hands it
  bytes through a lock-free ring, frames whole, dropping and counting the newest when the ring is
  full ([`log_store`](../../crates/lapwing-drivers/src/log_store.rs),
  [measured](../findings/ark-fpv-sd-card.md)).

Rejected: the Embassy executor (pure Embassy). One executor is cooperative, so any task that
doesn't yield delays the flight task; keeping it preemptive takes an `InterruptExecutor` per
priority level, which rebuilds RTIC's priority model by hand without its compile-time checks.
Rejected too: `stm32h7xx-hal`, which carries the drivers but has had no release since March 2024
and has no async USB or timer DMA.

For the log's writes, rejected: a plain FAT32 file through `embedded-sdmmc`, which writes one
block per command. It kept up on a short bench run, but armed for 35 minutes it dropped 3,663
frames: the card slowed for minutes at a time, a 4 KB append took up to 216 ms, and the ring
filled ([finding](../findings/ark-fpv-sd-card.md)). Each log is instead a file in a run of
contiguous clusters reserved when it opens and written in 16 KB multi-block writes, which the
same card held at 200 KB/s with a tenth of the writer's time; the FAT keeps the card readable
on a computer. The run is found by the disarmed probe, scanning the FAT once per disarm (later
probes and the create on arming only check the run's own FAT entries are still free): a scan at arming grows with the
card's fill, up to 0.5–1.5 s on a full card, near or past the 1.4 s the ring holds
([finding](../findings/ark-fpv-sd-card.md#creating-a-log)). Rejected too:
raw blocks with no file system, which would need a host tool to read the card; and an async
FAT library (`embedded-fatfs`), unreleased (a git dependency) when chosen. An async task at
priority 1 instead of the blocking one at 0 would share its level with the sensor tasks, which
the card's spinning waits would then delay.
