# Glossary

Control and airframe terms as this repo uses them, for readers who aren't controls specialists.
Code comments and docs link here instead of redefining a term.

**Airframes and flight**

- **Regime / flight mode:** a `FlightRegime` is what the commander asks for (copter or plane);
  a `FlightMode` is what guidance is flying, including the transitions between the two.
- **Copter / hover:** rotor-borne flight; the rotors carry the weight and tilt to move.
- **Plane / wing-borne:** forward flight where the wing carries the weight and control
  surfaces steer.
- <a id="wing-may-carry"></a>**Wing may carry:** a VTOL whose wing could be holding it up,
  whatever its rotors do, so a descent that stops isn't proof of the ground
  (`Guidance::wing_may_carry`): outside copter flight, and for a quadplane also in copter flight
  at half its least transition airspeed (`TRAN_ASPD_MIN`) or more, or at an unknown airspeed
  (no reading for `TRAN_ASPD_HOLD`) once it has left copter flight since it armed, or on a land
  until its [ground check](#ground-check) finds the ground. Wider than wing-borne, which is plane
  flight. A quadplane says so on a land return too, where its rotors hold it level under a land.
- <a id="ground-check"></a>**Ground check:** how a quadplane landing without an airspeed tells the
  ground from rising air that holds it on its wing: its lift rotors push up briefly (a **push**),
  twice, and it stands on the ground if neither moves it (`GroundCheck`, `GNDCHK_*`). The pushes
  are longer once its position is lost.
- <a id="land-push"></a>**Land push:** how a copter's land tells the ground: flying little thrust
  without falling, it pushes up briefly, twice, and it stands on the ground if neither moves it
  (`LandPushConfig`, `GUID_PUSH*`). The [ground check](#ground-check) is a quadplane's.
- <a id="land-return"></a>**Land return:** a quadplane's flight back to its land point, at the
  height it is at, when a land starts far from it, as after a back transition from cruise
  (`LANDRET_*`). Not a return to launch.
- **Tailsitter:** a VTOL that hovers nose-up on its propellers and pitches 90° over to fly as
  a plane (the eXplora). `View::tailsitter` flies its hover on the copter controllers in a
  rotated frame.
- **Quadplane / lift+cruise:** a VTOL with separate lift rotors for hover and a pusher
  propeller for cruise (Titan Cobra, Alia 250).
- **Transition:** the handover between regimes. Forward: copter to plane, gaining airspeed
  until the wing carries the weight. Back: plane to copter; a quadplane's back transition pitches
  the nose up to slow it, as the pusher stops and the wing carries less and less.
- **Quadchute / fallback:** a VTOL giving up plane flight for copter flight on its own: a
  forward transition that times out, rolls too far, or loses too much height (`TRAN_ALT_LOSS`,
  a tailsitter's), or plane flight below its minimum height (`TRAN_FW_MIN_HGT`). Plane flight is
  then refused until copter flight is asked for, and a waypoint is flown as a hover where copter flight took over; sticks keep flying (PX4's
  name; `ModeRefusal` says why). A quadplane's lift rotors take all the lift at once, without
  the back transition's ramp.
- **Blend:** during a quadplane transition, the hover and wing-borne setpoints flown together,
  each weighted by a lift share (`Setpoint::Blend`).
- **FBWA (fly-by-wire A):** plane stick mode where the sticks command bank and pitch angles
  and the loops hold them; centered sticks fly level.
- **Acro:** stick mode where the sticks command rotation rates; centered sticks hold the
  current attitude.
- **Altitude hold:** copter stick mode where the throttle stick commands a climb rate instead
  of thrust: centered holds the height, up climbs, down sinks (ArduPilot's AltHold, PX4's
  Altitude mode). The other sticks command attitude as usual. `ControlInput::AltitudeHold`.
- **Ground idle:** armed on the ground with the motors idling: the piloted throttle at or
  below `idle_throttle`, or guidance reading the vehicle landed (`GroundConfig`) with nothing
  asking it up, or at rest with no thrust in a wind its [wing may carry it](#wing-may-carry) in.
  The setpoint is marked `idle`; the stabilizer holds its integrals and keeps
  them out of the moments, and the heading target follows the vehicle. A piloted throttle
  chopped in the air idles the same way. ArduPilot's `GROUND_IDLE` spool state.
- **Contact point:** a point of the frame that touches the ground in the simulator (a box's
  corner, a leg's tip), pushing back like a spring and damper the deeper and faster it sinks.
  A copter on contact points can rest unevenly, pivot on one, and tip over (`ContactPoints`).
- **Corner hold:** a simulator's ground keeping one corner of the frame down while thrust lifts
  the rest, so the frame turns about that corner; RealFlight's does on the Quail X4's box, the
  in-repo sim's only as a stress case, a point pinned for a set time (`SimCopter::with_pinned_contact_point`).
- **Maneuver:** a scripted sequence of body-rate segments flown by `ManeuverRunner` (a roll,
  a loop, a doublet), then a recovery to level.
- **Path hold:** a maneuver segment's steering back onto its path (a roll's line, a loop's
  circle) with pitch and yaw rate on top of its own rate, harder the further off it
  (`maneuver::PathConfig`). Without it a roll sinks as its lift tips over.
- **Prop wash:** the propeller's slipstream; on a tailsitter it flows over the elevons, so
  their authority grows with thrust as well as airspeed, and damps the wing's turns where it
  covers the span, the only damping in a hover.
- **Pitch speed:** the airspeed at which a fixed-pitch prop stops pushing, about how far its
  blades screw forward per second; it falls with the motor's rpm, so at part throttle each m/s
  of airspeed takes more of the thrust (the sim's `ThrustFalloff::PitchSpeed`).
- **Companion (computer):** the computer beside the flight controller that manages the
  mission (plans, sequencing, replanning, later perception) and speaks to ground stations; the
  flight controller flies and keeps the vehicle safe without it
  ([design principles](../architecture.md#design-principles)).
- **Active source:** the one companion service (the ground-station bridge by default, the
  mission service while a mission commands the vehicle, later a planner) whose commands, arm and
  regime requests, and link heartbeat reach the flight controller; the others' are dropped, so
  one source flies the vehicle and only its going quiet starts the link failsafe
  ([pilot](architecture/pilot.md#pilot)).
- **Takeover:** the ground station taking control back from a mission by a deliberate act: a
  stick moved fast (PX4's `MAN_OVERRIDE_SPD`), an offboard setpoint, or an arm, land, or
  transition command. It stops the mission where it is; a stick held still never takes over.
- **Target horizon:** the targets the flight controller is flying toward: the current one
  (with the leg into it) and the next (`WaypointCommand::next_position_m`), so plane legs can
  turn before a waypoint. The companion replaces it as the mission advances
  ([link](architecture/link.md#target-horizon)).
- **Flight envelope:** limits the flight controller holds every command inside, whoever sent
  it: geofence, altitude, and distance from home. Not the autotune envelope (planned,
  [#657](https://github.com/wboayue/lapwing/issues/657)).
- **Offboard:** setpoints sent by a companion computer or ground station rather than sticks.
- **Failsafe:** what the vehicle flies on its own when the link goes quiet: a fallback
  commander takes over, a hold that lands if the link stays lost
  ([architecture](architecture/link.md#link-failsafe)).
- **Crash check:** disarming a copter that has crashed: its attitude stays more than 30° off
  the attitude setpoint, leaning past 15°, with its filtered acceleration under 3 m/s² and its
  speed under 10 m/s, for 2 s (upside down on the ground, as ArduCopter's `crash_check` does;
  `FS_CRASH_*`). Rate setpoints count nothing ([architecture](architecture/flight-loop.md#crash-check)).
  It can't arm again while it leans past the [arming lean](#arming-lean).
- <a id="arming-lean"></a>**Arming lean:** the most a copter at rest may lean from level to arm, 30°
  (`FS_ARM_LEAN`, ArduCopter's "Leaning" check). Past it an arm request is refused, the blocker
  named `Leaning` ([architecture](architecture/flight-loop.md#arming-lean)).
- <a id="liftoff-guard"></a>**Liftoff guard:** disarming a copter that tips over while lifting off:
  within 0.5 m of where it stood, more than 30° off the attitude setpoint, leaning past 15°,
  and not coming back, for 0.1 s (`FS_TKO_*`). It limits the damage of a tip rather than
  preventing one ([architecture](architecture/flight-loop.md#liftoff-guard)).
- **Descend:** coming down without a height estimate: level, sinking at a steady rate on the
  climb rate alone, until the ground stops the vehicle. Its touchdown is read by a **thrust
  cut**: a vehicle still for a second gets a brief drop in thrust, which only one in the air
  falls from ([architecture](architecture/flight-loop.md#estimator-failsafe)).

**Frames and signs**

- **NED / FRD:** the world frame is north-east-down, the body frame forward-right-down. Signs,
  units, and which quantities read positive up are in the `VehicleState` rustdoc
  (core `src/lib.rs`).
- **Roll, pitch, yaw / heading:** rotation about the body's forward, right, and down axes.
  Positive is right wing down, nose up, nose right. Heading is yaw measured clockwise from
  north.
- **Specific force:** what an accelerometer feels: the vehicle's acceleration less gravity. At
  rest it is the ground's push, 1 g up; in free fall it is zero.
- **Moment:** a torque about one body axis, the stabilizer's output alongside thrust.
- **Board rotation:** how the flight controller board sits in the airframe (yawed 90°, upside
  down, …), the `SENS_BOARD_ROT` param: it turns every IMU and magnetometer reading from the
  board's axes into the airframe's, after each sensor's own mounting on the board.
- **Hard iron:** the vehicle's own magnetic field (magnetized motors, screws, battery leads),
  which turns with it and adds a constant offset to every magnetometer reading; the `MAG_HARD_`
  params, subtracted.
- **Soft iron:** steel near the magnetometer that bends the Earth's field, stretching and
  skewing the readings of a full turn from a sphere into an ellipsoid; the `MAG_SOFT_` params, a
  symmetric matrix that maps it back.

**Control loops**

- **Setpoint:** the target a loop drives toward (an angle, a rate, a velocity).
- **Error:** setpoint minus measurement.
- **Control law:** the equation a loop applies to its error (and setpoint) to produce its
  command: a PID, the plane's path following (L1) or its height and airspeed (TECS). Changing
  one flies the same params differently. The sim's thrust law and the wind estimator's drag
  law aren't control laws: they model the vehicle and the air, not a controller.
- **Cascade:** loops nested outer to inner, each one's output the next one's setpoint. For a
  copter: position → velocity → attitude angle → body rate → moment. Inner loops run at least
  as fast and are tuned first. Each loop's form:
  [loop shapes](../crates/lapwing/src/controllers/README.md#loop-shapes).
- **PID:** a loop's output as the sum of three terms: **P** proportional to the error, **I**
  the accumulated error over time (removes steady offsets), **D** the error's rate of change
  (damps overshoot). Gains `p`, `i`, `d` (`controllers::Gains`) scale each term.
- **Feedforward:** output computed from the setpoint itself (e.g. the expected moment for a
  commanded rate) rather than from the error, so the loop doesn't wait to fall behind.
- **Time constant:** how long a first-order response takes to cover about 63% of a step. The
  plane attitude loop's P is its inverse: rate target = error / time constant
  (`PlaneStabilizerConfig::time_constant_s`).
- **Notch filter:** a filter that cuts one narrow band of frequencies and passes the rest,
  for a vibration tone (a motor's) that a low-pass just below it would barely touch; here a
  biquad on the roll and pitch rates ahead of the gyro low-pass
  (`CopterStabilizerConfig::gyro_notch`).
- **Integral windup / anti-windup:** while the output is pinned at a limit, the I term keeps
  growing and overshoots once the limit releases. Anti-windup stops it accumulating (a
  `max_integral` clamp (on the copter rate loop, the most moment the I term holds, as
  ArduPilot's IMAX), holding it while saturated in the error's direction, or fading it
  toward zero while saturated, as the TECS pitch integral does).
- **Derivative kick:** a D-term spike when the setpoint jumps or a loop starts with no previous
  sample; the loops skip it on their first tick, and a loop taking D on the measurement avoids
  the kick a setpoint jump causes
  ([loop shapes](../crates/lapwing/src/controllers/README.md#loop-shapes)). The copter angle
  loop's D acts on the error, so waypoint guidance ramps its tilt between lateral loop runs
  (`GUID_TILT_RAMP`) rather than stepping it.
- **D on measurement:** a PID whose D term damps the measured value's change instead of the
  error's: the same inside the loop, but a setpoint step moves the output through P and I only.
- **Free run:** a fitted model run forward on the recorded commands alone, never corrected by
  the measured rate. It shows whether the model explains the motion, where predicting one tick
  from the last measured rate looks right even when the model's lag or gain is wrong.
- **Trim:** the steady output that holds the vehicle in balance with no error (a plane's
  elevator at cruise, a hover's thrust, a multirotor's yaw moment against its props' unequal
  drag). A trim term carries it so the I term doesn't have to (a copter's `yaw_trim`).
- **Saturation:** a value pinned at its limit (tilt cap, thrust range, motor range). Reported
  per tick in `Saturation`, so outer loops and telemetry know the request wasn't met.
- **Headroom:** the margin left between a command and its limit, e.g. motor range kept free so
  differential thrust can still make moments at full collective.
- **Mixer:** maps thrust and moments to per-motor and per-servo commands for one airframe.
- **Thrust curve:** the stabilizer's map from the linear thrust setpoint to a motor command,
  the setpoint raised to `thrust_curve_exponent`. It undoes the motors' own curve: 0.5 for
  props, whose thrust goes as the command squared, so thrust is linear in the setpoint and the
  altitude loop answers as hard at any throttle.
- **Tilt / lean angle:** how far the body's up axis is from vertical, whichever way, 0° level
  to 180° upside down.
- **Tilt error:** how far the attitude's tilt is from the setpoint's, heading aside (the roll
  and pitch part of the attitude error).
- **Tilt cap:** the most a copter may lean to chase a position, leaving thrust to hold altitude.
- **Righting:** turning an overturned copter back upright. While both its tilt error and its
  tilt are past `righting_error_rad`, the attitude loop turns at the righting rate
  (`righting_rate_radps`), faster than its everyday cap.
- **Slew / slew rate:** a limit on how fast a value may change per second, so a step request
  becomes a ramp.
- **Jerk / jerk limit:** how fast an acceleration changes, in m/s³. A copter's tilt follows its
  lateral acceleration, so a jerk limit (`GUID_LAT_JERK`) leans it over gradually at a new
  leg instead of stepping the tilt setpoint, as ArduPilot's and PX4's trajectories do; a
  faster one (`GUID_LAT_BJERK`) swings it while braking or turning at speed (against a
  drift faster than `GUID_LAT_BSPD`).
- **Leash:** a limit on how far a moving target may run ahead of the vehicle.
- **Braking curve:** the speed toward a target that a set deceleration can still bring to zero
  on it, `√(2 · a · distance)` far out and proportional to distance close in (ArduPilot's
  square-root controller). Waypoint climbs and descents, and lateral legs, shaped
  (`GUID_LAT_ACC`) or braked unshaped (`GUID_LAT_BRK`), slow along one, so braking starts in
  time.
- **Deadband:** a band around zero where small inputs are ignored, so noise doesn't cause
  constant small corrections.
- **Leaky integrator:** a running sum that forgets: each tick it keeps a share of its last
  value (`e^(−dt/τ)` for time constant `τ`) and adds the new sample. Over times shorter than
  `τ` it integrates; past `τ` old samples fade, so a constant input settles rather than
  growing without bound. The identify fit's noisy windows run both sides through one.
- **Low-pass filter:** smooths a noisy signal by attenuating fast changes, at the cost of lag;
  its cutoff frequency divides what passes from what's cut, and more poles cut harder past it.
  The copter's rate loop flies its gyro rates through one (the gyro filter).
- **Complementary filter:** joins a fast sensor that drifts with a slow one that doesn't: the
  estimate follows the fast one and is pulled gently to the slow one (a gyro to the
  accelerometer's down, `ComplementaryFilter`).
- **Kalman filter:** an estimator that carries how uncertain each part of its estimate is (its
  covariance) and weighs each reading by how much it trusts it against the estimate. An
  error-state Kalman filter (ESKF) tracks the small error of a running estimate rather than the
  estimate itself (fusion-nav's, `FusionNav`).
- **Innovation:** how far a reading is from what the estimate says it should read (the
  magnetometer's heading less the estimated heading). Noise averages out of it; what stays
  says the estimate is off, or the sensor is (`FusionNav` distrusts its heading while the
  magnetometer's innovation stays over 10°).
- **Innovation gate:** a Kalman filter's test of each reading against the estimate: a reading
  whose innovation is too large for the uncertainty of both is rejected, not fused. A
  receiver the gate keeps rejecting disagrees with the estimate; `FusionNav` distrusts its
  horizontal position once that has lasted 2 s.
- **Stale solution:** a GNSS solution sent again unchanged, as by a receiver stuck on an old
  one: its velocity and position still look plausible, so the innovation gate lets it pull the
  estimate back. `FusionNav` drops a solution that exactly repeats the last.
- **Alignment:** an estimator's start: from readings taken at rest it finds which way is down,
  the gyro bias, and the heading, before its estimate is trusted (`FusionNav`,
  `ComplementaryFilter`: 2 s). A start in motion is coarse, trusted only once the estimate
  converges.
- **Gyro bias:** the rate a gyro reads at rest. Left in, it turns the attitude estimate away
  steadily; an estimator learns it from the corrections it keeps making the same way.
- **Synthesized sensors:** readings computed from a simulator's true state, with noise and bias
  added, so an estimator flies there as it would on a board (`SensorModel`).
- **GNSS / fix:** satellite navigation (GPS and its peers): a receiver's position on the Earth
  and its velocity, a few times a second. Its fix is the kind of solution it has: none, 2D (an
  assumed height), or 3D. An estimator fuses only 3D fixes (`GnssSample`).
- **Accuracy (eph, epv, sAcc):** a GNSS receiver's own estimate of its error, one standard
  deviation: horizontal and vertical position, and speed. An estimator refuses a fix whose
  accuracy is past its limits (the fix-quality gate) and floors the rest: a receiver reports
  its precision, a sixth of the error on the ARK SAM GPS, and under multipath a small accuracy
  for a fix meters off (`FusionNav`).
- **Gauss-Markov error:** an error that keeps most of itself from one reading to the next and
  wanders about its standard deviation over its correlation time, as a GNSS position's does;
  averaging readings removes little of it (`GnssModel`).
- **Consistency (NEES):** whether an estimator's claimed uncertainty matches its actual
  error. The normalized estimation error squared (NEES) is the error squared over the variance
  the estimator reports; averaged over many readings it is 1 for a consistent estimator, above
  1 for an overconfident one (`FusionNav`'s horizontal σ is tested this way).
- **High-pass filter:** the signal less its low-pass: passes changes, drops what holds
  steady. The TECS high-passes the airspeed rate so a steady acceleration isn't a rate
  error.
- **Airspeed scaling:** a control surface's moment grows with dynamic pressure (airspeed
  squared), so plane rate gains are scaled by trim airspeed over current airspeed to keep the
  loop's response the same across speeds.
- **Yaw fade:** airspeed scaling for a tailsitter's hover yaw: past a start airspeed its yaw rate
  gains fall with the square of the airspeed, down to a floor, so the elevons don't ring through
  the forward ramp (`stabilizers::vtol::YawFade`).
- **Angle of attack (α):** the angle between the wing and the air it meets: pitch less the
  flight path's climb angle in wings-level flight. Lift grows with it up to the stall.
- **Pitch stiffness / damping:** how a wing resists pitching. Stiffness is a nose-down moment
  growing with the angle of attack (the tail weathervaning into the airflow); damping a moment
  against the pitch rate. A held pitch rate needs the surface to beat both; a held roll rate
  only the damping. A plane autotune fits both in flight (`WingModel`).
- **Roll-in:** a moment that rolls a banked wing further into its bank, growing with the bank:
  the turn's yaw rate speeds the outer wing, and a skid's sideslip, which builds over the turn,
  adds to it. A wing that rolls in runs a held roll rate fast and keeps speeding it up, so the
  plane autotune fits it (`WingModel::roll_in_per_s2`, built over `roll_in_lag_s`) and lowers
  the roll feedforward against it.
- **Static margin:** how far the center of gravity sits ahead of the point the wing's lift
  pivots about, as a share of the chord. The pitch stiffness grows with it times the lift
  slope: a tailed plane's is large, a flying wing's a few percent.
- **Lift slope:** how fast lift grows with the angle of attack, per rad. A short, wide wing
  (low aspect ratio) has a lower one than a long, slender one.
- **Plane of symmetry:** the plane through the nose and the belly that splits the airframe into
  mirror halves. A wing's lift and drag come from the air in it; air along the span (sideslip)
  pushes only sideways.
- **Sideslip (β) / weathercock:** sideslip is the angle between the nose and the air it meets,
  sideways. The weathercock is the moment that swings the nose back into the airflow, like a
  vane: in yaw it grows with sideslip, in pitch with the angle of attack (pitch stiffness).
- **Dihedral (effect):** the roll moment sideslip makes, rolling the plane away from the
  sideslip: from wings tipped up toward their tips, a high wing, or a tall fin.
- **Turn coordination:** adding yaw and pitch in a banked turn so the plane turns without
  sideslip (skidding sideways through the air).
- **Step response:** how a loop answers a sudden setpoint change: **rise time** (how fast),
  **overshoot** (how far past), **settling time** (until it stays within a band).
- **Doublet:** a rate step one way, then the same step the other way, then a pause: measures
  a step response and ends near the starting attitude (`Maneuver::doublet`).
- **Autotune:** flies step probes on each loop and picks gains from the measured response
  ([architecture](architecture/autotune.md#autotune)).
- **Initial gains:** a copter's first stabilizer config, worked out from its bench
  measurements before it flies: the autotune's design run on a predicted model instead of a
  fitted one ([architecture](architecture/autotune.md#initial-gains)).
- **Arm end:** one of an X quad's motors with its prop and the mount holding it, weighed
  together: the initial gains' parts model puts four at the motors
  ([guide](tuning/copter-initial-gains.md#weighing-the-parts)).
- **Parts model:** an inertia worked out from weighed parts taken as points and boxes (arm
  ends, battery), reading low by leaving out the parts' own extent
  ([guide](tuning/copter-initial-gains.md#weighing-the-parts)).
- **Yaw torque per thrust:** a prop's drag torque about its shaft over its thrust, in m: what
  turns a quad in yaw. Grows with the prop's diameter
  ([guide](tuning/copter-initial-gains.md#yaw-torque-from-prop-size)).
- **Thrust-to-weight:** all the motors' thrust at full command over the vehicle's weight.
  Above 1 it can lift; the hover command and the moment headroom follow from it.
- **Motor lag / motor time constant:** how long a motor takes from a command to 63% of the
  thrust step it asks for (`motor_time_constant_s`); the largest lag in a copter's rate loop.
- **Lag cancellation:** a rate loop's D set to P times the motor lag, so the PD's zero cancels
  the lag's pole and the loop can be made faster. D acts on the measured rate, so the response
  to the setpoint keeps the lag; the autotune's design cancels at most
  `LoopShapingConfig::max_cancelled_lag_s` of it.
- **Ring model:** an inertia estimate that puts half the mass on the ring through the motors,
  as ArduPilot SITL's frames do and the sim's `heavy_quad` and `racer` are built: roll and
  pitch `m/2 · r²/2`, yaw twice that, `r` half the motor-to-motor diagonal. Too rough for
  initial gains, which take a measured inertia.
- **Envelope (autotune):** the limits a stage must stay inside: tilt, rate, and sink for a
  copter; bank, pitch, rate, sink, and an airspeed band for a plane (the **forward-flight
  envelope**, `PlaneEnvelope`). Leaving it fails the stage and puts the last kept gains back.
- **Tune hold:** the steady attitude hold a plane autotune's probes ride on
  (`PlaneTuneHold`): wings level, the pitch trimmed slowly for airspeed and the thrust for
  height, so a step stands out against a hold that doesn't move.
- **Phugoid:** a wing's slow trade of airspeed for height: nose held, it climbs and slows,
  then sinks and speeds up, over several seconds per swing. The attitude and body rates stay
  still through it, so a plane autotune's settle also waits for a steady airspeed
  (`AirspeedSettle`).
- **System identification:** fitting a model of how the vehicle responds (here, a rate axis's
  body rate to its moment command, with a lag and a delay) from flight data recorded while a
  known signal shakes it: here a square wave added to the rate setpoint, as PX4 does. The
  autotune's design search designs gains from the model instead of flying a step per
  candidate gain ([architecture](architecture/autotune-design-search.md)). On a noisy window the fit
  runs both sides through a leaky integrator, so the gyro noise in the measured rate stays
  out of the moments it's fitted to, which the controller made from earlier noise.
- **Phase margin:** how far a loop is from oscillating, as the phase short of −180° where its
  open-loop gain crosses 1 (the crossover). More margin: less overshoot, a slower loop.
  **Loop shaping** picks gains for a target margin from the model's frequency response.

**Navigation**

- **Waypoint / acceptance:** a waypoint counts as reached inside its acceptance radius
  (horizontal), or once passed (across the line bisecting the corner it makes with the next
  leg; without a next, square to its leg), and inside its altitude band. On a plane leg,
  near or past it but outside the band, the follower waits on it for the altitude, loitering
  around it; a plane leg ending in a back transition takes its waypoint at any altitude.
- **Turn anticipation / turn distance:** a plane turning onto the next leg before reaching a
  waypoint, so it rolls out on the new line instead of overshooting it. It starts at the turn
  distance, capped at `PGUID_TURN_MAX`: the larger of the L1 distance times the turn's angle
  over 90° (ArduPilot's `AP_L1_Control::turn_distance`), which a tightly turning plane needs,
  and the turn's own lead, where a circle at the bank cap leaves the incoming line to meet
  the outgoing one (turn radius × tan(θ/2), θ up to 90°), which a plane turning wider than L1 needs.
- **Drag feedforward:** the push a hover leg's commanded speed takes against still air, from
  the drag model, added to the lateral demand so the I term trims only the wind; learned by
  the I instead, it stays wound up at the stop and carries the vehicle past the waypoint.
- **Wind estimate:** wind inferred in rotor-borne flight from the air's drag on the vehicle
  (`estimation::wind`); hover guidance uses it to hold a heading that copes with the wind
  (eXplora: a wingtip into it).
