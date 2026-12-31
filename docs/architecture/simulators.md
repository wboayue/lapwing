Part of the [architecture overview](../../architecture.md).

## Simulator Backends

Each simulator gets its own `lapwing-sitl-<simulator>` crate, so its dependencies
(protocol clients, FFI, system libraries) never reach the core, the harness, or another backend.

RealFlight is the main backend for its physics model, its API for external drone control, its
wide selection of RC aircraft, and custom aircraft models. X-Plane adds real-world scenery for
mission demos ([#352](https://github.com/wboayue/lapwing/issues/352)).

* **Dependency rule.** A backend depends on the core, its simulator client, and small shared
  utilities, and on `lapwing-sitl` only as a dev-dependency (examples), so it works with
  any runner: the sitl runners, a HIL rig, or a third-party harness. CI fails if a backend lists
  `lapwing-sitl` under `cargo tree -e normal`.
* **Frame contract.** Every `StateSource` reports `VehicleState` in one convention (the table in
  its rustdoc), whatever the simulator uses natively, so nothing downstream knows which
  simulator is attached. The body frame is the airframe's own: a tailsitter's is the airplane's
  (x along the nose, as ArduPilot does), so it hovers at pitch +90°. A simulator body frame that
  differs is a constant rotation applied at the `StateSource` boundary
  (`RealFlightConfiguration::body_rotation`, set per airframe); on hardware the same rotation is
  how the board is mounted, which `Sensors` applies to its readings. Controllers never see it.
* **Timing contract.** `FlightLoop` calls `state` then `actuate` once per tick, so a backend
  says which call talks to the simulator and how old its state is. The `Vehicle` rustdoc is the
  reference; each backend documents its own timing.
* **Conformance.** `lapwing::testing::conformance` (core `testing` feature) lists physical
  scenarios and the `VehicleState` each must yield; `conformance_tests!` runs a backend's native
  fixtures through them. It lives in the core so backends and in-core estimators test against it
  without the harness.
* **Estimators in simulation.** A backend reports the true state; `Sensed<V, E>` (core) wraps one
  to fly an `Estimator` as a board would. `estimation::synthetic::SensorModel` makes IMU,
  barometer, magnetometer, and GNSS readings from the true state, with seeded noise, bias, and
  reading rates, and the estimator works the state out again. The GNSS receiver (`GnssModel`)
  places the truth on the Earth about a configured origin (the bridge's default, so a ground
  station maps the vehicle where its receiver says), at 5 Hz with the ARK FPV's u-blox M10 lag (220 ms: the
  receiver's 120 ms plus its frame at 9600 baud), with a first-order Gauss-Markov error per axis, as PX4's `SensorGpsSim` has, sized and
  correlated as an ARK SAM GPS measured at rest ([spec sheet](../hardware/ark-sam-gps.md#measured)).
  Its reported accuracies are set apart from its errors, at what that receiver reports, a
  sixth to an eighth of its actual spread: an estimator that took them at their word would
  trust the fix too far, and the sim has to show that. Faults (`GnssFaults`: silent, no fix, degraded, a
  position jump, stuck) are scheduled by time, for failsafe tests. Rejected
  ([#809](https://github.com/wboayue/lapwing/issues/809)): ArduPilot SITL's defaults alone
  (an error-free fix that reports 0.3 m: the estimator's gate never sees error) and PX4's
  Gauss-Markov amplitudes (2.5 cm, RTK grade, the same problem); errors reported as their own
  σs (an honest receiver, which real ones aren't, #129). The estimator always runs and `FlyOn` picks
  the state the loop gets, so a controller's fault and an estimator's can be told apart, and an
  estimator can be measured on a flight that doesn't depend on it; sitl's `estimation` records
  both states. On fusion-nav's estimate a RealFlight script flies its route on the synthesized
  GNSS (`copter-auto-realflight --fly-on estimate`), and the companion example loses the fix on
  a schedule (`--gnss-loss-at-s`) for the estimator failsafe and `fc_diag`, as the scripted
  quadplane does (`quadplane-auto-realflight`) for its land without a position. The estimate's
  position starts where fusion-nav placed its origin, under itself at the first fix, so
  `estimator_stats` compares each position's change from that row rather than the positions.
  `Sensed` is a combinator rather than `ComposedVehicle<Fused<..>, _>` because the sensors need
  the state the actuator's simulator exchange returns. Rejected
  ([#79](https://github.com/wboayue/lapwing/issues/79)): gyro readings from the change
  in attitude over the tick, which follow a simulator running ahead of the loop but spike the
  rate loop after a gap in the ticks; and the truth in `TelemetryRecord`, which a board has none
  of.
* **Airframes.** Tuned gains, the mixer, channel mapping, and body rotation live in the
  backend's `airframes` module, next to the simulated model they were tuned on.
* **Per-backend mapping types.** Each backend has its own `ActuatorMapping` (and `Airframe`):
  RealFlight maps slots to twelve 0–1 channels, X-Plane maps motors to engines and servos to
  wing surfaces in degrees (`SurfaceLink`: each end of the servo's range its own deflection, so
  a surface's sign and uneven travel are data). A shared type waits until a third backend shows a common shape.

### X-Plane

X-Plane runs free in real time and streams datarefs over UDP at most once per rendered frame
(60–120 Hz), with no lockstep, so `XPlaneVehicle` runs under `RealTimeRunner`, holding each
state for the ticks between frames, rather than a lockstep runner. Its local frame has a
whole-degree origin that moves when the aircraft relocates or flies far from it;
`LocalOrigin` keeps position relative to where the aircraft started (the bridge's
`--origin`), absorbing a moved origin from the last position and velocity rather than by
geodesy, which would mix X-Plane's projection with a flat-earth one at the jump. Up is the
elevation above sea level, not `local_y`, which is height over the plane tangent at the local
origin and drifts from the ground with distance. Rejected: horizontal position from latitude and
longitude (`f32` on the wire: 0.4–0.8 m steps).

X-Plane's simulator clock runs ahead of the host's: a frame that takes long to draw steps the
physics further than it took ([finding](../findings/xplane-long-frames-step-ahead.md)).
The X-Plane examples run under `RealTimeRunner::run_on_sim_clock` with
`XPlaneVehicle::sim_time_s`, so each tick's `dt` covers the physics it steers
([flight loop](flight-loop.md#real-time-loop-management)). Their recordings end each row in `sim_time_s`
(`XPlaneVehicle::sim_time`, through sitl's `SimTimeColumns`), for reading a run on the clock its
physics kept. Rejected: simulator time in core's `TelemetryRecord`, a contract change every
backend and the link would carry for one simulator; the X-Plane crate supplying the column
itself, since it never depends on sitl.

`actuate` writes once per received frame: X-Plane applies only the last write before each
frame, and between frames the state, so the commands, barely move (only `dt`-driven ramps and
integrators). A quadplane writes 21 datarefs a frame; writing every tick would send five times
that for nothing. Rejected: writing only changed values, which needs a periodic refresh to
recover a lost datagram, where a write per frame refreshes everything anyway.

### In-Repo Simulator

RealFlight and X-Plane can't run in `cargo test` or CI, so without another plant
the pipeline's closed loop is only checked by hand. `lapwing-sim` is that plant: a rigid
body on a ground plane in deterministic wind, as a multirotor (motor lag, quadratic thrust,
linear drag), an airplane (stability-derivative aerodynamics, servo-driven surfaces, a
tractor prop), or a tailsitter (the airplane's aerodynamics with its motors along the wing and
the elevons in their wash), stepped in lockstep with `FlightLoop` (no wall clock, only seeded noise), so a
test flight repeats bit for bit and runs in milliseconds. It aims at plausible dynamics, not fidelity; RealFlight stays
the check for realism.

* **Why not JSBSim (or Gazebo).** An external engine brings a C++ build or a process to
  manage in CI, nondeterminism from its own scheduling, and no `no_std` path. A small Rust
  model is enough for what the tests assert (loops close, modes sequence, limits flag) and,
  being `no_std` with fixed-size math, can later drive a board in hardware-in-the-loop runs.
* **Geometry from the mixer.** Each motor's torque comes from its `TableMixer` row's factors
  (a factor of 1 at the model's moment arm), and each servo moves the aileron, elevator, and
  rudder axes its row names (an axis's deflection is the servos' least-squares fit to the
  factors, so elevons and separate surfaces read back alike). The sim and mixer can't
  disagree on motor order, spin, or surface slots, and there is no second table to keep in
  sync.
* **Four vehicles over shared parts.** `SimCopter`, `SimPlane`, `SimTailsitter`, and
  `SimQuadPlane` are separate types over crate-private components: lockstep timing, the
  actuator delay, wind, gyro noise, the rigid body, and ground contact live once; each vehicle
  adds only its loads. The airplane, tailsitter, and quadplane share one fixed-wing dynamics:
  the tailsitter adds its motor arm, wash, and resting on its tail; the quadplane adds lift
  rotors along body `−z`, laid out by the mixer's motor rows as on the copter, and takes its
  pusher from the mixer's one pusher row (`MixRow::pusher`), so the slot has one source. A
  public generic
  vehicle (`SimVehicle<P: Physics>`) was rejected: its trait would have to absorb what the
  vehicles differ in (how each rests on the ground, plane-only flow angles) and stay stable as a
  public API, for less duplication than the vehicles' thin builder glue. A generic VTOL
  (per-rotor position and thrust axis, tilt servos) was rejected for the quadplane too: fixed
  lift rotors need no axis per rotor, and taking geometry from the model instead of the mixer
  would let the two disagree. It waits for a tiltrotor.
* **Contact points, opt-in.** A copter rests on the level rest (the ground holds it level and
  still) unless its model lists contact points (`MultirotorModel::ground_contact`): each a
  spring and damper along the ground's normal that never pulls, with Coulomb friction, so it can
  rest unevenly, pivot, and tip over. The level rest stays the default because every tuned
  airframe's tests were measured on it: an airframe without points steps the same statements
  in the same order, bit for bit. Rejected: rigid contact solved with impulses (a small LCP per
  step), more code for an accuracy no fit uses; a hinge state machine on the lowest corner,
  which can't rest unevenly or slide; and a ground that pulls, which glues a level box down
  where RealFlight lets it leave cleanly. RealFlight's corner hold (it keeps one corner down
  while the rest lifts) is stressed by a point pinned for a set time past the thrust passing the
  weight (`SimCopter::with_pinned_contact_point`), not modeled. A pin released on a thrust ratio
  was rejected: RealFlight's thrust while the corner was down peaked at the same 1.13–1.26 times
  the weight in clean liftoffs and upsets, so no ratio tells them apart: 1.25 let the sim's corner
  go 0.14–0.20 s past first motion, RealFlight's clean band, and 1.45, the least that tipped it,
  held one longer than any recording ([quail-x4-corner-hold](../findings/quail-x4-corner-hold.md)).
* **Prop wash by momentum theory.** A tailsitter's elevons hold it in a hover only in the
  props' wash, so the surface terms see the actuator disc's far-wake pressure (thrust over
  disc area) on top of the free stream's; lift, drag, and damping see the free stream.
  Sinking tail first, the air meets the wash head on and the surfaces see the static jet
  less the sink, so authority fades with the sink, as the eXplora's did in RealFlight (#123).
  ArduPilot's SITL instead adds 20 m/s × throttle to the airspeed of every moment
  (`SITL::Plane::getTorque`), which ties authority to throttle rather than thrust and damps
  the body in a still hover.
* **Bounded at any angle of attack.** A tailsitter flies broadside to the air in a hover and
  backward when it sinks, so past the stall drag blends into a flat plate's (`2·sin²α`)
  with the lift, and static pitch stability acts on `sin α`. The attached-flow formulas,
  extrapolated, give a drag coefficient near 6 broadside and a pitch moment that flips sign
  across reversed flow.
* **Spec bands, not snapshots.** Step-response tests hold each loop to ArduPilot's and PX4's
  autotune targets (cited in `tests/step_response.rs`), not to whatever the sim measured, so
  a regression and a tuning gap both fail. Each airframe's roll and pitch gains come from
  running the core autotune on the sim.
* **Perturbation ranges, not a fitted plant.** Delay, gyro noise and vibration, a disturbance
  moment, and motor mismatch are parameters to sweep, so the autotune *method* is checked on
  many plausible plants and transfers to hardware. Fitting the sim to RealFlight's QuadCopterX
  (#365) was rejected: it would match one simulated plant, and its gains still wouldn't be a
  board's.
* **Not a backend crate.** It meets the frame and timing contracts and covers every
  conformance scenario like a backend, but it has no simulator client, so it isn't a
  `lapwing-sitl-<simulator>` crate. Core can't take it as a dev-dependency (a cycle
  builds two copies of core), so the closed-loop tests live in its `tests/`.

### Hardware in the Loop

Hardware in the loop (HIL) flies the board's own firmware against a simulator: the host reads the
simulated vehicle through a `SensorModel` and sends each tick's `SensorFrame` over the link
(`Uplink::Sensors`); the board runs its flight loop and estimator on target, on
`Fused<LinkSensors, _>`, and answers with the tick's `ActuatorCommand` (`Downlink::Actuators`),
which the host applies to the simulator. Sensor-level, as PX4's `HIL_SENSOR` and
`HIL_ACTUATOR_CONTROLS` are, so the board's estimator is what flies
([#243](https://github.com/wboayue/lapwing/issues/243)).

* **The host's frames clock the board (lockstep).** The board steps once per frame, on the
  frame's `dt`, and answers it with the frame's `seq`; the host applies that answer, reads the
  next frame, and sends it (`lapwing_link::hil::HilPlant`). Every tick sees one IMU reading, as
  on a board, and the board flies exactly as the same loop on `Sensed` in one process
  (`lapwing-sim`'s `tests/hil.rs` checks it bit for bit). The board's own clock was rejected:
  RealFlight answers at about 205 Hz at best and 60–120 Hz in its display-paced dips
  ([finding](../findings/realflight-physics-follows-the-wall.md), #438), so a 250 Hz board would
  tick without readings a fifth of the time or more, and the estimator would show faults HIL
  made. The tick's cost on the chip is measured either way. A host that hears no answer reads
  and sends a new frame, never the same one again, so the board flies each frame once and the
  late answer to the old one is ignored. The board holds a frame's `dt` within 1–100 ms
  (`MIN_STEP_DT`, `MAX_STEP_DT`): a zero step would panic an armed loop (the input policy).
* **The answer rides the publisher.** `LinkPublisher` sends the tick's `record.actuators` first,
  before the rest of the tick's telemetry, so no actuator type or queue is added to the board.
* **Same messages in every build.** Both ends must agree on the enums, so a board built without
  HIL still decodes `Uplink::Sensors`; its router has no queue for it and drops it.
* **The host (`hil-realflight`) owns the board's port and relays the companion.** It stands where
  a SITL example stands on the link, so the pilot, QGC, and `link_pilot` fly it unchanged; it
  keeps the sensor frames to itself. It sends a frame on each answer but on a 4 ms grid
  (`HilPacer`), so the board runs at its real rate when RealFlight keeps up, and a new frame
  after 100 ms without one; a board that answers none in 2 s isn't running the `hil` build, and
  the host stops. Each frame's `dt` is the time RealFlight flew since the last frame's state:
  the host's clock between the two exchanges, times RealFlight's speed against it over 10 s
  (`lapwing_sitl::hil::FrameClock`). RealFlight flies on while a frame is late, and the board
  integrates its gyro over the `dt` it's told: frames told the 4 ms grid while 0.5% of them flew
  16–29 ms, in bursts, leaned the estimate up to 8° off the truth and failed an autotune
  `NotSettled` (#1009). SITL's runner spreads a stall's time over the next second's ticks
  instead (`SimClock`), harmless on the truth it flies. It idles blocked on the board's queue (`SerialRx::wait`), not
  in a busy loop: a host spinning a core beside RealFlight's VM slowed RealFlight every ~9 s,
  and the estimate's tilt error grew to 20° in those stretches (#243).
* **Each run starts on a restarted board.** A `hil` board steps only on frames, so between
  hosts it keeps its estimate, and stays armed if a run ended armed: a run flown on an
  estimate left from the run before diverged and crashed (#243). The host restarts the board
  before its first frame (disarming it first: an armed board refuses) and disarms it when it
  stops, stepping it on frames of a vehicle at rest meanwhile, since the board sends its
  replies only as it steps.
* **It records the board's estimate beside the truth.** Each record answering a frame is written
  with that frame's truth (`EstimationFeed`), and the estimator's health from the record, so
  `estimator_stats` reads a HIL run as it does a SITL one. On QuadCopterX, HIL matched SITL's
  estimate: tilt RMS 0.88–0.96° against 1.09–1.19°, horizontal 3.5 m against 3.3–3.4 m, at
  243–247 Hz (#243).

