# lapwing

[![Build](https://github.com/wboayue/lapwing/actions/workflows/test.yaml/badge.svg?branch=main)](https://github.com/wboayue/lapwing/actions/workflows/test.yaml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![crates.io](https://img.shields.io/crates/v/lapwing.svg)](https://crates.io/crates/lapwing)
[![Documentation](https://docs.rs/lapwing/badge.svg)](https://docs.rs/lapwing)
[![Coverage Status](https://coveralls.io/repos/github/wboayue/lapwing/badge.svg?branch=main)](https://coveralls.io/github/wboayue/lapwing?branch=main)

Flight-control core for [Lapwing](https://github.com/wboayue/lapwing): the pipeline traits, the data passed between them, guidance and cascaded-PID stabilizers for copters, planes, tailsitters, and quadplanes, mixers, and `FlightLoop`, which sequences one control tick. It is `no_std` and has no simulator, I/O, or timing dependencies, so the same code runs in software-in-the-loop simulation ([`lapwing-sitl`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-sitl)) and, later, on flight hardware. See [architecture.md](https://github.com/wboayue/lapwing/blob/main/architecture.md) for design rationale.

## Pipeline

`FlightLoop::step(dt)` runs one tick through the pipeline traits (`Commander`, `StateSource` + `Actuator` = `Vehicle`, `Guidance`, `Stabilizer`, `Mixer`, `TelemetryPublisher`); the tick order and what each stage sees are specified in [`docs/architecture/flight-loop.md`](https://github.com/wboayue/lapwing/blob/main/docs/architecture/flight-loop.md#flight-stabilization-loop). `FlightLoop` has no clock: a runner decides when to call `step`, or `step_timed` to also record the measured time since the previous tick for telemetry (`RealTimeRunner` in `lapwing-sitl` today).

```rust
let mut flight_loop = FlightLoop::new(commander, vehicle, guidance, stabilizer, mixer, telemetry);
flight_loop.prime(); // initial estimate (dt = 0) + guidance and stabilizer priming
loop {
    flight_loop.step(Duration::from_millis(4)); // 250 Hz
    // ...wait for the next period
}
```

### Commanders

`commanders::WaypointFollower` flies any waypoint list without allocating — an array or `&'static` slice on firmware, a `Vec` on a host — looping it, holding the last waypoint, or landing on it and disarming at touchdown (`RouteEnd`):

```rust
let mut commander = WaypointFollower::new(PATH)?
    .with_acceptance_radius(2.0)
    .with_route_end(RouteEnd::Hold);
```

`commanders::FailsafeCommander` flies a link-fed primary (a `LinkedCommander`, which reports how long ago it last heard the link) and switches to a `Fallback` when the link goes stale (sooner for a body-rate stream, which keeps turning the vehicle until then), such as `HoldCommander`, which holds the position where it took over, or finishes a land the link dropped; once the fallback has flown an armed vehicle for `land_after_s` (10 s, `FS_LAND_AFTER`), it lands, so a link lost for good in flight ends on the ground, disarmed; a copter already at rest on the ground, by guidance's reading that the application hands it (`set_landed`, copters only), disarms after `ground_disarm_after_s` (4 s, `FS_GND_DISARM`). It starts in the fallback and returns only after the link has been back for a while; a disarm is always honored, the fallback never arms, an arm requested during the fallback is dropped at the handover, sticks take back an armed vehicle only once they move, and a land disarms on touchdown, or once a copter already on the ground has rested there for a second, whichever commander flies it; a VTOL's application also hands it whether the wing may carry the vehicle (`set_wing_may_carry`), since a wing can stop a descent in the air. Rules: [`docs/architecture/link.md`](https://github.com/wboayue/lapwing/blob/main/docs/architecture/link.md#link-failsafe).

```rust
let mut commander = FailsafeCommander::new(link_commander, HoldCommander::default(), FailsafeConfig::default())?;
```

Input-device and file-based commanders (joysticks, CSV scripts) live in `lapwing-sitl`.

### Composition

- `ComposedVehicle::new(source, actuator)` makes a `Vehicle` from a separate `StateSource` and `Actuator` — the usual shape on hardware (IMU/estimator + ESC driver).
- `estimation::Fused::new(sensors, estimator)` makes that `StateSource` from `Sensors` (a board's drivers) and an `Estimator`. `estimation::complementary::ComplementaryFilter` is a reference estimator: attitude, altitude, and climb rate from an IMU, magnetometer, and barometer, with no horizontal position. The `fusion-nav` feature adds `estimation::fusion_nav::FusionNav`, the board estimator: [fusion-nav](https://crates.io/crates/fusion-nav)'s error-state Kalman filter on the same sensors plus GNSS (`SensorFrame::gnss`, a `GnssSample`: horizontal position and velocity, each fix gated on its reported accuracy), after it aligns from 2 s at rest. It stays `no_std` and adds about 98 KB of flash (34 KB of it the GNSS fusion) and 6 KB of RAM on a Cortex-M7.
- `Sensed::new(simulator, sensors, estimator, fly_on)` flies a simulator backend on an `Estimator`: `estimation::synthetic::SensorModel` makes the readings from the backend's true state, and `FlyOn` picks the state the loop gets, the truth or the estimate.
- A tuple of telemetry publishers is a publisher: `(mavlink, (file_log, console))` sends every tick to all three; `()` publishes nothing.
- `FlightLoop::into_parts()` hands the components back after a run.

### Testing

Enable the `testing` feature in `[dev-dependencies]` for allocation-free doubles in `lapwing::testing`: `NullVehicle` (fixed state, counts calls), `ConstantCommander`, and `RecordingTelemetry<N>` (keeps the last `N` ticks). `settled_yaw_rate` checks a body-rate config's yaw loop against a constant torque, such as an airframe's measured hover yaw imbalance. `ideal_sensors` gives what perfect sensors read in a given state, to test an `Estimator`.

`testing::conformance` checks a `StateSource` (simulator backend or estimator) against the `VehicleState` frame contract. It is a table of physical scenarios (level, banked, nose up, heading east, climbing, moving northeast, yaw and combined rates) with the state each must produce. A simulator backend or estimator adapter builds its native input for each scenario, and `conformance_tests!` generates one test per scenario, plus one that fails if a scenario is left uncovered:

```rust
fn state_for(scenario: &Scenario) -> VehicleState {
    // Build the simulator's native report for `scenario` and convert it.
}

lapwing::conformance_tests! {
    state_for;
    conforms_level: LEVEL;
    conforms_climbing: CLIMBING, ignore = "vertical sign not converted yet";
    // ... one row per scenario
}
```

### Guidance

Guidance is the outer loop: it turns the commander's `ControlInput` into a `Setpoint` (an attitude or rate target) for the stabilizer. `CopterGuidance` flies waypoints with altitude and lateral position loops (the lateral loop at a configurable, slower rate, capped at each waypoint's cruise speed), turns attitude-mode yaw stick into a heading-hold target that waypoint flight also holds, flies an offboard absolute attitude (`ControlInput::AbsoluteAttitude`) as given, lands (`ControlInput::Land`: hold position, descend at a set rate), descends without a height (`ControlInput::Descend`: level, at a set sink rate on the climb rate alone), and passes rate commands through. Waypoint descents are limited (`max_descent_mps`), start from the vehicle's climb (shed at `climb_decel_mps2`), and brake onto the waypoint (`descent_accel_mps2`), so a low waypoint descends instead of cutting thrust and stops on it; climbs are limited the same way (`max_climb_mps`), so a high waypoint climbs at a steady rate instead of at full thrust. Optional `ThrustLimits` (a thrust floor, a sink guard, and a tilt-boost ceiling) keep a tailsitter's propwash over its elevons and its motors short of saturation.

Altitude-hold, waypoint, and land flight read whether the vehicle is on the ground (`GroundConfig`): a descending target it doesn't follow, a quarter of the leash below it, for 1 s means the ground holds it up, and a climb lifts it off once it climbs past 0.2 m/s or rises a quarter of the leash. On the ground with nothing asking it up, the setpoint is idle at zero thrust; piloted inputs idle at or below `idle_throttle`. At idle the stabilizer holds its integrals out of the moments and the heading target follows the vehicle. `Guidance::landed` reports the reading in `TelemetryRecord::landed`, which the link and the bridge's `EXTENDED_SYS_STATE` carry.

```rust
let guidance = CopterGuidance::new(CopterGuidanceConfig::default());
```

`PlaneGuidance` flies a fixed wing: stabilized sticks (bank and pitch, coordinated turns) or acro rates, offboard attitudes and rates, and waypoints (L1 lines through each, a loiter at the last). `TailsitterGuidance` hovers on `CopterGuidance` in `View::tailsitter`, flies plane on `PlaneGuidance`, and moves between them under `guidance::vtol::Transition` when the commander requests the other regime; `QuadPlaneGuidance` flies a lift+cruise VTOL (quadplane) the same way under `guidance::vtol::LiftTransition`, which trades lift between its lift rotors and its wing, both flown at once through a transition (`Setpoint::Blend`) ([flight regimes](https://github.com/wboayue/lapwing/blob/main/docs/architecture/flight-regimes.md#flight-regimes)).

### Stabilizer

Stabilizers track the guidance `Setpoint`: they calculate the difference between the vehicle's current state and the desired state, generating `ControlOutput`s that the mixer then translates into actuator commands. This component contains the core flight stabilization logic. `CopterStabilizer` targets multirotors; `PlaneStabilizer` fixed wings (attitude with coordinated turns over an airspeed-scaled rate loop); `TailsitterStabilizer` flies each setpoint on its side, copter or plane; `QuadPlaneStabilizer` flies the lift rotors on the copter side and the surfaces and pusher on the plane side (`ControlOutput::cruise`), both at once through a blend. This is where you would start if you want to implement custom flight control logic.

The simplest setup uses default gains:

```rust
let stabilizer = CopterStabilizer::new(CopterStabilizerConfig::default());
```

For tuned gains, set the inner loops' configs (simulator backends ship tuned sets, e.g. [`airframes::quadcopter_x`](https://github.com/wboayue/lapwing/blob/main/crates/lapwing-sitl-realflight/src/airframes.rs)):

```rust
let stabilizer = CopterStabilizer::new(CopterStabilizerConfig {
    body_rate: BodyRateControllerConfig {
        roll_gains: Gains { p: 0.5, i: 0.2, d: 0.004 },
        pitch_gains: Gains { p: 0.5, i: 0.2, d: 0.004 },
        yaw_gains: Gains { p: 0.6, i: 0.2, d: 0.0 },
        max_integral: 0.5,
    },
    attitude: AttitudeControllerConfig {
        roll_gains: Gains { p: 3.0, i: 0.0, d: 0.1 },
        pitch_gains: Gains { p: 3.0, i: 0.0, d: 0.1 },
        max_integral: 100.0,
        max_angles_rad: Vec2::new(PI / 4.0, PI / 4.0),
        max_rate_radps: Vec2::new(3.0, 3.0),
    },
    ..Default::default()
});
```

### Params

Guidance and stabilizer gains and limits can be retuned between ticks by name: a flat name → `f32` view over the configs, sized for MAVLink's 16-byte `param_id`, with angles in degrees. A write is validated like any config change, and an invalid value leaves the config unchanged. The full name list is in the [`params`](https://docs.rs/lapwing/latest/lapwing/params/) rustdoc.

```rust
use lapwing::params::Params;

flight_loop.set_param("STAB_RATE_RLL_P", 0.2)?;
flight_loop.visit_params(&mut |name, value| println!("{name} = {value}"));
```

### Param metadata

The `param-metadata` feature adds `params::metadata`. For each param it gives a one-line description, units, a category (the component) and group (the loop), and the valid range, for ground stations: [`lapwing-bridge`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-bridge) serves it to QGC. A config describes its params by implementing `ParamMetadata`: a `METADATA` table next to its `ParamTable`, with the same names in the same order. Ranges restate what `validate` accepts, and tests check each one against it. The feature is host-side data only; firmware leaves it off, so it costs no flash.

```rust
use lapwing::params::metadata::ParamMetadata;
use lapwing::guidance::copter::CopterGuidanceConfig;

for meta in CopterGuidanceConfig::METADATA {
    println!("{} ({}): {}", meta.name(), meta.units(), meta.description());
}
```

### Serialization

The `serde` feature derives `Serialize`/`Deserialize` on the pipeline data (`Command`, `Setpoint`, `VehicleState`, `ControlOutput`, `ActuatorCommand`, `Saturation`, and their parts) without `std`, so the same types cross a wire. [`lapwing-link`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-link) carries them between the flight controller and a companion. `TelemetryRecord` borrows its parts, so the link sends an owned copy.

### Mixer

Mixers convert control outputs into an `ActuatorCommand`: generic `motors` (0–1) and `servos` (-1–1) slots whose meaning the mixer sets, and which the backend maps to output channels. `TableMixer` covers multirotors and thrust-and-servo frames with one row per output; presets include `quad_x`, `quad_plus`, `hex_x`, `hex_plus`, `octo_x`, `y6`, `x8`, `tri`, `bi`, `tailsitter_2p`, `plane`, and `quadplane` (lift rotors, a pusher on `ControlOutput::cruise`, and surfaces; motor order and signs: the `mixers::table` rustdoc), and `TableMixer::new` takes a custom table:

```rust
let mixer = TableMixer::quad_x();
```
