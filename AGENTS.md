# AGENTS.md

Rules and commands for everyone (humans + AI assistants) working in this repo. Design rationale
lives in `architecture.md` (overview) and `docs/architecture/` (per subsystem); each crate's
README owns its usage.

## Layout

- Cargo workspace (`crates/*`, `resolver = "3"`), Rust **edition 2024**, MSRV **1.89**
  (`rust-version`, set by nalgebra and uuid). Shared metadata and common dependency versions live
  in the root `[workspace.package]`/`[workspace.dependencies]`; crates inherit them with
  `.workspace = true`.
- `firmware/<board>` is excluded from the workspace: each board is its own nested workspace
  (own target, profiles, committed `Cargo.lock`). Run cargo from the board directory or use the
  `fw-*` recipes; root `fmt`/`clippy` don't reach it. In firmware, RTIC 2 schedules and
  `embassy-stm32` drives the hardware, never the Embassy executor ([board runtime](docs/architecture/flight-loop.md#board-runtime)).
- Run every command from the repo root: examples and binaries resolve across the workspace, and
  `flights/*.csv` paths are root-relative.
- `docs/tuning/` holds the tuning guides, one per airframe type. A tuning change to an
  airframe updates its guide in the same PR. `docs/glossary.md` defines the control terms
  code and docs use. `docs/architecture/` holds each subsystem's design and rationale,
  summarized in `architecture.md`.
- `airframes/` holds real airframes' bench inputs as JSON, the input of `initial_gains`
  ([copter initial gains](docs/tuning/copter-initial-gains.md)), measured or computed until
  measured (each file's description says which), and the golden params each prints;
  `airframes/test/` holds test-only inputs (sim models' values, not measurements) and theirs.
- Untracked: `target/`, `mutants.out*/`, `firmware/*/*.bin`, `sandbox/` and `tasks/` (local notes).
- `Cargo.lock` is committed and CI builds `--locked`: commit lockfile changes with the manifest
  change that causes them. A dependency that needs a newer compiler raises `rust-version` and the
  root README prerequisites in the same PR; CI's `msrv` job checks the workspace on that
  toolchain (locally: `cargo +<version> check --workspace --all-features --all-targets --locked`).

| Crate | Role | Key dependencies |
|---|---|---|
| `lapwing` (core) | `no_std` flight control: pipeline traits and types (`lib.rs`), `FlightLoop`, `commanders`, `composition`, `controllers`, `estimation` (`Sensors`, `Estimator`, `complementary`, `mount` (`AxisMap`, board rotation: `Mounted`), `synthetic`, `wind`), `guidance`, `home`, `stabilizers`, `mixers`, `params` (+ `params::metadata`, feature `param-metadata`), `timing`, `tuning` (autotune; `initial`: a copter's first gains from the bench), `view`, `testing` (feature) | `nalgebra` (`libm`), `libm`, `thiserror`; `serde` (feature) |
| `lapwing-link` | `no_std` FC ⇄ companion protocol: messages, COBS frames, router, publisher, `ParamServer`, `autotune` (requests, reports), `FcLink` (wires them), `hil` (hardware in the loop: `HilLink`, `LinkSensors`, the host's `HilPlant` and `HilPacer`), `flight_log` (the downlink saved as frames; `LogRing`, a board's on-board log queue), `stream` (frames over a byte stream: `FrameReader`, `FrameQueues`), `UdpLink` (`std`), `SerialLink` (`serial`), `loopback` (`testing`) | core (`serde`), `postcard`, `heapless`, `cobs`, `crc`; `serialport`, `log` (`serial`) |
| `lapwing-mavlink` | Pure builders from core values to MAVLink payloads, plus origin, land, and ground trackers; `mission` (plan items from and to `MISSION_ITEM_INT`); `testing::MockConnection` | core, `mavlink` (`emit-extensions`: struct literals need v2 extension fields) |
| `lapwing-pilot` | The companion's one binary: `Hub` owns the FC link and flight log and shares it among `Service`s (the bridge's `Pump` as `gcs`, the default source), control only from the active source, which a service can claim (told on losing it: `control_lost`); `mission` (the mission service, `MissionPlan` as the bridge's `Missions`, `sequencer`: items to link commands), `arm` (the arm service: arms for an agent and holds the arm, `ArmSwitch` its handle), `fc` (heartbeat tracker), `events`, `plan` (a QGC plan file to mission items), `status` (`GET /status`, `GET /events`, the `/mission` routes, `/arm`, `/disarm`), `run` (CLI, SIGTERM, exit codes) | bridge, mavlink, link (`serial`), `clap`, `serde_json`, `num-traits`, `signal-hook`, `thiserror` |
| `lapwing-bridge` | Library, the pilot's ground-station service: native link ⇄ MAVLink v2 (FC as sysid 1/compid 1); pure `Bridge` services (among them the mission protocol, keeping the plan in a host's `Missions` and starting, pausing, and following it; `takeover`: a deliberate ground station act), `Pump` for the ground station's I/O, `BridgeArgs` (options, startup), `http` for QGC param metadata, the `/diagnostics/*`, `/params`, and `/autotune/*` routes, and a host's `Routes` | link (`std`), core (`param-metadata`), `lapwing-mavlink`, `mavlink`, `crc`, `serde`, `serde_json`, `thiserror`, `clap` |
| `lapwing-sitl` | Simulator-independent SITL: commanders (joystick, Spektrum, script), `RealTimeRunner`, `TickRate`, `RunSummary`, `ShutdownSignal`, `recorder`, `sidecar` (files beside a recording), `estimation` (an estimate recorded beside the truth), `diagnostics` (answers the link's diagnostics requests), `hil` (`copter_params`: the params a HIL host sets on a board built on core's defaults) | core, link, `gilrs`, `signal-hook`, `serde`, `serde_json` |
| `lapwing-sitl-realflight` | RealFlight backend: `RealFlightVehicle`, `ActuatorMapping`, `airframes`, `capture`, and the RealFlight examples | core, `realflight-bridge`; sitl and link as dev-dependencies |
| `lapwing-sitl-xplane` | X-Plane backend: `XPlaneVehicle`, `LocalOrigin`, `ActuatorMapping`, `airframes`, `sweep`, `capture`, and the X-Plane examples | core, `xplane-bridge`; sitl as a dev-dependency |
| `lapwing-drivers` | Unpublished `no_std` sensor drivers over `embedded-hal`: `iim42653` (IMU), `bmp3xx` (baro), `lis2mdl` (mag), `AxisMap` (core's `estimation::mount`, re-exported), `ImuAverage`, `PressureAltitude`, `MagCalibration` (core's `estimation::mag_calibration`, re-exported), `boards` (`ark_fpv`: its mag mounting and default fit); `flash_store` (an A/B pair of flash records), `param_image` (params changed from defaults, by name), `param_store` (the param store over a board's `RecordFlash`: boot load, save, erase), `card_layout` (a card with no partition table behind a made-up MBR); `log_store` (a log file per arming on a board's `LogMedia` card, drained from a `LogSource`); `fat_log` (the `LogMedia` on a FAT32 card: each log in a reserved run of clusters, multi-block writes) | core, `embedded-hal`, `embedded-hal-async`, `libm`, `thiserror`, `crc`, `embedded-sdmmc` |
| `lapwing-sim` | Unpublished `no_std` deterministic simulator: copter, plane, tailsitter, and quadplane models (lockstep `StateSource` + `Actuator`), wind, perturbations, `airframes`; closed-loop tests in `tests/` (wiring in `tests/common`) | core, `libm`, `thiserror` |
| `lapwing-tools` | Unpublished dev binaries: `plot_flight`, `generate_figure_eight`, `link_pilot`, `fc_diag`, `check_frames`, `watch_run`, `lap_stats`, `flip_stats`, `estimator_stats`, `log_to_csv`, `thrust_curve`, `initial_gains`; `recording` (recorder CSV reader), `report` (`--format` output), `flight_log` (a flight log replayed), `stats`, `mag_fit` (magnetometer calibration fit) | core, sitl, link, sitl-realflight, sitl-xplane, `plotters`, `clap` |

- Other crates use core's `nalgebra` re-export (`lapwing::nalgebra`) and `Vec2`/`Vec3`
  aliases. sitl re-exports only the core crate (`lapwing_sitl::lapwing`); import core
  items from `lapwing`.
- **Flight controller or companion** first: work goes on the flight controller only if it
  runs at tick rate or the vehicle needs it with the companion gone; otherwise on the
  companion ([design principles](architecture.md#design-principles)).
- **Autonomous first:** every mission phase flies with no RC input; sticks are an override,
  never a required step ([design principles](architecture.md#design-principles)).
- Hardware-reusable logic (control math, mixing, sequencing, sensor parsing, estimation) goes in
  core or another `no_std` crate, unit-tested on the host. Anything touching an OS, clock, file,
  or network goes in sitl; anything specific to one simulator goes in its
  `lapwing-sitl-<simulator>` crate. Board crates only wire hardware to the pipeline.
- Outstanding work lives in GitHub issues. Labels: `needs-flight` (needs a simulator or
  transmitter check), `later` (waits for a real need), `bug`, `verification` (the test tiers
  themselves: sim, RealFlight suite, board suite), and `pr:<name>` (issues that land as one PR;
  the label's description says what it covers). Milestones group issues by a capability flown;
  put a shared issue in the earliest milestone it unblocks, and leave cross-cutting work (docs,
  verification) out of milestones unless one needs it.
- Issues follow the task template (`.github/ISSUE_TEMPLATE/task.yml`): problem first, scope
  with what's out, and a **Done when** checklist of outcomes checkable by a command, test, or
  flight. A number in a box states its basis (a cited spec, or a measurement with its margin):
  #905's 5 s recovery bound had none, so 4 of 250 reboots past it couldn't be judged. The PR
  that ticks every box says `Closes #n`. Umbrella issues list their children plus the
  end-to-end outcome.

## Commands

```bash
just build | just test | just lint            # build; cargo test --workspace --all-features; clippy + rustdoc, -D warnings
cargo fmt --all
just embedded                                 # no_std check on thumbv7em-none-eabihf: core (plain, testing, serde, param-metadata, fusion-nav), link (plain, testing), drivers, sim; firmware fmt check; then fw-build
just fw-build | fw-size | fw-bin | fw-flash   # ARK FPV firmware: release build, flash/RAM size, raw binary, USB DFU flash with no hands (asks the board into DFU, by the link or a 1200-baud touch; exits 0 back up, 1 no DFU or a write failed, 2 not back: replug) (a features argument replaces the default `link-native`)
just cover                                    # line + branch coverage (cargo-llvm-cov, pinned nightly) → target/llvm-cov/html
cargo mutants -p lapwing --all-features --in-diff <(git diff origin/main...)  # mutants on changed lines, core + sim tests (.cargo/mutants.toml); CARGO_TARGET_DIR unset
cargo mutants -p <crate> --test-package <crate> --all-features --in-diff <(git diff origin/main...)  # a crate other than core or sim: without --test-package only core + sim tests run, and every mutant reads missed
just pilot                                    # the companion: owns the FC link, QGC through the bridge (--link/--gcs/--origin/--http-bind/--http-url/--offboard-speed/--vehicle-type/--throttle/--mission-speed/--rtl-alt/--log/--json); GET /status, GET /events, POST /mission (a QGC .plan), POST /mission/{start,pause,continue,clear}, POST /arm?hold_s=<n> (arms with no QGC, held n s, default 120, then disarmed), POST /disarm (?force=drop: even read in the air, or flown by a mission: it falls), POST /autotune/{start,stop}, GET /params, POST /params (a JSON object, not saved; ?require=disarmed); SIGTERM exits 0, 1 can't start
just bridge                                   # the same as just pilot
just fly-manual | fly-auto | fly-autotune      # RealFlight QuadCopterX: joystick, waypoint script, autotune (--airframe quail-x4; fly-autotune also titan-cobra, explora)
just fly-companion | link-pilot                # copter flown from the link; link_pilot plays the companion (or just pilot + QGC; --flip-degps: a body-rate flip, then the stream cut)
just fly-hil --board <port>                    # hardware in the loop: QuadCopterX flown by the board's `hil` firmware (just fw-flash hil; the host sets quadcopter_x's params on it; --record; --bench: no RealFlight; --gyro-noise-radps <rms>: the host's synthesized gyro); the companion connects as to fly-companion; reflash the default build after
just board-check                              # the board suite on the ARK FPV through just pilot (--serial <port>: the board directly, plus the link checks): the board, each sensor, and the estimate against cited bands, guided tilts and a turn on stderr (--auto: none, the board flat and still; --pose flat|right-edge-up|nose-up|turn: that step alone, for an agent relaying each pose; --pose-timeout-s: each pose's wait, 20; --gnss: a fix required; --json: as data); exits 0 all pass, 1 a check failed, 3 no answer
just fc-diag health | crash | raw | reboot | dfu | mag-cal | params | params-save | params-erase | log | stages | arm | disarm | autotune start|stop  # the FC's diagnostics through just pilot (--serial <port>: the board directly, no pilot, not arm, disarm, or autotune; --json: as data); arm: armed through the pilot, held --hold-s (120) then disarmed; autotune: starts (armed) or stops the FC's autotune; disarm (refused while `landed` reads false: altitude-hold, waypoint, land flight only; --force drop: anyway, and a vehicle in the air falls); mag-cal fits the mag's calibration while it's turned (--apply: sets its MAG_ params, refused armed, rolled back on a rejection, and saves); params-save/-erase wait for the end; log: the on-board flight log; stages: each stage's and estimator part's share of the flight loop's longest tick (--reset: zeroed after the read); exits 1 unhealthy, refused, failed, no fit, or a log not ready, dropping frames, or failing a write, stages not timed, an arm refused (its blockers named) or a disarm while `landed` reads false, an autotune start refused, 2 usage, 3 no answer
just fly-tailsitter | fly-tailsitter-auto | fly-tailsitter-companion  # RealFlight eXplora: joystick, script, link
just fly-quadplane-auto                        # RealFlight Titan Cobra: script (--estimator fusion-nav: on the estimate; --gnss-loss-at-s <s>: its position lost, landed by the estimator failsafe)
just fly-plane-autotune                        # RealFlight eXplora (--airframe titan-cobra): plane-side autotune from a tune hold at 100 m, home, land
just fly-xplane | fly-xplane-auto | fly-xplane-companion | fly-xplane-autotune | fly-xplane-plane-autotune  # X-Plane Alia 250: joystick, script, link, hover autotune, plane autotune
just capture | capture-xplane | xplane-sweep   # raw state → CSV (RealFlight, X-Plane); X-Plane engine sweep
just plot <csv> <out> | just gen-figure-eight # plot_flight (a waypoint script; --record: a recorder CSV as time series), generate_figure_eight
just tag <crate> <version> | just versions    # push a <crate>-v<version> tag; list tags
just todo-check                               # TODO(#n) markers whose issue is closed (needs gh)
cargo test -p lapwing-sim               # closed-loop flights on the in-repo simulator (crates/lapwing-sim/tests)
cargo run -p lapwing-sitl-realflight --example channel-sweep-realflight -- --motors 0,1 --servos 2,3  # drive raw channels, record a capture
cargo run -p lapwing-sitl-realflight --example exchange-latency-realflight                           # time RealFlight exchanges alone
cargo run -p lapwing-sitl-realflight --example surface-probe-realflight                             # quadplane surface directions in flight (Cobra)
cargo run --bin check_frames -- capture.csv   # capture vs the frame contract (--pitch-deg: body rotation, 90 for the eXplora; --sim xplane for X-Plane captures)
cargo run --release --bin watch_run -- --pid <pid> --csv run.csv --floor-m 100 --radius-m 9000 --timeout-s 1800 --json  # SIGTERM a run on a plane floor, radius, timeout, or disarm; exit status and JSON say which
cargo run --release --bin lap_stats -- run.csv...  # plane lap metrics (the clock timing them, peak sink, handoff dip, tracking RMS, bank, touchdown) as a markdown table (--format csv|json: as data)
cargo run --release --bin flip_stats -- run.csv...  # a copter's recovery from a rate stream cut mid-flip (stream to hold, tilt at hold, height lost, time to level, peak rates, slowest second) as a markdown table (--format csv|json: as data)
cargo run --release --bin estimator_stats -- run.csv...  # estimator error (tilt, heading, height, climb, horizontal), health, and worst airborne second as a markdown table (--format csv|json: as data)
cargo run --release --bin thrust_curve -- --motors 4,5 run-*.capture.csv  # a RealFlight model's thrust against motor command from liftoff captures (channel-sweep-realflight --script): each run's static thrust-to-weight, then the fit of thrust ∝ command^n and the thrust_curve_exponent 1/n, as a markdown table (--format csv|json: as data)
cargo run --bin initial_gains -- --airframe airframes/test/sim-quail-x4.json --explain  # an X quad's first gains from its bench measurements, the inertia from weighed parts and the yaw torque from the prop or both measured (airframes/*.json or flags: --mass-kg, --diagonal-m, --thrust-to-weight, --arm-end-mass-kg, --battery-mass-kg, --battery-size-m, --battery-offset-m, --inertia-kgm2, ...) as an airframes.rs snippet (--format params: a POST /params body; json: the estimate and its steps); --explain: each gain's steps on stderr; exits 1 no estimate, 2 usage
cargo run --release --bin log_to_csv -- flight.log flight.csv  # a flight log (link_pilot or bridge --log) to a recorder CSV with the estimation columns (estimator_stats reads its health), with a summary and each message kind's rate (--json: as data)
cargo run --example extreme_3d_commander      # joystick smoke test (spektrum_commander: Spektrum mapping)
cargo run --example joystick_events           # every gilrs event as CSV, gamepad codes (--raw: without gilrs's filters)
```

Add `-p <crate>` to scope any command. The flight pipeline has no CLI and there is no `cargo
bench` target. `just --list` shows each recipe's flags; flight scripts are `flights/*.csv`, each
saying in its header what it flies, and `flights/README.md` says which to fly for which change;
the backend READMEs give each example's usage.

## Architecture

`FlightLoop` (core) runs one tick of a pipeline of traits; sitl's `RealTimeRunner` paces it.
Traits and their contracts are in core `src/lib.rs` rustdoc: read it before implementing one.

- `Commander` → `Command { arm, regime, input }`. `arm` gates the motors; `regime` requests a
  `FlightRegime` (guidance owns the flown `FlightMode`); `input` is a `ControlInput`:
  `Attitude`, `Rate`, `Waypoint`, `AbsoluteAttitude`, `Land`, `AbsoluteRate`, or
  `AltitudeHold`.
- `Vehicle` = `StateSource` + `Actuator` (blanket-implemented: implement those two, never
  `Vehicle`). `VehicleState` rustdoc holds the frame contract; `Vehicle` rustdoc the timing
  contract. Without a true state to report, a `StateSource` is `Fused`: `Sensors` →
  `SensorFrame` (its rustdoc holds the readings' frame contract) → `Estimator`. A simulator
  backend flies an `Estimator` inside `Sensed`, on readings synthesized from its true state.
- `Guidance` → `Setpoint` (copter: `Attitude`, `Rate`, `BodyRate`; plane: `Plane`,
  `PlaneRate`; the variant picks the controller); `Stabilizer` → `ControlOutput` (thrust,
  moments); `Mixer` → `ActuatorCommand` (`motors: [f32; 8]` in [0, 1], `servos: [f32; 8]` in
  [-1, 1]; the mixer sets each slot's meaning, the backend mapping its channel).
- `TelemetryPublisher` gets a `TelemetryRecord` after `actuate`: the tick's number and time
  since the first tick, `dt` and measured `elapsed`, the loop's armed state, command, setpoint,
  state, control, actuators, merged `Saturation`, failsafe state, flight mode, wind, and ground
  reading.
- Tick order, `prime` (call once before the first `step`), and the arm gate:
  `docs/architecture/flight-loop.md#flight-stabilization-loop`. Timing: `docs/architecture/flight-loop.md#real-time-loop-management`.
- Components own one config each and implement `Configurable` (validated `set_config`), reached
  between ticks through `FlightLoop::set_guidance_config`/`set_stabilizer_config`
  (`docs/architecture/config.md#config-ownership`). `CopterStabilizer` and `PlaneStabilizer` host
  autotune probes (`tuning::Tunable`; a VTOL stabilizer hosts both sides'), which `FlightLoop`
  forwards; `tuning::autotune::Autotune` (copter) and `PlaneAutotune` run them
  (`docs/architecture/autotune.md#autotune`).
- Trait methods don't return `Result`: invalid configuration panics at construction, and
  per-tick failures aren't modeled. A new fallible operation gets a `thiserror` type.

| Trait | Implementations | Crate |
|---|---|---|
| `Commander` | `WaypointFollower`, `FailsafeCommander<P: LinkedCommander, F: Fallback>`, `HoldCommander` (a `Fallback`), `AutotuneHold<C>`, `CrashDisarm<C>` | core |
| `Commander` | `Extreme3DCommander`, `SpektrumCommander`, `ScriptCommander` | sitl |
| `Commander` | `LinkCommander` (a `LinkedCommander`, from `FcLink::wire_linked`) | link |
| `StateSource` + `Actuator` | `ComposedVehicle<S, A>`; `testing::NullVehicle` | core |
| `StateSource` + `Actuator` | `Sensed<V, E: Estimator>` (a simulator `V`, flown on the truth or the estimate) | core |
| `StateSource` | `Fused<S: Sensors, E: Estimator>` | core |
| `Estimator` | `ComplementaryFilter` (reference: IMU, baro, mag) | core |
| `StateSource` + `Actuator` | `RealFlightVehicle<T: RealFlightBridge>` | sitl-realflight |
| `StateSource` + `Actuator` | `XPlaneVehicle<B: DatarefSource + DatarefSink>` | sitl-xplane |
| `Guidance` | `CopterGuidance` (altitude/lateral loops, heading hold, `ThrustLimits`); `PlaneGuidance` (FBWA sticks, acro, offboard); `TailsitterGuidance` (hover + plane under a `Transition`); `QuadPlaneGuidance` (hover + plane under a `LiftTransition`, blended through it); `View<G>` | core |
| `Stabilizer` | `CopterStabilizer` (attitude, yaw, body-rate loops); `PlaneStabilizer` (attitude, turn coordination, airspeed-scaled rate loop); `TailsitterStabilizer` (each setpoint on its side); `QuadPlaneStabilizer` (lift rotors and cruise side, both in a `Setpoint::Blend`); `View<S>` | core |
| `Mixer` | `TableMixer<N>` (presets `quad_x`, `hex_x`, `tri`, `tailsitter_2p`, …) | core |
| `TelemetryPublisher` | `(A, B)` fan-out; `testing::RecordingTelemetry<N>` | core |
| `TelemetryPublisher` | `LinkPublisher` (from `FcLink`; MAVLink is the bridge's job) | link |

`WaypointFollower` and `ScriptCommander` are test and SITL tools
([design principles](architecture.md#design-principles)).

- `View<T>` runs any guidance or stabilizer in a constant rotated body frame (state in, moments
  back out); `View::tailsitter` flies nose-up hover on the copter controllers.
- RealFlight examples are standalone (each inlines its pipeline wiring; duplication by design).
  Gains, mixer, and channel mapping come from `airframes`; link plumbing from `FcLink`.
  `copter-manual-realflight` is the reference wiring for a new component.

## Coding style

- Match surrounding code first; the rules below resolve ties. `cargo fmt --all`.
- snake_case files/modules, PascalCase types, SCREAMING_SNAKE_CASE constants. Name a magic number
  when it repeats or carries units.
- **Config fields over module constants for behavior.** A value an airframe or tuner might
  change (a limit, threshold, time constant, gain) is a field of the component's config,
  defaulted from a `DEFAULT_*` const beside it and exposed in its `ParamTable` where it has one.
  Bare consts are for physical and math constants, compile-time capacities (`no_std` arrays),
  algorithm internals, and numeric guards against division by zero or singularities.
- Prefer early returns and small helpers; keep flight math readable, not arbitrarily short.
- Core is `no_std`: `core::`, not `std::` (tests may use std); `f32` math core lacks (`powf`,
  `sin`, `sqrt`, …) goes through `libm`.
- New fallible APIs return `Result` with `thiserror` enums. No panics in library code outside
  documented preconditions.
- **No range or finiteness `assert!`s on per-tick inputs:** saturate, treat NaN as neutral, wrap
  angles (`architecture.md#input-policy-no-panics-in-the-tick`, core `math` helpers). Asserts are
  for construction-time config and `dt > 0` only.
- **No `.unwrap()`/`.expect()` in `src/`.** Propagate with `?` or a typed error; only for a value
  provably present from local context, `unwrap_or_else(|| unreachable!("..."))` with a comment
  on the invariant. `.expect()` is fine in `examples/` and `tests/`.
- **Units in names:** a bare `f32`/`Vec3` physical quantity carries a suffix (`_m`, `_mps`,
  `_mps2`, `_rad`, `_radps`, `_deg`, `_degps`, `_s`, `_hz`, `_n`). SI internally; convert at
  external boundaries. Exempt: normalized values (throttle, actuator commands, gains),
  `max_integral` limits (each field documents its unit), and `dt` (always seconds). No
  unit-typed wrappers.
- Vector math with `nalgebra` (`Vec2`/`Vec3`, `UnitQuaternion<f32>`); `*` on two vectors isn't
  element-wise (use `component_mul`). Euler angles via `lapwing::euler_angles` (NaN-safe,
  clamped at ±90°), angle wrapping via `lapwing::wrap_angle`.
- Firmware size: fixed-size math only (no dynamic matrices or decompositions), no
  `Display`/`Debug` formatting on target; measure with `just fw-size` rather than guess (`libm`
  trig dominates), and quote a PR's size change from CI's `embedded` job on `main` and the
  head: a local build differs with its checkout's path ([ark-fpv README](firmware/ark-fpv/README.md),
  #922). CI's `embedded` job fails past `FLASH_BUDGET_BYTES` and under
  `STACK_HEADROOM_BYTES` of stack left after the largest frame (`test.yaml`); a PR that grows
  the firmware on purpose raises the flash budget.
- **Comments and docs state the current code**, not how it got there:
  - Rustdoc is the contract: behavior, units, invariants.
  - Inline comments give the non-obvious *why* in present tense: physics, invariants, a
    measured fact.
  - Cite where evidence or a spec lives, one trailing reference: `(#n)` for flight data behind a
    tuned value. The comment states the claim and the reference backs it ("reads the 10 ms lag as
    30 ms (#551)", never a bare `(#n)`); rustdoc reads complete without it, since docs.rs readers
    may never follow it. Cite the issue holding the measurements, not the PR that landed them (the
    PR only when it alone holds them); a fact other code or docs lean on goes in `docs/findings/`
    and is cited by path. For ArduPilot or PX4, the module and method or parameter (ArduPilot's
    `AP_TECS` and `Q_WP_SPD`, PX4's `VT_B_DEC_MSS`), never a line number: upstream lines drift,
    names last. No narrative ("raised from", "previously", "after #n", "interim").
  - Open work is `TODO(#n)` in code comments (`just todo-check` flags ones whose issue
    closed); markdown links the issue.
  - `docs/architecture/` gives rationale, including briefly why rejected alternatives were
    rejected; `architecture.md` summarizes it. A regression test may name the issue it guards; its name states the behavior.
  - History lives in commits, PR bodies, and CHANGELOGs.
- Logging via `log`: `info!` for lifecycle events, `debug!` inside the loop.
- Hot path (anything `FlightLoop::step` calls, and firmware): no allocation per tick, no blocking
  I/O (bus exceptions below).
- Bus I/O in drivers and firmware is non-blocking by default: async, with DMA and interrupts. A
  blocking call says why beside it: a transfer about as short as starting DMA costs, or a sensor
  that paces the loop (the IMU read, #130).

### Readability

Write for a competent Rust developer who isn't a controls expert, reviewing the diff by hand.

- **Plain words before math.** A controller's or estimator's rustdoc says what it does
  physically and why ("pushes the nose down harder the further airspeed falls below trim"),
  then the equation. Terms of art link the
  [glossary](docs/glossary.md). A PR that adds a term, changes what one means in code, or
  removes its last use updates the glossary in the same PR.
- **Names over symbols.** `roll_error_rad`, `pitch_rate_integral`, not `e_phi`, `i_q`. Textbook
  symbols only in an equation comment that maps them to the code's names.
- **Signs and frames at the point of use.** Where a value is computed or crosses a boundary,
  state its frame and positive direction (body or NED, nose up).
- **Name the intermediate steps.** Flight math is a sequence of `let`s with unit suffixes, one
  idea each; don't chain more than a few terms without naming the result.
- **Tuned values explain themselves.** Each gain or limit says what raising it does
  ("higher: tighter hold, oscillates past 0.3"), its unit, and its evidence `(#n)`.
- **Plain over clever** in new code: a function before a generic, a generic before a macro; a
  new trait only for a second impl or a test double.

### Locality

Related code sits together, so a reviewer reads one behavior in one place.

- **One concept, one module.** A component's config, defaults, `ParamTable` and metadata,
  constructor, tick method, and helpers live in its module. A change touching many files for one
  behavior suggests the behavior is split across modules that should be one.
- **Top-down order in a file:** public type and its rustdoc, config, `impl` (entry points
  first), then private helpers in call order, each below its first caller.
- **Constants next to their user.** A constant used once is defined beside that use; a shared one
  goes in the module that owns the concept, never a catch-all `constants.rs`.
- **Tests mirror the source:** in its order, with test helpers next to the tests using them.
- **Reviewable diffs:** moves, renames, and reformatting in their own commit, apart from behavior
  changes.

## Testing

Three tiers ([verification](docs/architecture/verification.md)): automated tests prove core
flight logic, in CI; the RealFlight suite and the board suite confirm it and never replace it.
A behavior only a simulator flight or the board has shown isn't verified.

- **Keep the sim trustworthy and grow it as needed.** It stays deterministic (a flaky test is a
  bug, never a rerun), its physics has its own tests, and it stays bounded on extreme commands.
  When a flight shows an effect the sim leaves out and flight logic depends on it, fit the effect
  to the measured data (in `docs/findings/`) and land the test that needed it; an effect not
  modeled yet goes in the sim README's **Limits** with an issue. A PR that closes or finds a gap
  updates **Limits**.
- Unit tests sit next to the code in `mod tests;` files (e.g. core `src/flight_loop/tests.rs`,
  `src/mixers/table/tests.rs`; sitl-realflight `src/vehicle/tests.rs`). Simulator-dependent
  checks are examples, not tests; closed-loop checks that need no realism fly `lapwing-sim`
  in its `tests/`.
- **Closed-loop behavior** (loops, guidance, commanders, failsafe, mixer limits) is tested on
  `lapwing-sim`, wired through `tests/common` (`pipeline`, `hover`, `probe`, `autotune`,
  `fly`). New flight behavior lands with its test there. Reproduce a suspected flight bug there
  before filing it, put the measured repro in the issue, and land the fix's regression test
  there. A behavior the sim shows but the fix waits on stays `#[ignore = "... (#n)"]`.
  `FlightLoop` exposes no telemetry mid-run: read per-tick values in `fly`'s callback, recorded
  ticks after `into_parts()`, or the link's downlink.
- **Sim test bands** come from a cited external target (ArduPilot, PX4: module and method or parameter) or a measured
  value with its margin stated beside the constant, never from the thresholds of the code under
  test. A band that only a tuning change can meet comes with that tuning, in `airframes`, from
  the sim autotune where it covers the loop.
- When a band or a tuning trades climbing against sinking, bias toward climbing: a climb costs
  height, a sink can end in the ground (#343).
- Name tests after the behavior they protect (`maintains_pitch_hold`), not the function.
- Table-driven tests are the default for control math, one row per scenario. Use `assert2`
  (`assert!`/`check!`) and `approx::assert_relative_eq!` for floats.
- A failing `assert2` check diffs both sides' `Debug` output line by line, so a failing check on
  two large byte buffers (a log file) can take gigabytes per test, and mutants fail many at once.
  Compare large buffers through a wrapper whose `Debug` prints the length and a checksum, and cap
  a test double's growth (writes, loop passes) so a mutant fails fast instead of running away.
- Doubles: core `testing` feature (`NullVehicle`, `ConstantCommander`, `RecordingTelemetry`,
  `conformance`), recovered with `FlightLoop::into_parts()`; no per-crate `Mock*` pipeline types.
  The FC side of the link is `FcLink`, in tests and examples alike. A MAVLink connection is
  `lapwing_mavlink::testing::MockConnection`. Mock other traits by hand (e.g.
  `MockRealFlightBridge`); `mockall` isn't a dependency.
- A change that keeps existing airframes flying as before while changing a unit or a scale
  (#448's pusher range) pins their old actuator commands in a test. A refactor meant to change
  no behavior compares sim runs on `main` and the branch: a temporary `eprintln!` of what it
  touches (each tick's `TelemetryRecord` in `fly`'s callback; for autotune, each event and the
  final config), stderr kept apart from stdout (the harness's lines interleave), sorted,
  byte-identical (#828).
- A test that guards a fix must fail without it: revert or mutate the fix locally, and say so in
  the PR. Commit or `git add` the fix before mutating it: `git checkout -- <file>` restores the
  index, so it wipes an unstaged fix along with the mutation. A check whose threshold reads the
  mutated config can fail for the wrong reason (a sink limit of 0 turns "not sinking past the
  limit" into "not sinking"): name the failures that are the intended ones. A `check!` inside a
  loop over rows panics at the end of that iteration, so only the first failing row reports:
  confirm each row fails on its own (e.g. run it first).
- A log line or check offered as evidence that a setting took effect reads the result on its own,
  not through the helper that applied it, or it hides what the helper missed (#781). Break the
  helper once and confirm the check shows it.
- Numbers in a PR come from the code it ships: after changing a default the numbers rest on,
  rerun the probes and sweeps behind them (#725's restart numbers came from a probe at a
  velocity σ the code didn't ship).
- Keep each row's values clear of the thresholds they test, so `f32` rounding can't decide the
  row: three 0.1 s ticks may not reach 0.3 s (use a 0.35 s timeout), and an input whose
  windowed mean lands on a limit passes or fails by rounding (move the input until it clears).
- Give a test of a relative value (height over the ground, offset from home) rows with a nonzero
  reference, above and below 0: at 0, adding and subtracting it agree, and a flipped sign passes.
- A test that raises a process-wide signal gets its own `tests/*.rs` binary, one signal each.
- `proptest` and `criterion` aren't dependencies; add one only with a test or benchmark using it.
- A new `ParamTable` gets a `ParamMetadata` table in the same file and a row in core
  `src/params/metadata/tests.rs`, which checks its ranges against `validate`.
- Coverage target: **90%+** lines overall (Coveralls on `main`, Linux CI), plus branch coverage
  by level below. A PR doesn't lower either, and new library code is covered at 90%+ of lines.
  Examples and firmware are excluded (`just cover`). Branch coverage counts `if`, `while`, `&&`,
  and `||` conditions, not `match` arms.

### Criticality levels

Rigor scales with what a fault can do to the vehicle, as DO-178C's design assurance levels do. A
file takes the level of its row; a new file takes its module's.

| Level | A fault can | Code |
|---|---|---|
| **High** | crash the vehicle, fly it away, or keep it from disarming | core `flight_loop`, `commanders/{arm_hold,crash,liftoff,tilt,failsafe,estimator_failsafe,touchdown}`, `estimation` (not `synthetic`, `test_support`), `controllers`, `guidance`, `stabilizers` (not `*/tuning`), `mixers`, `math`, `view`, `composition`, `lib.rs`; `lapwing-drivers`; `firmware/<board>` (no host tests: flown, not measured) |
| **Medium** | spoil a flight or a tune that High code then catches | core `tuning`, `stabilizers/*/tuning`, `params` and every `*/params.rs`, `timing`, other `commanders`; `lapwing-link`, `lapwing-mavlink`; pilot `hub` (which source commands), `mission` (the targets a mission flies), and `arm` (arms and holds an arm with no ground station) |
| **Low** | cost a simulator run or a ground station view | sitl and its backends, bridge, pilot (but `hub`, `mission`), tools, sim, core `testing` and `estimation/{synthetic,test_support}` |

- **High:** every branch the PR adds or changes is covered, and no mutant of a changed line
  survives (`cargo mutants --in-diff`). An uncovered branch or surviving mutant that no test can
  reach (an equivalent mutant, a numeric guard) is named in the PR with why; an equivalent
  mutant goes in `.cargo/mutants.toml`'s `exclude_re` with a comment. `cargo mutants` never
  deletes a statement, so each changed assignment, reset, or clear is also deleted by hand and
  fails a test or is named in the PR as above. Each per-tick input has robustness rows: NaN,
  ±inf, its range's ends, and zero where it divides (input policy).
- **Medium:** 90%+ lines; the verifier reports branch gaps and survivors, the builder decides.
- **Low:** the coverage target above.

## Simulators and flight checks

- Each backend crate's README owns its setup and usage. A backend meets the frame and timing
  contracts and covers every conformance scenario with `lapwing::conformance_tests!`;
  known gaps stay `#[ignore]`d with a reason linking an issue.
- PRs that change flight behavior, the link, or the bridge end with a RealFlight check: the
  RealFlight suite's flights that cover the change
  ([#819](https://github.com/wboayue/lapwing/issues/819), planned; until then the
  flight-check skill). The check confirms the sim tests; it doesn't replace them.
- Firmware and driver PRs run the board suite on the board (`just board-check`; the ark-fpv
  README's bench checks for what it doesn't cover) on the PR's head before it merges, and the PR body records it; a new
  driver adds its check to it. Host checks don't show the board boots: #825 passed them all and the
  board stayed dark (#829). An agent flashes the board itself with `just fw-flash` while it runs
  firmware (DFU by the link's request, through a running pilot or on the board's port, else a
  1200-baud touch of the port, which a running pilot holds; disarmed); only a board that doesn't
  (dark, no USB device) needs the maintainer for BOOT0. One agent uses the board at a time: a
  builder asks main first ([build-issue](.claude/skills/build-issue/SKILL.md)), and whoever flashes
  says what it runs after. A board that misbehaves without a probe:
  [`.claude/skills/board-debug`](.claude/skills/board-debug/SKILL.md).
- **Before any simulator run, or reading one's CSV or log, follow
  [`.claude/skills/flight-check`](.claude/skills/flight-check/SKILL.md):** scripted runs,
  tick-rate screening, comparable runs, stopping, and per-simulator setup. The measured facts
  behind it are in [`docs/findings/`](docs/findings/README.md).
- Tuning an airframe's loops with autotune (baseline, design runs, median gains, laps against
  `main`, docs): [`.claude/skills/airframe-autotune`](.claude/skills/airframe-autotune/SKILL.md).
- **RealFlight runs unattended.** While RealFlight and its bridge proxy are up
  ([how to check](.claude/skills/flight-check/realflight.md#setting-up-realflight)), an agent sets
  the model, field, and wind and flies scripted runs without asking, unless it finds a model no
  agent loaded. One agent uses it at a time. With
  either down, ask the maintainer to start it. X-Plane runs, and flights that need someone at the
  sticks, wait for the maintainer's go.
- Confirm which model is loaded before every run, with whoever is at the simulator or, for
  RealFlight, by setting it (the realflight-skills plugin's `realflight-control`);
  never assume it from the last run or a go.
- A setting that depends on a model gap listed in the `lapwing-sim` README's **Limits**
  needs a RealFlight flight; the sim passing it isn't enough.

## Commits, PRs, and releases

- Small, imperative commit subjects, referencing issues as `(#id)`. Flight-behavior changes
  include simulator context (model, mode, what was flown).
- A PR body states the scenario tested and how to reproduce it (commands, configs), with
  telemetry or screenshots when behavior is visible. It becomes the squash commit message:
  summary first.
- PR bodies and issue comments name external software's behavior and file ("as ArduPilot's
  `AP_TECS` does"), not line numbers: those date as upstream moves. Code comments cite the
  same way (**Coding style**).
- Squash-merge a single-change PR (`<PR title> (#id)`). Rebase-merge a PR with follow-up commits
  (fixes found during implementation or review) to keep that history: each commit a
  self-contained step that builds and passes, subject referencing the issue. Squash it instead
  when a commit doesn't build and pass on its own, or carries a design the PR later drops (#902).
  Merge commits only for long-lived branches.
- The PR that completes an issue says `Closes #n`; GitHub closes on that phrase anywhere in the
  body, so don't use it for issues the PR doesn't finish.
- Problems found during implementation or review get follow-up commits in the same PR, not new
  issues. File an issue instead when the fix significantly grows the PR's scope or needs a
  flight the PR didn't already need; an unfixed pre-existing bug gets a `bug` issue with repro
  steps.
- `main` is protected by the repository ruleset `main` (`gh api repos/wboayue/lapwing/rulesets`):
  PRs only, no force-push or deletion, and the `test`, `lint`, `msrv`, and `embedded` jobs of the `test`
  workflow must pass. Rewriting published history needs the ruleset off briefly, on the owner's
  explicit go only.
- Merging, including the bottom of a PR stack (CI runs only on PRs based on `main`):
  [`.claude/skills/merge-pr`](.claude/skills/merge-pr/SKILL.md).
- A PR that changes a workflow running only on `main` (`coverage`) runs it on its branch first
  (`gh workflow run <workflow> --ref <branch>`) and links the run in the PR: otherwise its first
  run is the merge.
- Pass PR bodies to `gh pr create`/`edit` with `--body-file` (inline heredocs in `$(…)` break on
  apostrophes). Before editing a body, fetch it from inside the repo
  (`gh pr view <n> --json body -q .body > <file>`) and check it isn't empty (`[ -s <file> ]`): a
  `gh pr view` run outside the repo failed, left the file empty, and the edit blanked the PR
  (#902).
- **Docs follow the code in the same PR.** Each fact has one home; others link to it:
  - crate `README.md`: that crate's purpose, usage, and features;
  - root `README.md`: overview, **Status**, crate index, boards, simulators, quick start;
  - `AGENTS.md`: layout, commands, rules, checklist;
  - `CONTRIBUTING.md`: entry point for outside contributors, linking here;
  - `SECURITY.md`: supported versions and reporting;
  - `.github/` templates: what an issue or PR must include;
  - `architecture.md`: design principles, crate boundaries, dependency rules, the input
    policy, and a few lines per subsystem linking its doc;
  - `docs/architecture/`: one doc per subsystem (flight loop, config, flight regimes, link, pilot,
    simulators, autotune, verification): its design, the rationale for its contracts, and
    rejected alternatives;
  - `docs/glossary.md`: control and airframe terms, one definition each;
  - `docs/tuning/`: how to tune an airframe type (order, knobs and params, symptoms, a worked
    example); the airframe code holds the values and the flights behind them;
  - `docs/findings/`: measured simulator and flight facts, one per file, with their data;
  - `docs/hardware/`: one spec sheet per board or peripheral (pinouts, buses, addresses,
    clocks, settings, bench quirks), each fact citing its source. Whoever learns how to
    configure a part writes it there in the same PR;
  - `.claude/skills/`: procedures run on demand (flight checks, RealFlight control, filming a
    demo, airframe autotune, building an issue, verifying, merging, releasing, reflecting on a
    session for lessons to record);
  - core rustdoc: the frame contract (`VehicleState`) and timing contract (`Vehicle`).
- **Status claims match what has flown.** When that changes (a new airframe, simulator, board,
  or published crate), update in the same PR: the root README **Status** and its tables, the
  board's firmware README, `SECURITY.md`'s scope line, and the repo description
  (`gh repo edit --description`). Plans say "planned" and link their milestone.
- **Changelogs:** each published crate has `CHANGELOG.md` ([Keep a
  Changelog](https://keepachangelog.com/en/1.1.0/); `lapwing-tools` has none). Every
  user-facing change adds a bullet under `[Unreleased]` (`Added`/`Changed`/`Deprecated`/
  `Removed`/`Fixed`/`Security`, each heading once: add to an existing one), breaking changes
  marked **Breaking** (an API, CLI, or wire change users must act on) or **Breaking
  (behavior):** (unchanged code and params fly differently: a new default, filter, or
  [control law](docs/glossary.md)); skip internal churn. A new
  crate's `[Unreleased]` is a feature summary until its first release, with no **Breaking**
  marks. Once a link release is out, any message shape change bumps `PROTOCOL_VERSION`.
  After a rebase onto a `main` that bumped it too, take the next number: Git merges two equal
  bumps without a conflict (#828).
- **New published crate:** inherits `[workspace.package]`, has its own `README.md` (absolute
  GitHub links; crates.io doesn't resolve relative ones) and `CHANGELOG.md`, and symlinks
  `LICENSE` (`ln -s ../../LICENSE`). Check with `cargo package -p <crate> --list`.
- **Releasing:** [`.claude/skills/release`](.claude/skills/release/SKILL.md).

## Workflow

**Bugs before features.** When choosing what to work on next, take an open `bug` issue over
new work: a feature built on a known bug inherits it, and its flight checks read the bug as the
feature's. A bug found while building a feature is fixed in that PR or filed (**Commits, PRs,
and releases**), not worked around.

**Airframe order.** The first physical airframe flown is the Quail X4
([maiden-hover](https://github.com/wboayue/lapwing/milestone/11)), then the eXplora. Among
features, take work that brings the next airframe's flight closer first.

1. Review every plan before implementing it, and include the review in the plan; a separate
   agent verifies the finished PR before it merges (**Builder and verifier**). Fixes go in the
   same PR as follow-up commits; deferred items get issues (**Commits, PRs, and releases**).
   The lenses, for both:
   - **Boundary:** on the right side of the link (**Layout**)? Missions, perception, and
     protocol on the companion; nothing the flight controller needs to stay safe waits on it.
   - **Duplication:** logic, constants, or helpers repeated in the change or already elsewhere
     (check core `math` and sibling crates first).
   - **Single responsibility:** one job per type or function; I/O, scheduling, and pure
     math/mapping kept apart.
   - **Composability:** dependencies injected (connections, addresses, clocks), configuration
     explicit, public surface no wider than callers need.
   - **Performance** in the hot path: per-tick allocation, blocking I/O, redundant trig or `libm`
     calls, flash size.
   - **Readability:** could a developer who isn't a controls expert follow the change from its
     rustdoc and names alone? Related code adjacent, terms in the glossary, signs and frames
     stated (**Readability**, **Locality** under **Coding style**).
   - **Agent-operable:** could an agent run, stop, and judge the change unattended? Started
     from the command line or a script, its effect visible in telemetry or a recorder column,
     its tunables exposed as params with ranges, a new tool's output and exit status parseable
     ([design principles](architecture.md#design-principles)).
   - **Autonomous first:** can an operator fly what the change adds with no RC input, from a
     mission item, a link command, or the pilot's HTTP routes? Does every failsafe it touches
     end without sticks (a flight armed on sticks aside)? A stick-only path, manual modes
     aside, names the issue for its autonomous one.
2. Before designing around external software (QGC, MAVLink peers, simulator clients, other
   flight stacks), verify its behavior in its source, not from memory, and record where it
   lives (module and function or parameter, no line numbers) in the issue or PR. This repo is
   MIT: from GPL code (ArduPilot) cite and describe the behavior in your own words, then
   implement from that description; never copy or translate its code.
   Do the same by default with permissive code (PX4 BSD-3-Clause, QGC Apache-2.0).
3. Read the relevant trait in core `src/lib.rs` and its existing impls before adding one.
4. Add tests with the code, covering the boundary and error cases, not just the happy path.
5. Run `cargo fmt --all && just lint && cargo test --workspace --all-features` before a PR.
6. Compare against `main` in a throwaway worktree (`git worktree add <dir> main`, own
   `CARGO_TARGET_DIR`), not a `git stash` round-trip.
7. Before planning a fix to flight behavior, measure the candidates (settings and designs) on
   the sim with a throwaway `#[ignore]` sweep test in a scratch worktree, and put the table in
   the plan. Then run the chosen one on seeds the sweep didn't use, and for as long as a real hold
   lasts: #1104's fix raised 0 of 675 takeoffs on the seeds it was tuned on, 137 of 6,264 on new
   ones, and 43 of 360 ten-minute hovers. Rejected designs go in the PR with their numbers, rerun
   by the builder (not quoted from the plan), and the sweep behind them as a patch the verifier
   can apply (#922). A behavior only the sim shows,
   in a regime no flight data backs (the sim README's fits and **Limits** say which), first gets
   `main` flown on RealFlight: #892's 25 m inverted fall was the unfitted sim's, and a built,
   verified fix was reworked once RealFlight showed 5–12 m.
8. Tune a new airframe's loops on a sim model sized from it (X-Plane's `.acf`, RealFlight's
   `.RFX`, or its measurements, plus probe flights), then confirm in RealFlight or X-Plane: trial
   there confounds coupled loops and ends in crashes (the Alia's hover from a model, #351; its
   plane side, #392). An `.RFX` is a zip; its `.rfvehicle` holds the mass, motors, props, and
   surfaces. The RealFlight models' RFX files are available (ArduPilot
   [SITL_Models](https://github.com/ArduPilot/SITL_Models/tree/master/RealFlight/Released_Models)
   for the Titan Cobra; the eXplora and QuadCopterX from the maintainer).
9. Work on a normal branch in the main checkout. Use a worktree only to keep clear of
   other work in the repo at the same time: another agent (a peer session, a builder or
   verifier beside you; check `git worktree list` and the running sessions), a checkout
   holding changes you didn't make, or a throwaway build of `main` to compare against (step 6).

### Builder and verifier

The agent that writes a change doesn't verify it: it checks what it meant to build, and
repeats its own blind spots. Every PR gets a verifier before it merges, following
[`.claude/skills/verify-pr`](.claude/skills/verify-pr/SKILL.md). A docs-only PR that states no
measured or flight facts gets the review only (the lenses above). A Dependabot PR that changes
only `Cargo.lock` files, with no one else's commits, needs no verifier: CI tests the workspace
on it, and builds the firmware (no test runs it).

- **Builder:** plans, implements, writes the tests, runs the **Pre-PR checklist**, opens the PR,
  and supplies the evidence behind every number in it. The verifier doesn't replace its own checks.
  A builder spawned as an agent, alone or beside others, follows
  [`.claude/skills/build-issue`](.claude/skills/build-issue/SKILL.md).
- **Models:** planning (the plan and its review) runs on Fable; implementation (code, tests,
  docs, the PR) runs on Opus. A builder spawned to implement a plan gets `model: opus`.
- **Verifier:** a fresh agent with none of the builder's context. It reports and the builder
  fixes: it pushes nothing, edits only throwaway code in its own worktree, and launches no
  simulator flights.

## Pre-PR checklist

- [ ] `cargo build --workspace` and `cargo test --workspace --all-features` pass.
- [ ] `just embedded` passes (core `no_std`, firmware formatted and links; fix with `cargo fmt` in
      `firmware/<board>`).
- [ ] `cargo fmt --all` clean; `just lint` passes (CI fails on any warning).
- [ ] New fallible APIs return `thiserror` types; no new panics, `.unwrap()`, or `.expect()` under `src/`.
- [ ] New control math (PID, quaternion, transforms) has table-driven tests.
- [ ] New or changed flight behavior has a sim or unit test; a sim gap it found is in **Limits**.
- [ ] Firmware or driver change: the board suite passes on the board (`just board-check`).
- [ ] Public API has rustdoc with at least one example.
- [ ] Hot-path code allocates nothing per tick.
- [ ] Coverage stays at or moves toward 90%+.
- [ ] High-criticality changes: branches covered, no surviving mutants on changed lines (or each named in the PR).
- [ ] Owning docs, status claims, and affected changelogs reflect the change; comments state the current code.
- [ ] New or changed control terms are in `docs/glossary.md`.
