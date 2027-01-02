# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `copter-companion-xplane --record <csv>` writes a row per tick, with the run's metadata and summary
  beside it, and logs each flight mode change and refusal (#352).

### Changed

- **Breaking (behavior):** `alia250` slows down without its nose swinging up to 40–49° (#1152): at
  most 9° of pitch over up to 45 s (`TRAN_VT_PIT_MAX`, `TRAN_VT_TIMEOUT`), and its copter legs speed
  up and brake at 1 m/s². A forward transition canceled at 20 m/s or faster slows down the same way
  first (`TRAN_CANCEL_SPD`), and plane flight holds its height for 4 s (`TRAN_FW_HOLD`).
- **Breaking (behavior):** `copter-companion-xplane` and `copter-autotune-xplane` refuse to arm a
  copter leaning more than 30° (core's `FS_ARM_LEAN`, #993).
- **Breaking (behavior):** `copter-companion-xplane` and `copter-autotune-xplane` disarm a
  copter that tips over while lifting off, `crash check: disarmed` in the log (core's
  `FS_TKO_CHECK`, #985).
- **Breaking (behavior):** `alia250` flies 3× core's altitude gains (`GUID_ALT_P` 4.5, `_I` 0.6,
  `_D` 6): on core's, a land in 25 m/s of wind hung 23 m up (#1083).
- **Breaking (behavior):** `alia250`'s position hold can take out more wind (`GUID_LAT_IMAX` 100,
  from 12.5): on the sim, it stayed 8 m downwind of its waypoint in an 8 m/s crosswind (#1156).

### Fixed

- **Breaking (behavior):** `copter-companion-xplane` no longer disarms the Alia in the air on a land
  its wing holds level (core's `set_wing_may_carry`, #1068); landed in more than 20 m/s of wind it
  stays armed, at rest on its gear.

## [0.6.0] - 2026-12-29

### Added

- Every X-Plane example on the link reports its airframe's values as the params' defaults
  (#229), which QGC offers to reset to.

### Changed

- **Breaking (behavior):** `copter-companion-xplane` lands a vehicle whose link stays lost
  10 s into the failsafe's hold, and disarms it on touchdown (core's `FS_LAND_AFTER`, #1034).
- **Breaking (behavior):** `copter-companion-xplane` and `copter-autotune-xplane` disarm a
  crashed copter after 2 s upside down, `crash check: disarmed` in the log (#986).

## [0.5.0] - 2026-12-15

### Changed

- **Breaking:** renamed from `stable-flight-sitl-xplane` to `lapwing-sitl-xplane`.
  The library is now `lapwing_sitl_xplane` (was `stable_flight_sitl_xplane`):
  update the dependency and its `use` paths.
  Earlier versions stay on crates.io as `stable-flight-sitl-xplane`.

## [0.4.0] - 2026-12-15

### Added

- `XPlaneVehicle::sim_time` (#790): a `SimTime` handle reading the simulator time of the
  vehicle's newest state, outside the flight loop that owns it. The examples that take
  `--record` end each row in it, `sim_time_s` (`SimTimeColumns`), so a run reads on X-Plane's
  clock without a capture beside it.
- `XPlaneVehicle::sim_time_s` (#789, #874): X-Plane's simulator time of the newest state for
  the runner to follow, `None` while X-Plane is silent or paused. X-Plane steps a long frame
  further than it took, so its clock ran 1.10–1.11 times the host's.
- `capture::read_capture_with` reads a capture's own columns beside its samples, and
  `capture-state-xplane` ends each row in `wall_s`, the host's clock, so a capture shows where
  X-Plane's clock ran apart from the wall's (#701).
- `capture-state-xplane` follows `wall_s` with X-Plane's timing datarefs: its time step
  (`frame_rate_period_s`), smoothed frame time, requested and achieved speed ratios, ground
  speed multiplier, time-step override, and flight time (#789).
- The autotune examples (copter and plane) with `--record x.csv` also write the autotune's
  results as `x.autotune.jsonl` (#743): each fit, judged gain, and stage result, and every
  loop's tuned gains on completion.
- The examples that take `--record x.csv` also write the run summary as `x.summary.json`
  (#741): ticks, average rate, overruns, skipped ticks, and slow stretches.
- The examples that take `--record x.csv` write what produced the run as `x.meta.json` before
  the first tick (#742): build, example, arguments, airframe, and the params `--param` changed.

### Changed

- **Breaking (behavior):** `airframes::alia250()`'s total energy control weights airspeed 0.8
  in pitch (`PGUID_SPDWEIGHT`, ArduPilot's 1): pitch rang with X-Plane's own airspeed motion at
  2–2.5 s on the 45 m/s leg. Pitch tracking error RMS over the transition lap fell to
  0.46–0.49° from 0.55–0.56°, and its peak sink to 3.04–3.05 m/s from 3.36; the descent
  lap's turning descent sinks 4.74 m/s against 4.62 (#582).
- **Breaking (behavior):** the X-Plane examples run under `RealTimeRunner::run_on_sim_clock`
  with `XPlaneVehicle::sim_time_s`, so each tick's `dt` covers X-Plane's simulator time, about
  12% more than the 4 ms period on the Alia's descent lap (#789), and more on a host that
  ticks slower than 250 Hz (#874): rate and position derivatives read lower, integrators,
  ramps, and timeouts run faster against the airframe.
- **Breaking (behavior):** `airframes::alia250()`'s plane roll rate limit is 12°/s
  (`PSTAB_RMAX_X`, was 15°/s): within the 0.8 of the aileron the plane design holds a rate
  with, where at 15°/s its roll design flipped between τ 0.6 and 1.4 s over three runs (#694).
- `plane-autotune-xplane` holds the Alia's roll design and step tests to the plane default's
  clip: at the 12°/s roll rate limit the sim Alia's roll steps don't clip (#694).

### Fixed

- **Breaking (behavior):** `vehicle_state`'s vertical speed includes the earth's curvature
  under X-Plane's flat local frame: `local_vy` + (r · v)/R, r and v the horizontal local
  position and velocity (#701). Flying away from local (0, 0) the vehicle climbs faster than
  `local_vy` reads, up to 0.4 m/s at 50 m/s 56 km out (Oceano's local origin), which TECS and
  the altitude loops now see; over an Alia lap, vertical speed integrated over simulator time
  matches the elevation change within 0.1 m, where it was 4 m off.

## [0.3.0] - 2026-11-12

### Added

- `plane-autotune-xplane` example (`just fly-xplane-plane-autotune`): plane autotune of the
  Alia 250's cruise side from an attitude hold 6 km offshore (`flights/alia_plane_tune.csv`),
  then home and a landing on the spawn (#537).
- `plane-probe-xplane` holds the rudders open loop on each leg (`--yaw-hold`, default 0.15;
  4 s right, 8 s left, 4 s right) for the yaw damping and sideslip fit; `--no-pulses` and
  `--no-roll-holds` skip the pulses and the roll holds. The log's times are the recording's
  `wall_s` (#458).

### Changed

- **Breaking (behavior):** `airframes::alia250()`'s plane yaw rate feedforward is 0.999
  (`PSTAB_YAW_FF`, was 3.57), the sim Alia's from its yaw damping and rudder power fitted to
  X-Plane's rudder holds (#458). On `flights/alia_transition_lap.csv` it holds a third of the
  rudder in plane flight (mean 0.030 against 0.097) and flies the lap as before: peak sink
  3.31 m/s against 3.33, handoff dip 4.1 m against 4.0, roll RMS 1.72° against 1.71°.
- `plane-autotune-xplane` lets the Alia's roll design clip for 0.3 s, as its roll step tests
  may: holding its 15°/s roll rate limit takes more aileron than the design's 0.8 (#458).
- **Breaking (behavior):** `airframes::alia250()`'s plane side answers altitude errors on a
  3 s total energy time constant (`PGUID_TCONST`, was 5 s) and flies pitch rate I 1
  (`PSTAB_PIT_I`, was 0.5) (#547). A descent turning at the 20° bank cap sank 5.65 m/s past
  its 5 m/s limit on `flights/alia_descent_lap.csv`; it now peaks at 5.14–5.24 m/s over
  three runs. The handoff out of a forward transition sinks faster, 3.2 m/s against 2.1, and
  dips 4.2 m against 2.4 on `flights/alia_transition_lap.csv`.
- **Breaking (behavior):** `airframes::alia250()`'s plane roll and pitch rate gains and
  attitude time constants are the plane design's in X-Plane, the median of three runs: roll
  P 0.0138 I 2.56 FF 2.81, τ 0.707 s; pitch P 0.482 I 10 FF 0.859, τ 0.876 s (#537). Pitch
  rate steps reach 0.82 of the step, against 0.50 on the hand tune.

## [0.2.0] - 2026-10-30

First release.

### Added

X-Plane 12 simulator backend over [xplane-bridge](https://crates.io/crates/xplane-bridge)
0.1 (#351):

- `XPlaneVehicle`: `StateSource` + `Actuator` over UDP datarefs. `connect` subscribes the
  state, resubscribes until every dataref has a value (or `ConnectError::NotReady` names the
  missing), and takes the throttles (and, with `surfaces` or `neutral_wings`, the control
  surfaces).
- Each `XPlaneVehicle` tick polls without blocking and writes the mapped engines and surfaces
  once per frame. A silence or a lost subscription resubscribes, returning frames take control
  again, and dropping the vehicle hands control back to X-Plane.
- `vehicle_state`: an `XPlaneSample` in the core frame contract (quaternion and body rates as
  reported, OpenGL local frame to north/east, elevation above sea level as up, true airspeed).
- `LocalOrigin`: position relative to where the aircraft started (the bridge's `--origin`),
  continuous when X-Plane moves its local origin, re-anchored when the aircraft relocates.
- `ActuatorMapping`: motor slots to `ENGN_thro_use` elements, idle engines held at 0, servo
  slots to wing surfaces (`SurfaceLink`, `Surface`: degrees at each end of the servo's
  range, #392), and wings whose surfaces are held at 0°.
- `StateDatarefs`, `XPlaneSample`, `wait_ready`: the raw state subscriptions, for tools that
  read X-Plane without flying it.
- `capture`: raw samples to and from CSV, with a writer's own columns after them; the
  `capture-state-xplane` example records them read-only while X-Plane flies, for
  `check_frames --sim xplane`.
- `airframes::alia250()`: the Alia 250 as a quadplane (mixer, engine and surface mapping,
  gains): its hover from an engine sweep and a sim autotune, flown in X-Plane (#351), its
  pitch rate P from the X-Plane autotune (#540), and its angle I from step tests there
  (#576); its plane side and transitions tuned on `stable-flight-sim`'s `alia250()` (#392).
  Plane flight below 20 m falls back to a hover (`TRAN_FW_MIN_HGT`, #450).
- Examples flying the Alia 250: `quadplane-manual-xplane` (joystick; `--record`, `--param`),
  `quadplane-auto-xplane` (a waypoint script with plane legs,
  `flights/alia_transition_lap.csv`, #494), and `copter-companion-xplane` (the link in copter
  flight, QGC through the bridge).
- `XPlaneVehicle::state_is_stale`: no frame for 0.5 s, a lagging dataref, or X-Plane paused;
  `XPlaneVehicle::is_paused`.
- The `copter-autotune-xplane` example autotunes the Alia's hover on its lift rotors
  (`StagePlan::large_copter_search` from `flights/alia_hover.csv`, `--step-test`,
  `--stages none`), waiting while the state is stale (#540).
- `sweep::EngineSweep` and `engine-sweep-xplane`: a multirotor's yaw sign per diagonal,
  liftoff throttle, motor lag, and moment response, measured on the runway.

[unreleased]: https://github.com/wboayue/lapwing/compare/lapwing-sitl-xplane-v0.6.0...HEAD
[0.6.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-sitl-xplane-v0.6.0
[0.5.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-sitl-xplane-v0.5.0
[0.4.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-sitl-xplane-v0.4.0
[0.3.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-sitl-xplane-v0.3.0
[0.2.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-sitl-xplane-v0.2.0
