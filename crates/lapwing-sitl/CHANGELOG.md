# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Fixed

- **Breaking (behavior):** `ScriptCommander` flies a plane leg ending in a maneuver straight to
  its waypoint, with no early turn onto the next leg, so the maneuver starts wings level unless the
  plane loiters there for its altitude first (#1116).

## [0.6.0] - 2026-12-29

### Added

- `hil::FrameClock` (#1009): a HIL frame's `dt`, the simulator time between the state it
  carries and the last frame's (the host's clock between the reads, times the simulator's speed
  against it over 10 s), held to the board's step bounds.
- `runner::SimClock::with_window_s` (#1009): the ratio measured over a longer window, for a
  simulator clock too coarse for a second's.
- `hil::copter_params` (#306): the params that turn a board on core's default copter guidance
  and stabilizer into a simulated airframe, as `ParamChange`s, for a HIL host to set.
- `estimation::EstimationFeed` (#243): records an estimate beside the truth from outside the
  vehicle (a HIL host).
- `diagnostics::answer` replies to the param store's requests (#148): no store, and a save or
  erase `Unsupported`: a simulator keeps no params across a run.
- `diagnostics::answer` replies to the flight log's request (#408): `LogState::Unsupported`, a
  simulator keeps no on-board log.
- `diagnostics::answer` replies to the stage timing request (#322) and its reset (#942): `None`,
  a simulator times no stages of its tick.

### Changed

- **Breaking:** the recorder's loop fields end in `crashed` (#986): 1 from a crash check's
  disarm until the next arming; then `landed` (guidance's ground reading: 1, 0, or NaN; #985).
- **Breaking (behavior):** `ScriptCommander` sends each waypoint's next target, except on a
  plane leg ending in a back transition, which flies level to its waypoint; plane legs pass
  a corner on its bisector, copter legs only past the end of the leg (#658).
- **Breaking (behavior):** `EstimationColumns` writes `est_*_ok` from the record's
  `TelemetryRecord::estimator_health` (#883): NaN for a vehicle with no estimator, and a HIL
  recording now holds the board's health.

## [0.5.0] - 2026-12-15

### Changed

- **Breaking:** renamed from `stable-flight-sitl` to `lapwing-sitl`.
  The library is now `lapwing_sitl` (was `stable_flight_sitl`):
  update the dependency and its `use` paths.
  Earlier versions stay on crates.io as `stable-flight-sitl`.

## [0.4.0] - 2026-12-15

### Added

- `diagnostics::answer` replies to `DiagnosticsRequest::RawSensors` with no readings (#132): a
  simulator's sensors need no calibration.

- `EstimationColumns` records the estimate's horizontal position and velocity (#809):
  `est_north_m`, `est_east_m`, `est_vel_north_mps`, `est_vel_east_mps`, relative to the
  estimator's own origin, NaN where it has none.
- `diagnostics` (#804): answers the link's diagnostics requests from a SITL host. `serve` takes
  each request from the `FcPoller` and replies: a `HealthReport` built only when asked
  (`HostHealth::report`: uptime, `BUILD` as the firmware version, a flight-loop task row from
  `RunStats` by `flight_loop_task`, sensor rows, the estimate's health, arm blockers, the link's
  counters), no crash report, and a reboot `Unsupported`.
- `RunStats::max_step` and `RunStats::long_steps` (#804): the longest `step_timed`, and the steps
  longer than the period.
- `recorder::SimTimeColumns` (#790): wraps a column set and appends `sim_time_s`, a
  simulator's own time read from a closure each row, for one whose clock runs apart from
  `wall_s` (X-Plane's).
- `RealTimeRunner::run_on_sim_clock` (#789, #874): `run_with`, each tick's `dt` following a
  simulator's own clock. It reads the simulator's time from the loop before each tick, and
  `runner::SimClock` measures the simulator seconds per loop second over the last second, so
  the loop's `dt`-based clocks keep the physics' time on a slow host (RealFlight's physics
  follows the wall's at any exchange rate) and on a simulator that runs ahead of it
  (X-Plane's). `RunSummary`'s `loop_s` sums the `dt`s given.
- `runner::RunSummary` (#741): a run's ticks, elapsed and average rate against nominal,
  overruns, skipped ticks, and the host's slow stretches and time slow as data.
  `RealTimeRunner::summary` makes it from the returned `RunStats`, and
  `RunSummary::write_beside` writes it beside the recording as `<stem>.summary.json`.
- `autotune::results` (#743): an autotune's events as data. `AutotuneLog` writes each
  `AutotuneEvent` beside the recording as a line of `<stem>.autotune.jsonl` (fits, step
  responses, judged and committed gains, failures with their reason, and every loop's tuned
  gains on completion), each flushed as written; `AutotuneRecord` reads it back.
  `TunedConfig::loop_gains` and `tuned_gains` give it each config's gains.
- `sidecar::JsonLines` (#743): a JSON Lines sidecar, one object per line, flushed per line.
- `sidecar` (#741): the convention for files beside a recording, `<stem>.<kind>` with JSON or
  JSON Lines in unit-suffixed keys (`sidecar::path`, `write_json`, `rounded`).
- `recorder::RunMeta` (#742): what produced a recording (build, example, arguments, airframe,
  and the params set away from their defaults), written beside it as `<stem>.meta.json` and
  read back with `RunMeta::read_beside`. `recorder::ParamSnapshot` finds the changed params
  (`recorder::ParamChange`).
- `CsvRecorder::on_loop_time` (#407): `wall_s` from each record's `TelemetryRecord::time`
  rather than the host clock, for records replayed after the flight (`log_to_csv`).
- `autotune::HostTiming` (#705): passes the runner's timing to an autotune supervisor each
  tick, a gap past `HostTiming::FREEZE_GAP` (50 ms) as a freeze (`note_stall`) and
  `RunStats::host_slow` as `set_host_slow`, logging when the host turns slow or recovers. The
  RealFlight and X-Plane autotune examples use it.
- `RunStats` implements `Default` (#705).
- `estimation::{RecordedSensed, EstimationColumns}` (#79): an estimator's estimate and health
  recorded beside the simulator's true state, after any `Columns` set.
- `estimation::EstimationColumns` records the true and estimated vertical acceleration
  (`true_climb_accel_mps2`, `est_climb_accel_mps2`) and `descend_cut`, 1 while a descend cuts
  its thrust (#736).
- `estimation::EstimatorChoice` (#92): the reference filter or the board's (`FusionNav`), picked
  at run time; `EstimatorChoice::fusion_nav_for` tells fusion-nav the synthesized barometer's
  noise.
- `BUILD` (#731): the Stable Flight commit the crate was built from, with a hash of any
  uncommitted changes (`unknown` outside the repo). `RealTimeRunner` logs it before the first
  tick, so each run's log names its build.
- Every recording has the loop's fields after `wall_s` (#745): `elapsed_s` (the measured time
  since the previous tick), `failsafe` (0 primary, 1 fallback, 2 awaiting sticks; NaN without
  a failsafe), and the merged saturation flags (`sat_tilt`, `sat_thrust`,
  `sat_moment_x`/`_y`/`_z`, `sat_mixer_thrust`, `sat_mixer_moments`). `CsvRecorder` writes
  them for any `Columns` set.

### Changed

- **Breaking:** `FitRecord::Wing` gains `roll_in_per_s2` (#640) and `roll_in_lag_s` (#769), the
  wing fit's roll-in and the lag it builds over, and the wing fit's log line reports them: a
  struct literal needs them.
- **Breaking:** `RunStats` gains `slow_stretches` and `slow_time` (#741), the host's slow
  stretches so far and the time spent in them, and `loop_time` (#789), the `dt`s given summed:
  a `RunStats` struct literal needs them or `..Default::default()`.
- **Breaking:** every recording ends its loop fields with `dt_s`, the nominal period, which
  moves each `Columns` set's columns one to the right; `CopterColumns` ends with the body-rate
  setpoint (`sp_p`, `sp_q`, `sp_r`) and the eight motor slots (`motor_0`..`motor_7`) (#407), so
  a copter's rate loops and mixer can be read from a recording or a flight log. Readers by
  column name are unaffected.
- `RealTimeRunner` steps the loop with `FlightLoop::step_timed`, passing the measured time since
  the previous step (#81).
- The recorders' `armed` column reads the loop's arm gate (`TelemetryRecord::armed`), not the
  commander's request (#190).
- The recorders' `stick_yaw` and `stick_throttle` columns read `ControlInput::AltitudeHold`:
  its yaw stick, and its climb stick in `[-1, 1]` (#441).
- `CopterColumns` ends with `stick_throttle`, as `TailsitterColumns` has it (#441).
- `CopterColumns` records the flight `mode`, after `armed`, as the other sets do (#745).
- **Breaking:** recorder columns move (#745): the nine loop fields (`elapsed_s`, `failsafe`,
  `sat_*`) go after `wall_s` in every recording, and `CopterColumns`' `mode` after `armed`, so a
  reader indexing columns by position must reindex. Readers by header name, as the repo's tools
  are, are unaffected.
- The autotune log prints a plane fit's stiffness, damping, and control to two decimals (#694).

### Fixed

- `ShutdownSignal::install` (Unix): a SIGINT and a SIGTERM arriving together exit the process,
  as any second stop signal does; handled on two threads at once, both could only request a
  graceful stop.
- **Breaking (behavior):** `ScriptCommander` stops on a `copter` row's waypoint that has a
  `hold_s` (#616): the leg to it carries a zero fly-through velocity, where it carried the
  follower's leg velocity at cruise speed and braked only inside the 3 m acceptance radius,
  1.8 m past the eXplora's 3 m/s legs in RealFlight. `plane` rows keep their track.

## [0.3.0] - 2026-11-12

### Added

- `ScriptCommander::with_touchdown`: when the script's land has touched down and disarms
  (`stable_flight::commanders::TouchdownConfig`) (#625).
- A script's `pause:<s>` maneuver flies centered rate sticks that long (`Maneuver::pause`,
  #630).
- `autotune::PlaneTuneFlight` and its `PlaneTuneSwitch` (#535): a VTOL's plane autotune
  flight, a script into plane flight, then the `PlaneTuneHold`, then home in plane
  (`PlaneHome`: a leg back and forth through the start at its altitude, the hover-back
  radius, the overfly), a hover back over the start, and a land
  there (or a land in place after a recovery).
- `autotune::log_event` logs plane runs too: `TunedConfig`, implemented for
  `CopterStabilizerConfig` and `PlaneStabilizerConfig`, formats a stage's gains and prints the
  tuned snippet; the wing fit (`Measurement::Wing`) logs its terms.

### Changed

- `autotune::PlaneTuneFlight` hovers back within the script's plane altitude acceptance
  (`ScriptCommander::with_altitude_acceptance`), not always the 10 m default (#625).
- **Breaking:** `autotune::is_inverted` takes the frame the stabilizer probes in
  (`Tunable::probe_frame`; pass `flight_loop.stabilizer().probe_frame()`) and reads the tilt
  there, so a tailsitter's nose-up hover reads level, where the body frame sat at 90° and a
  little pitch either way flipped the check (#539).

## [0.2.0] - 2026-10-30

### Added

- `autotune` (#540): an autotune flight's simulator-independent parts, shared by each
  backend's autotune example. `ThenLand` hovers on a script, then lands and disarms on
  touchdown once its `LandSwitch` says land, and reports `at_hover_point` for the autotune
  to start. `is_inverted` gives the
  run's stop check, `log_event` logs each `AutotuneEvent` down to a pasteable airframe snippet
  of the tuned gains, and `format_brief` gives a summary's means.
- `runner::TickRate` (#438): the rate a `RealTimeRunner` achieves over a sliding window of
  ticks, fed `RunStats` from `run_with`'s hook. The host turns slow under one share of nominal
  and keeps time again over a higher one, so it doesn't flip at the threshold; until the
  window fills, it keeps time. It allocates once, at construction. `TickRate::standard` holds
  the thresholds `RealTimeRunner` uses (#508).
- `RealTimeRunner` logs each slow stretch at `info` (`host slow at <s> s (<Hz> Hz)`, `host
  keeping time at <s> s (<Hz> Hz): slow <s> s`) and their count and total time at shutdown
  (#508).
- `ScriptCommander::anchored` flies a script relative to where the vehicle starts (#494): `x`,
  `y`, and altitude become meters north, east, and up of its first position, so one script flies
  the same route at any spawn point or field. `ScriptCommander::origin_m` reports the start.
- A script's eighth field is a maneuver flown on reaching a `plane` row's waypoint, before its
  hold (#342): `roll:<deg/s>`, `loop:<m>` (negative: outside), and `doublet_roll`,
  `doublet_pitch`, `doublet_yaw` (`:<deg/s>[:<half width s>]`).
  `ScriptCommander::with_maneuver_config` sets their thrusts, path hold, and recovery.
- Every recorder column set records guidance's wind estimate (#473): `wind_north_mps`,
  `wind_east_mps`, `wind_sd_north_mps`, `wind_sd_east_mps`, NaN without one.
- `Columns::header` (#473): the full header `CsvRecorder` writes, `HEADER` by default, so a
  set that wraps another can join both.
- `cli::parse_param`: a `--param NAME=VALUE` argument as a name and value (a clap
  `value_parser`; `ParamArgError` when it doesn't parse), shared by the simulator examples
  that set params before takeoff (#417).
- `joystick_events` example: every gilrs event as CSV, and each gamepad's mapping source and
  native axis and button codes; `--raw` without gilrs's default filters (#446).
- `recorder::QuadPlaneColumns`: a lift+cruise VTOL's hover, transitions, and plane flight:
  both sides' moments and thrust, the cruise output, every lift rotor, the pusher, the
  surfaces, the setpoint, a blend's lift share, and the flight mode (#433).
- `recorder::CsvRecorder`: a `TelemetryPublisher` writing one CSV row per tick (`wall_s`, then a
  `Columns` set) to a file or any writer, or nothing without one; write failures are ignored.
  Column sets `CopterColumns` and `TailsitterColumns` (#337); both include horizontal position
  and ground velocity (`north_m`, `east_m`, `vel_north_mps`, `vel_east_mps`). A
  `Setpoint::Blend` records as `sp_kind` `blend`, with its hover attitude (#391).
- `ScriptCommander` reads an optional fifth CSV field per waypoint, `copter` or `plane`: the
  regime of the leg to it, requested as the leg begins (#124). `ScriptCommander::from_route`
  takes waypoints with their regimes.
- `ScriptCommander` reads two more optional CSV fields per waypoint (#470): `heading`, in
  degrees from north (`WaypointCommand::heading_rad`), and `hold_s`, seconds to keep
  commanding the waypoint once reached (or before the route's land), stopped on it. An empty
  optional field, `regime` included, takes its default.
- `ScriptCommander` reaches each waypoint within its leg regime's altitude band (copter 0.8 m,
  plane 10 m, as PX4), set with `with_altitude_acceptance(regime, altitude_m)` (#359).

### Changed

- Commanders request a regime (#124): `Extreme3DCommander` D-pad Left asks for copter and
  Right for plane (both attitude sticks), Up keeps the regime with rate sticks;
  `SpektrumCommander`'s mode switch asks for plane at one end (an unread switch is copter).
- `SpektrumCommander` and `Extreme3DCommander` no longer fill `AttitudeCommand::mode`/
  `RateCommand::mode` (removed from core, #181); the Spektrum mode switch is read into channel
  `[5]` but not mapped.
- **Breaking:** `RealTimeRunner::run_with`'s hook also gets the `RunStats` so far
  (`FnMut(&mut FlightLoop, &RunStats)`), so a caller can react to a stall between ticks
  (#298). Add a `_` parameter to existing closures.
- **Breaking:** `RunStats` has a `host_slow` field (#508): whether the host runs slow by
  `TickRate::standard` at the runner's rate. Add `host_slow: false` to `RunStats` literals.

### Fixed

- `ScriptCommander` plane legs wait on a waypoint reached off its altitude, loitering
  around it until within the band, and a plane leg ending in a back transition (the next leg
  rotor-borne, or the route's land) takes its waypoint at any altitude, as PX4 does (#451):
  the Alia passed that waypoint 95 m low and flew the leg's line on into a hill.

## [0.1.0] - 2026-10-10

First release.

### Added

- **`RealTimeRunner`:** paces a core `FlightLoop` at a fixed rate on the wall clock, resyncs
  after a stall instead of replaying missed ticks, and returns `RunStats` (counting overruns); `run_with` adds a hook called with the loop before each tick (param writes,
  config swaps). **`ShutdownSignal`:** stops it cleanly on Ctrl-C or SIGTERM (or a manual trigger).
- **Commanders:**
  - `Extreme3DCommander`: Logitech Extreme 3D joystick; attitude/rate modes on the hat, arm
    and disarm buttons.
  - `SpektrumCommander`: Spektrum transmitter via the WS3000T USB dongle; signed stick axes,
    arm on the gear switch.
  - `ScriptCommander`: CSV waypoint scripts (`x,y,altitude,cruise_speed`) over the core
    `WaypointFollower`; loop, hold, or land at the end; `load_waypoints` for other tools.

  Fallible constructors return typed errors (`CommanderError`, `ScriptError`,
  `InvalidFrequency`).
- No telemetry publisher of its own: SITL telemetry goes over the native link
  (`stable-flight-link`), and `stable-flight-bridge` translates it to MAVLink.
- Re-exports the core crate as `stable_flight_sitl::stable_flight`.
- Examples: `extreme_3d_commander` (joystick smoke test), `spektrum_commander` (raw dongle
  values next to the command, for checking the mapping).

[unreleased]: https://github.com/wboayue/lapwing/compare/lapwing-sitl-v0.6.0...HEAD
[0.6.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-sitl-v0.6.0
[0.5.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-sitl-v0.5.0
[0.4.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-sitl-v0.4.0
[0.3.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-sitl-v0.3.0
[0.2.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-sitl-v0.2.0
[0.1.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-sitl-v0.1.0
