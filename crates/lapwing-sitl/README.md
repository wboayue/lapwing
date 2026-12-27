# lapwing-sitl

[![Build](https://github.com/wboayue/lapwing/actions/workflows/test.yaml/badge.svg?branch=main)](https://github.com/wboayue/lapwing/actions/workflows/test.yaml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![crates.io](https://img.shields.io/crates/v/lapwing-sitl.svg)](https://crates.io/crates/lapwing-sitl)
[![Documentation](https://docs.rs/lapwing-sitl/badge.svg)](https://docs.rs/lapwing-sitl)
[![Coverage Status](https://coveralls.io/repos/github/wboayue/lapwing/badge.svg?branch=main)](https://coveralls.io/github/wboayue/lapwing?branch=main)

Simulator-independent software-in-the-loop harness for the Lapwing flight controller: commanders, the real-time runner, and per-tick CSV recording. Simulator backends are separate crates, starting with [`lapwing-sitl-realflight`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-sitl-realflight). Part of the [Lapwing](https://github.com/wboayue/lapwing) workspace; see the [project README](https://github.com/wboayue/lapwing#readme) for simulator setup and the runnable examples, and [architecture.md](https://github.com/wboayue/lapwing/blob/main/architecture.md) for design rationale.

## Components

The RealFlight examples (in the backend crate) wire the same six-component pipeline and are copy-paste starting points for your own setup. Let's walk through the components a `FlightLoop` needs: a **Commander**, **Vehicle**, **Guidance**, **Stabilizer**, **Mixer**, and **TelemetryPublisher**. The traits and data types come from the [`lapwing`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing) core crate; this crate provides the commanders and the real-time runner; telemetry goes over the link.

### Commander

Commanders produce each tick's `Command`: arm, the requested flight regime (copter or plane), and a `ControlInput` (attitude or rate sticks, a waypoint, a land, or offboard absolute attitudes and rates) for guidance. Commands may come from input devices, scripts, or external systems. Currently, commanders are available to support scripting, Spektrum transmitters (through the WS3000T dongle), and Extreme3D joysticks. You can support new input devices by implementing the Commander trait.

The following example demonstrates creating a commander for the Extreme3D joystick:

```rust
// Default: Attitude mode
let commander = Extreme3DCommander::new()
    .expect("Failed to initialize Extreme3D commander");

// Or specify mode explicitly for Rate mode
let commander = Extreme3DCommander::with_mode(Mode::Rate)
    .expect("Failed to initialize Extreme3D commander");
```

Use `new()` for Attitude mode (default) or `with_mode()` to start in Rate mode. Mode can also be switched at runtime via D-pad buttons.

`SpektrumCommander::new()` likewise returns a `Result`; it doesn't expose configuration options.

### Vehicle

Vehicles report state and actuate motors and control surfaces. Each simulator backend is its own crate that builds on the core and never depends on this crate (except for its examples); RealFlight's is [`lapwing-sitl-realflight`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-sitl-realflight), whose README shows how to configure it. To support another simulator, create a `lapwing-sitl-<simulator>` crate that implements `StateSource` (read state) and `Actuator` (send commands) for a type that talks to it; `Vehicle` is implemented automatically for any type with both. It has to meet the frame and timing contracts ([`docs/architecture/simulators.md`](https://github.com/wboayue/lapwing/blob/main/docs/architecture/simulators.md#simulator-backends)) and cover the core's conformance scenarios (`lapwing::conformance_tests!`, `testing` feature).

### Guidance, Stabilizer, and Mixer

Guidance (commands → attitude/rate setpoints, including waypoint navigation), the stabilizer (cascaded PID control), and the mixer (thrust/moments → motor and surface commands) live in the [`lapwing`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing) core crate so the same code can run on hardware. See its README for configuration; the RealFlight examples take all three from an airframe: `CopterGuidance`, `CopterStabilizer`, and `TableMixer::quad_x()` for QuadCopterX; `TailsitterGuidance`, `TailsitterStabilizer`, and `TableMixer::tailsitter_2p()` for the eXplora VTOL.

### TelemetryPublisher

TelemetryPublishers publish the system state to external systems. A SITL run sends it over the native link, as a board does, and [`lapwing-bridge`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-bridge) speaks MAVLink to the ground station. [`lapwing-link`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-link)'s `FcLink` wires the publisher with the param server in one call:

```rust
let (link_rx, link_tx) = UdpLink::bind(DEFAULT_FC_ADDR, DEFAULT_BRIDGE_ADDR)?.into_halves();
let mut fc_link = FcLink::<32, 16>::new();
// `telemetry` is the flight loop's publisher; `poller` serves params between ticks (`run_with`).
let (mut poller, telemetry) = fc_link.wire(link_rx, link_tx);
```

To read a flight afterward, fan the link out with a `CsvRecorder` (`recorder` module). It writes one row per tick: `wall_s`, the loop's fields (`elapsed_s`, the measured tick time; `failsafe`; the `sat_*` saturation flags; `dt_s`, the tick's `dt`: the nominal period, scaled under `run_on_sim_clock`; `crashed`, 1 from a crash check's disarm until the next arming; `landed`, guidance's ground reading, 1 or 0, NaN without one; and `lifting_off`, 1 on a setpoint the liftoff hold marks), then a `Columns` set: `CopterColumns` (flight mode, body rates, attitude, altitude, horizontal position and ground velocity, moments, thrust, the attitude and body-rate setpoints, the stick yaw, and the eight motor slots) or `TailsitterColumns` (adds the attitude in the tailsitter view, a refused regime, actuators, airspeed, and guidance's setpoint). `SimTimeColumns` wraps a set and appends `sim_time_s`, a simulator's own time from a closure, for one whose clock runs apart from `wall_s` (the RealFlight and X-Plane examples pass their vehicle's `sim_time`). Without a path it records nothing, and a failed write never stops the flight:

```rust
// `--record <csv>`; `None` records nothing.
let recorder = CsvRecorder::create(args.record.as_deref(), CopterColumns)?;
let telemetry = (telemetry, recorder);
```

To check an estimator against the truth, wrap the backend in core's `Sensed` and that in `estimation::RecordedSensed`; `vehicle.columns(CopterColumns)` then adds the true state, the estimate, the tilt error, and the estimator's health to the row.

The `diagnostics` module answers the link's diagnostics requests from the `run_with` hook, after the poller's `poll`: `diagnostics::serve` takes each request and replies, building a `HealthReport` only when one is asked for. `HostHealth::report` fills it from the runner's `RunStats` and period (one `FlightLoop` task row: ticks, target rate, the average rate since priming, `max_step`, steps longer than the period, and stalls resynced as slips), the state source's `SensorStats` report, the estimate's health, the arm blockers, and the link's counters, with `BUILD` as the firmware version. A crash report answers `None` and a reboot `Unsupported`:

```rust
let received = poller.received();
diagnostics::serve(&mut poller, || {
    let publisher = &flight_loop.telemetry().0;
    HostHealth {
        stats: *stats,
        period: runner.period(),
        sensors: flight_loop.vehicle().sensed().sensor_stats().report(),
        estimator: flight_loop.vehicle().sensed().health(),
        arm_blockers: flight_loop.commander().inner().arm_blockers(),
        link: LinkHealth::new(received, publisher.frames_sent(), publisher.send_errors()),
    }
    .report()
});
```

The `hil` module holds the host side of hardware in the loop: `hil::copter_params` gives the params that turn a board built on core's default copter guidance and stabilizer into the airframe the host simulates (each differing param, core's default beside the airframe's value), which a HIL host sets over the link before the first frame and records in `RunMeta::params`.

Wiring: [`copter-companion-realflight`](https://github.com/wboayue/lapwing/blob/main/crates/lapwing-sitl-realflight/examples/copter-companion-realflight.rs); `fc_diag` reads the answers through the bridge.

### Running the Loop

With all components configured, assemble a core `FlightLoop` and drive it with this crate's `RealTimeRunner`, stopping on a `ShutdownSignal`:

```rust
let mut flight_loop = FlightLoop::new(commander, vehicle, guidance, stabilizer, mixer, telemetry);

// Ctrl-C (SIGINT) or SIGTERM requests a graceful stop between ticks.
let shutdown = ShutdownSignal::install().expect("failed to install Ctrl-C handler");

// Prime the loop, then tick at 250 Hz until shutdown.
let runner = RealTimeRunner::new(250.0).expect("valid loop frequency");
let stats = runner.run(&mut flight_loop, &shutdown);
// `--record flight.csv` also gets `flight.summary.json`; `None` writes nothing.
runner.summary(&stats).write_beside(args.record.as_deref());
```

Before the first tick the runner logs `build <commit>` at `info` (`lapwing_sitl::BUILD`: the commit, plus `-dirty.` and a hash of any uncommitted changes to the crates, `Cargo.toml`, or `Cargo.lock`), so a run's log names what flew. `run` returns `RunStats` (ticks, elapsed, overruns, the ticks skipped by resyncing after a stall, the longest step and the steps longer than the period, and the host's slow stretches and time slow), and `RealTimeRunner::summary` turns them into a `RunSummary` to write beside the recording (see **Sidecars** below). `run_with` takes a closure called with `&mut FlightLoop` and the `RunStats` so far before each tick, for changes that must land between ticks (param writes from a link, config swaps) and for reacting to stalls (`skipped_ticks` growing). `run_on_sim_clock` also takes a closure reading the simulator's time from the loop before each tick (`None` when it has none, such as paused), and gives each tick the period times the simulator seconds per loop second over the last second (`runner::SimClock`), for a simulator that runs its physics on its own clock whatever pace the loop keeps (the RealFlight and X-Plane examples pass their vehicle's `sim_time_s`); `RunStats::loop_time` sums the `dt`s given. `TickRate` watches the rate the runner achieves over a sliding window of ticks and reports the host slow from when it falls under one share of nominal until it is back over a higher one: under `run_with` every tick gets the nominal `dt`, so a slow host slows every `dt`-based clock. The runner keeps a `TickRate::standard` (0.5 s, slow under 90% of nominal, keeping time again over 96%), logs each slow stretch at `info` (`host slow at …`, `host keeping time at …`) with the stretches' total at shutdown, and passes the verdict in `RunStats::host_slow` (the totals in `slow_stretches` and `slow_time`), for an autotune to wait out (`Autotune::set_host_slow`). `ShutdownSignal::new()` gives an unconnected flag you can `trigger()` yourself, e.g. in tests. To set params before takeoff from the command line, as the link would, parse `--param NAME=VALUE` arguments with `cli::parse_param` and pass each to the loop's `set_param`. Pacing and shutdown behaviour are described in [`docs/architecture/flight-loop.md`](https://github.com/wboayue/lapwing/blob/main/docs/architecture/flight-loop.md#real-time-loop-management).

### Sidecars

What a run reports as data sits beside its recording, in files named from the `--record` path with the extension swapped for the file's kind: `run-3.csv` gets `run-3.summary.json`, and a `*.csv` glob never matches one. The `sidecar` module holds the convention (`sidecar::path`, `sidecar::write_json`, `sidecar::rounded`):

- A `.json` sidecar is one compact JSON object, and a stream is JSON Lines (`.jsonl`).
- Keys are snake_case with unit suffixes (`elapsed_s`, `average_hz`), and a value that doesn't exist is `null`.
- Numbers are rounded to 3 decimals, except values to reproduce or paste back into code (param values, an autotune's gains): each is written as its `f32`, whose shortest form has no binary error (a 0.0017 gain stays 0.0017).
- Adding a key isn't breaking; renaming or removing one is.

No `--record` means no sidecar, and a failed write is logged, never fatal.

| Sidecar | Holds |
|---|---|
| `<stem>.summary.json` | `RunSummary`: `ticks`, `elapsed_s`, `nominal_hz`, `average_hz`, `overruns`, `skipped_ticks`, `slow_stretches`, `slow_s`, `loop_s` (the `dt`s summed) |
| `<stem>.meta.json` | `RunMeta` (`recorder` module): `build`, `example`, `args`, `airframe`, and `params`, each param set away from its default as `name`, `default`, `value` |
| `<stem>.autotune.jsonl` | `autotune::results::AutotuneLog`: one `AutotuneRecord` per autotune event, tagged by `event`: a `run` header (`source`, `build`), then `stage_started`, `step` and `fit` (each probe's response or fitted model, `stalled` when it runs again), `stalled`, `tried` (gains, `passed`, `steps`), `stage_done` (gains, `outcome`, `keep_reason`, `steps`, `baseline`), `lowered`, `unsettled`, `stage_failed` (`reason`), and `complete` (every loop's tuned gains) or `reverted`. A run without `complete` failed or was stopped. |

The RealFlight and X-Plane examples that take `--record` write the summary when the run stops, for example `{"ticks":45012,"elapsed_s":180.312,"nominal_hz":250.0,"average_hz":249.633,"overruns":2,"skipped_ticks":61,"slow_stretches":1,"slow_s":3.4,"loop_s":180.048}`.

They write the metadata before the first tick, so a killed run has it too, for example `{"build":"4c73e1c3ab","example":"quadplane-auto-realflight","args":["flights/cobra_legs.csv","--record","run-3.csv","--param","FWD_THR_GAIN=1.2"],"airframe":"titan_cobra","params":[{"name":"FWD_THR_GAIN","default":1.0,"value":1.2}]}`. `build` is `lapwing_sitl::BUILD`. A param's `default` is its value in the config the example built (the airframe's, after flags such as `--rate-p-scale`), before `--param`: take a `ParamSnapshot` of the flight loop, apply the params, and pass `snapshot.changes(&flight_loop)` to `RunMeta::with_params`. Params written later over the link aren't in it. `RunMeta::read_beside` (or the tools' `recording::run_meta`) reads it back.

An autotune flight (each backend's `copter-autotune-*` example) uses the `autotune` module. Its `ThenLand` commander hovers on a script until the autotune ends, then lands and disarms on touchdown. `ThenLand::at_hover_point` says when to start the autotune, and `is_inverted` when to stop the run (a tilt past 90° in the frame the stabilizer probes in, `Tunable::probe_frame`). `HostTiming::update` passes each tick's `RunStats` to the supervisor: a gap since the last tick past `HostTiming::FREEZE_GAP` (50 ms) as `note_stall`, and `host_slow` as `set_host_slow`, logging each change (`autotune waits`, `autotune goes on`). `log_event` logs each `AutotuneEvent` and, on completion, prints the tuned gains as an airframe snippet; `results::AutotuneLog` writes the same events beside the recording as `<stem>.autotune.jsonl` (**Sidecars**), each line flushed as written so a stopped run keeps its results. Every autotune example writes both. For example, a completed copter run ends in `{"event":"complete","tuned":[{"target":"RollRate","gains":{"p":…,"i":…,"d":…}},…]}`, which `jq -c '.tuned[]?' run.autotune.jsonl` lists.
