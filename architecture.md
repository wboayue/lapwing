## Architecture

Design principles, crate boundaries, and a summary of each subsystem. Each subsystem's design,
rationale, and rejected alternatives are in [`docs/architecture/`](docs/architecture/), linked
from its summary below. The [project README](README.md) is the project overview; trait contracts
are in core rustdoc.

## Design Principles

Lapwing is an autonomous flight stack for VTOL aircraft, split across two computers: a
`no_std` flight controller that keeps the vehicle flying, and a companion computer that decides
where it goes. The [link](docs/architecture/link.md#link) between them is the boundary.

* **The flight controller** owns everything that closes a loop at tick rate or that the vehicle
  needs with the companion gone: state estimation, stabilization and mixing, guidance to the
  targets it is given (hover, waypoint, land, transition, loiter), the arm gate and its checks
  ([#136](https://github.com/wboayue/lapwing/issues/136), planned), failsafes, home (the
  takeoff point, sent on the link heartbeat for the bridge to mirror), return to launch
  ([#468](https://github.com/wboayue/lapwing/issues/468), planned), and params. Guidance
  flies a [target horizon](docs/architecture/link.md#target-horizon) of the current target and
  the next, turning onto the next leg before a waypoint, never a whole mission.
* **The companion** owns everything above that horizon: mission storage, sequencing, and
  replanning (the pilot's mission service flies a QGC plan; replanning planned; after a link loss
  it resumes only on a new start), and the
  ground station protocol (the bridge translates MAVLink and never decides). Later, perception
  too: camera, lidar, and ADS-B processed on the companion, which replans the mission and
  streams new targets.
* **The link carries** commands, target horizons, and companion measurements up, and
  timestamped state, telemetry, and status down; raw sensor data never crosses it. Measurements (visual odometry, height above
  ground) enter the flight controller's estimator as one more gated sensor
  ([#656](https://github.com/wboayue/lapwing/issues/656), planned); attitude and rates
  stay onboard. Perception pairs its frames with state through flight-controller timestamps
  and a timesync exchange ([#655](https://github.com/wboayue/lapwing/issues/655),
  planned), while freshness and failsafe timing stay on the flight controller's own `dt`.
* **The flight controller doesn't rely on the companion to stay safe.** A
  quiet companion ends in a failsafe the flight controller chooses
  ([Link Failsafe](docs/architecture/link.md#link-failsafe)). A misbehaving one stays inside a flight envelope the flight
  controller enforces on every command, whoever sends it: geofence, altitude, and distance
  limits ([#657](https://github.com/wboayue/lapwing/issues/657), planned), and arming
  will pass the flight controller's own checks. Avoiding traffic and obstacles is the companion's
  job; the envelope is the backstop.

Where new work goes: on the flight controller only if it runs at tick rate or the vehicle needs
it with the companion gone; otherwise on the companion. Core's `WaypointFollower` and sitl's
`ScriptCommander` sequence whole routes on the flight controller as test and SITL tools; real
missions come from the companion.

Missions stay off the flight controller. If it held the mission, every replan would be a
re-upload, and after the companion went quiet it would fly on with a plan nobody can correct. The failsafe flies instead: a hold, then a land if the link stays lost, or in plane a loiter
then return to launch ([#468](https://github.com/wboayue/lapwing/issues/468)).

**Autonomous first.** An operator flies a whole mission, from arming through takeoff,
transitions, legs, and landing to disarming, with no input from an RC transmitter: from a ground
station (a QGC plan and its start) or from an agent (the pilot's HTTP routes). Every phase a
mission needs is a mission item or a link command, and the flight controller flies it on its
own; it disarms on touchdown. A failsafe ends in a hold or a landing the flight controller
chooses (in plane flight, a loiter then return to launch:
[#468](https://github.com/wboayue/lapwing/issues/468), planned), never in one that waits for
sticks; only a flight armed on sticks waits for its pilot's sticks to leave the hold once the
link is back (`AwaitingSticks`, [Link Failsafe](docs/architecture/link.md#link-failsafe)), since
that flight was manual. Sticks are an override and a development tool: a deliberate stick input
takes control back from a mission ([pilot](docs/architecture/pilot.md#pilot)), but no mission
needs one to finish. A feature that flies only from sticks is unfinished until its autonomous
path lands, and its docs say so and link the issue; the manual modes (FBWA, acro), which exist
to be flown from sticks, are the exception.

**Pay for autotune only while tuning.** Autotune is in every build, but the components it tunes
hold none of its memory: whoever wires autotune lends the flight loop one probe buffer, which a
probe holds only while it runs. A vehicle that never tunes reserves nothing for it, and no tick
pays for it ([probe buffer](docs/architecture/autotune.md#autotune)).

Agents tune and analyze the stack: unattended on the in-repo simulator, and on RealFlight and
X-Plane once a person has confirmed the loaded model and given the go. Its interfaces serve a
program as well as a person:

* **Runs start and stop from the command line:** waypoint scripts (`flights/*.csv`), SIGTERM to
  end a run cleanly, and `watch_run` to stop one on a limit. Scripted runs fly without a pilot
  at the sticks.
* **Telemetry carries the loop's decisions:** `TelemetryRecord` holds the mode, failsafe state,
  saturation, and arm gate each tick, so a run is judged from its telemetry rather than inferred
  from its motion. The recorder CSV keeps them, with each tick's measured time.
* **Tunables are params with declared ranges** (`ParamTable`, `ParamMetadata`): set by name over
  the link, or as config fields in code, both validated on entry, so a tuner stays inside the
  validated envelope.
* **Results are meant to be data:** a run's outcome, health, provenance, and analysis readable
  by a program, with stable names and units. Today the recorder CSV has named columns,
  `watch_run` reports how a run ended as an exit status and JSON, the run summary, the run's
  provenance (build, example, arguments, airframe, changed params), and an autotune's results
  sit beside the recording as JSON (sitl's sidecars), and `lap_stats`, `flip_stats`, and
  `estimator_stats` print CSV or JSON (`--format`).
* **The in-repo simulator is deterministic,** so a sim experiment reruns to the same numbers.
* **Automated tests are the proof;** simulator flights and the board confirm
  ([verification](#verification)).

## Crate Boundaries

The repository is a Cargo workspace. Dependencies point one way:

```mermaid
flowchart TB
    tools["lapwing-tools<br/>(unpublished)"] --> sitl & realflight & xplane & link
    sitl["lapwing-sitl"] --> core
    realflight["lapwing-sitl-realflight"] --> core
    realflight -. dev .-> sitl & link
    xplane["lapwing-sitl-xplane"] --> core
    xplane -. dev .-> sitl
    pilot["lapwing-pilot"] --> bridge & link
    bridge["lapwing-bridge"] --> link & mavlink & core
    link["lapwing-link<br/>no_std"] --> core
    mavlink["lapwing-mavlink"] --> core
    sim["lapwing-sim<br/>no_std (unpublished)"] --> core
    firmware["firmware/ark-fpv<br/>(own workspace)"] --> core
    core["lapwing<br/>no_std"]
```

Solid arrows are dependencies, dashed ones dev-dependencies (examples and tests).

* **`lapwing`**: the flight-control core: pipeline traits, the data passed between them
  (`Command`/`ControlInput`, `Setpoint`, `VehicleState`, `ControlOutput`, `ActuatorCommand`,
  `TelemetryRecord`), guidance, stabilizers and their PID `controllers`, mixers, and
  `FlightLoop`. No simulator, I/O, clock, or thread dependencies, and `no_std`, so it runs on
  hardware.
* **`lapwing-link`**: the flight controller ⇄ companion wire protocol ([Link](docs/architecture/link.md#link)).
  `no_std`; depends only on the core (`serde` feature).
* **`lapwing-mavlink`**: pure functions from core values to `mavlink` payloads, plus the
  telemetry-only estimates they need (landed state, geodetic projection). Depends only on
  the core and `mavlink`, so the bridge's encoding is testable without I/O and reusable by an
  onboard MAVLink option ([#156](https://github.com/wboayue/lapwing/issues/156)).
* **`lapwing-pilot`**: the companion's one program: owns the native link and hosts
  services on it, the bridge among them, one commanding at a time
  ([pilot](docs/architecture/pilot.md#pilot)). Never depends on the sitl harness, so it runs
  the same against SITL and a board. Planned: a framework that operators compose their own
  pilots from, with or without the bridge, `just pilot` one composition
  ([#868](https://github.com/wboayue/lapwing/issues/868)).
* **`lapwing-bridge`**: the library that translates the native link to MAVLink, the
  pilot's ground-station service.
* **`lapwing-sitl`**: the simulator-independent harness: joystick and scripted
  commanders, `RealTimeRunner`, and `ShutdownSignal`.
* **`lapwing-sitl-realflight`**, **`lapwing-sitl-xplane`**: the RealFlight and
  X-Plane backends ([Simulator Backends](docs/architecture/simulators.md#simulator-backends)).
* **`lapwing-sim`**: the in-repo simulator for closed-loop tests ([In-Repo
  Simulator](docs/architecture/simulators.md#in-repo-simulator)). `no_std`; depends only on the core.
* **`lapwing-tools`**: unpublished developer binaries, so library consumers never compile
  their dependencies.
* **`firmware/`**: excluded from the workspace; each board is its own nested workspace. RTIC 2
  schedules, `embassy-stm32` drives the hardware: [board
  runtime](docs/architecture/flight-loop.md#board-runtime).

## Flight Loop and Runners

`FlightLoop` (core) owns the six components and runs one tick per `step(dt)`, with no notion of
time; a runner (`RealTimeRunner` in sitl, a lockstep simulator, a hardware timer) decides when
ticks happen. Details: [`flight-loop.md`](docs/architecture/flight-loop.md).

## Core Components

The pipeline's stages: commander, vehicle (`StateSource + Actuator`; on hardware the state source
is `Sensors` fused by an `Estimator`; in simulation `Sensed` can stand in for both), guidance (the outer loops,
and owner of the flight mode; a plane's altitude and airspeed are one total energy loop), the
copter wind estimate, stabilizer (the inner loops), mixer (thrust and moments to motor and servo
slots), telemetry publisher, and `View`, which runs any guidance or stabilizer in a rotated body
frame (how a tailsitter hovers). Details:
[`flight-loop.md#core-components`](docs/architecture/flight-loop.md#core-components).

## Flight Stabilization Loop

The reference for tick order: the commander sees the previous tick's state, guidance and the
stabilizer this tick's; `Command::arm` gates the motors, and each disarmed → armed edge re-primes
guidance and the stabilizer; telemetry is published after `actuate`. It also holds the copter
rate path's gyro filters. Details:
[`flight-loop.md#flight-stabilization-loop`](docs/architecture/flight-loop.md#flight-stabilization-loop).

## Real-Time Loop Management

`RealTimeRunner` paces ticks at a fixed rate, catches up when up to 100 ms behind, and resyncs
after a longer stall, which slows `dt`-based clocks. On a simulator with its own clock
(RealFlight, X-Plane), each tick's `dt` follows that clock instead, measured over the last
second. Details:
[`flight-loop.md#real-time-loop-management`](docs/architecture/flight-loop.md#real-time-loop-management);
on a board, [`#board-runtime`](docs/architecture/flight-loop.md#board-runtime).

## Input Policy (no panics in the tick)

Nothing that runs every tick panics on its inputs. Guidance, stabilizers, controllers, and
mixers:

* **Saturate** out-of-range normalized commands (roll/pitch/yaw and moments to [-1, 1],
  throttle and thrust to [0, 1]) and physical targets to their configured limit (attitude
  setpoint angles to the stabilizer's `max_angles_rad`). A controller that produces a normalized
  command saturates its output; one that consumes it saturates its input too.
* Give an **unsupported `ControlInput` or `Setpoint` variant** (both `#[non_exhaustive]`) neutral
  output: a guidance returns a level setpoint at the current heading with zero thrust, a
  stabilizer zero thrust and moments.
* Treat a **NaN command as neutral** (level, hold zero rate, no thrust).
* Return **neutral output on a non-finite error** (NaN/∞ setpoint or estimate), without letting
  it into integral or derivative state; the first finite tick afterwards has no derivative kick,
  and neither does the first tick after construction (altitude takes D from measured velocity, so
  it never kicks). Neutral is zero tilt/rate/moment, except altitude, whose neutral is hover
  thrust. The body-rate loop applies this per axis, so a bad gyro axis doesn't take damping off
  the others.
* **Wrap angles** to [-π, π) instead of range-checking them.

Only construction-time config validation and a positive, finite `dt` (guaranteed by the runners)
are asserted. The helpers live in the core's crate-private `math` module.

These are last-resort behaviors that keep the loop alive, not a failsafe. A NaN thrust reaching
the mixer becomes 0, which cuts the motors; holding the last thrust could fly away instead, and
the stateless mixer can't choose better. Real failsafes act upstream: the
[estimator failsafe](docs/architecture/flight-loop.md#estimator-failsafe) arms only on a trusted
estimate, lands a waypoint that loses its position, and descends a flight that loses its height;
the [crash check](docs/architecture/flight-loop.md#crash-check) disarms a copter left upside down,
and the [liftoff guard](docs/architecture/flight-loop.md#liftoff-guard) one that tips as it lifts off.

## Config Ownership

Controllers hold only state; each composite owns one validated config, written only through
`Configurable::set_config` between ticks. The detail covers integrals across a retune (bumpless
`i`), the lateral loop's anti-windup and drag feedforward, and why tuning probes are runtime
state: [`config.md`](docs/architecture/config.md).

### Params

`lapwing::params` is a flat name → `f32` view over the same configs, named to fit
MAVLink's `param_id`, in degrees at the edge, indexed, and validated through `set_config`. A
board keeps the params changed from its defaults, by name, in an A/B pair of flash sectors,
saved on the companion's request: the bridge saves after a ground station's writes go quiet.
How the board sits in the airframe is one (`SENS_BOARD_ROT`), read at boot and applied to the
readings after each sensor's calibration
([`config.md#board-rotation`](docs/architecture/config.md#board-rotation)); the
magnetometer's calibration is nine more (`MAG_`), applied live in the board's axes
([`config.md#magnetometer-calibration`](docs/architecture/config.md#magnetometer-calibration)).
Details: [`config.md#params`](docs/architecture/config.md#params).

## Flight Regimes

A VTOL flies a copter and a plane regime. The commander requests a regime as a level every tick;
guidance alone owns the flown `FlightMode`. A tailsitter flips between its controllers through a
tilt ramp (`Transition`); a quadplane blends its lift rotors and wing through a lift share
(`LiftTransition`). The detail also covers the fallback (quadchute) and forward thrust in copter
flight: [`flight-regimes.md`](docs/architecture/flight-regimes.md).

## Link

`lapwing-link` carries the core types in postcard, in COBS frames with a version byte and
a CRC, fixed-size and transport-agnostic (UDP to SITL, a serial port to a board). On the companion, one program, the
pilot, owns the link (it has one peer) and hosts services on it in one process, as MAVSDK's
`mavsdk_server` hosts its plugins; one service at a time, the active source, sends control. The
bridge, one such service, translates to MAVLink and never decides. A companion asks for a health report, the crash report, or a reboot; core
computes the sensor rows and arm blockers, the link's report adds what the host owns (task,
bus, and link counters). The bridge serves the requests as HTTP routes, which `fc_diag` reads.
A route crosses the link one target at a time, each with the target after it (the target
horizon): plane guidance turns onto the next leg early, and holds the last target in a loiter
when the horizon runs out. Details: [`link.md`](docs/architecture/link.md); the pilot:
[`pilot.md`](docs/architecture/pilot.md).

## Link Failsafe

`FailsafeCommander` flies a fallback (a hold) when the link goes stale, sooner for a body-rate
stream, which keeps turning the vehicle until then, lands it if the link stays lost
(`FS_LAND_AFTER`), disarms a copter already at rest on the ground (`FS_GND_DISARM`; a winged vehicle
stays armed there), and hands back only after the link has been fresh for a while; the fallback never arms the vehicle, and after a hold a stick
takes over only once it moves. A hold that takes over an overturned copter rights it on the
copter loops: the attitude loop turns faster past a large tilt and tilt error. Details:
[`link.md#link-failsafe`](docs/architecture/link.md#link-failsafe).

## Simulator Backends

One crate per simulator, so its dependencies reach nothing else. Each meets the frame and timing
contracts and the conformance scenarios, and owns its airframes and mapping types. Details:
[`simulators.md`](docs/architecture/simulators.md).

### X-Plane

X-Plane runs free in real time, so `XPlaneVehicle` runs under `RealTimeRunner`, keeps position
relative to where the aircraft started (`LocalOrigin`), and writes once per received frame.
Details: [`simulators.md#x-plane`](docs/architecture/simulators.md#x-plane).

### In-Repo Simulator

`lapwing-sim` is the plant for closed-loop tests in `cargo test`: deterministic, lockstep
copter, plane, tailsitter, and quadplane models whose geometry comes from the mixer, held to spec
bands across swept perturbations. Details:
[`simulators.md#in-repo-simulator`](docs/architecture/simulators.md#in-repo-simulator).

### Hardware in the Loop

The board's firmware flies a simulated vehicle over the link: the host sends each tick's sensor
readings, the board steps once per frame and answers with its actuator commands. Details:
[`simulators.md#hardware-in-the-loop`](docs/architecture/simulators.md#hardware-in-the-loop).

## Verification

Three tiers: automated tests on the deterministic sim prove core flight logic in CI; a
scripted RealFlight suite per airframe confirms it on a richer plant; a board suite checks the
board, its sensors, and its outputs. The sim is kept deterministic, tested, and extended from
measured evidence, with its gaps listed. Details:
[`verification.md`](docs/architecture/verification.md).

## Autotune

PID autotune tunes a fresh airframe from a bad or unflyable start without a pilot nursing it.
Probes excite and measure one loop inside the tick; between ticks a supervisor runs each stage's
procedure within a flight envelope. The SITL examples and the ARK FPV firmware run it, started
over the link; on the board a fit or a design too long for one tick runs a slice a tick.

* [`autotune.md`](docs/architecture/autotune.md): probes, sides, the executor, the gain search,
  stage order, the envelope, robustness, and a copter's initial gains from the bench.
* [`autotune-design-search.md`](docs/architecture/autotune-design-search.md): the copter
  default, which fits each rate axis, designs its gains, then searches each loop from the design.
* [`autotune-plane.md`](docs/architecture/autotune-plane.md): the plane side, which fits a wing
  model in flight, designs on it, and checks on attitude steps.
