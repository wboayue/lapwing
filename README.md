# Lapwing

**A Rust autopilot for VTOL aircraft, split between a flight controller and a companion computer.**

[![Build](https://github.com/wboayue/lapwing/actions/workflows/test.yaml/badge.svg?branch=main)](https://github.com/wboayue/lapwing/actions/workflows/test.yaml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![Coverage Status](https://coveralls.io/repos/github/wboayue/lapwing/badge.svg?branch=main)](https://coveralls.io/github/wboayue/lapwing?branch=main)

- **Tested `no_std` core.** Closed-loop behavior (loops, guidance, failsafes, transitions) is
  tested on an in-repo simulator, and changes to flight-critical code are held to full branch
  coverage and mutation testing.
- **VTOL first.** Flies tailsitters and quadplanes through hover, transition, and plane flight,
  alongside multicopters.
- **Flight controller and companion.** The flight controller flies the vehicle and owns its
  safety; the companion computer sends it targets. A companion that goes
  quiet ends in a failsafe the flight controller chooses.
- **Runs unattended.** Autotune designs the control loops, and flights, telemetry, params, and
  analysis tools run from the command line with machine-readable output.

It flies in simulation today (RealFlight, X-Plane); real hardware is next.

[![Video: the eXplora tailsitter flies rolls and loops in RealFlight](https://i.ytimg.com/vi/7p90x5_TLRo/hqdefault.jpg)](https://youtu.be/7p90x5_TLRo)

*The eXplora tailsitter in RealFlight, with no pilot input: takeoff, transition, rolls, loops, and landing ([video](https://youtu.be/7p90x5_TLRo), [script](flights/explora_aerobatics.csv)).*

[![Video: the eXplora tailsitter flies a QGroundControl mission in RealFlight](https://i.ytimg.com/vi/UltAXRNpfnY/hqdefault.jpg)](https://youtu.be/UltAXRNpfnY)

*The eXplora flying a QGroundControl plan, here posted over HTTP with QGroundControl watching: takeoff, transition, a circuit, transition back, and landing ([video](https://youtu.be/UltAXRNpfnY), [plan](flights/explora_circuit.plan), [how to fly it](crates/lapwing-sitl-realflight/README.md#a-mission-on-the-explora)).*

## Overview

The flight controller stabilizes the vehicle and guides it to the targets it is given. Its safety today is link failsafes; arm checks and return to launch are planned. The [design principles](architecture.md#design-principles) set out the split; the [architecture](architecture.md) the rest.

Targets reach the flight controller from the companion. The bridge streams them from QGroundControl, and `link_pilot` from a script. The pilot's mission service flies a plan uploaded from QGroundControl or posted over HTTP by an agent with no ground station; replanning it from camera, lidar, and ADS-B data is planned. Both sides are developed in Software-in-the-Loop (SITL) simulation before hardware ([why Rust](https://wboayue.com/posts/flight-controller-why-rust/)).

## Status

The [ARK FPV firmware](firmware/ark-fpv) reads its IMU, barometer, magnetometer, and GNSS receiver into the estimator but drives no motors. Through [hardware in the loop](docs/architecture/simulators.md#hardware-in-the-loop) it has flown QuadCopterX in RealFlight, its own estimator on simulated readings. The [test models](#test-models) fly from:

| Aircraft | Simulator | Joystick | Waypoint script | QGroundControl (through the bridge) |
|---|---|---|---|---|
| QuadCopterX quadcopter | RealFlight | Yes, or a Spektrum transmitter | Yes | Yes, autotune and missions included |
| eXplora tailsitter | RealFlight | Hover, and stabilized plane flight with transitions both ways | Hover, or a mission with transitions, plane waypoint navigation, and aerobatics (doublets, rolls, loops) | Yes, missions and the transition button |
| Quail X4 quadcopter (the maiden-hover quad) | RealFlight | Not flown | Hover, step tests, figure-eights, and the hover autotune ([#956](https://github.com/wboayue/lapwing/issues/956), [#959](https://github.com/wboayue/lapwing/issues/959)) | Not flown |
| Titan Cobra quadplane | RealFlight | No | Hover, copter legs with forward thrust, and a plane lap with transitions both ways | No |
| Alia 250 eVTOL | X-Plane 12 | Hover | Transitions and plane legs | Hover |

**Planned:**

- A QGroundControl mission flown in X-Plane ([mission-demo](https://github.com/wboayue/lapwing/milestone/7)).
- The first board flying a physical quad: a tethered hover ([maiden-hover](https://github.com/wboayue/lapwing/milestone/11)), then one with no sticks ([autonomous-hover](https://github.com/wboayue/lapwing/milestone/12)) and GNSS waypoint legs ([quail-waypoint](https://github.com/wboayue/lapwing/milestone/3)).
- For autonomy on the flight controller: a flight envelope, arm checks, and return to launch ([#657](https://github.com/wboayue/lapwing/issues/657), [#136](https://github.com/wboayue/lapwing/issues/136), [#468](https://github.com/wboayue/lapwing/issues/468)).
- For perception on the companion: measurements and timestamps ([#656](https://github.com/wboayue/lapwing/issues/656), [#655](https://github.com/wboayue/lapwing/issues/655)).

## How It Fits Together

A simulator example (RealFlight or X-Plane) is the flight controller: it runs `FlightLoop` against the simulator and serves telemetry, params, and link commands to a companion. On the companion, the pilot (`lapwing-pilot`) owns that native link and hosts services on it: the bridge turns it into MAVLink for a ground station, and the mission service keeps the plan, from the ground station or an agent, and streams its targets over it.

```mermaid
flowchart LR
    pilot["Joystick, transmitter,<br/>or waypoint CSV"] --> loop
    rf["RealFlight"] <-->|"RealFlight Link:<br/>state ⇄ channels"| loop
    subgraph fc ["Flight controller (a RealFlight example)"]
        loop["FlightLoop at 250 Hz<br/>commander → guidance →<br/>stabilizer → mixer"]
        fclink["FcLink<br/>telemetry, params,<br/>link commands"]
        loop <--> fclink
    end
    subgraph companion ["Companion computer: lapwing-pilot"]
        hub["Hub<br/>owns the link,<br/>one active source"]
        bridge["Bridge service<br/>MAVLink translation"]
        mission["Mission service<br/>sequencing<br/>(replanning planned)"]
        hub <--> bridge
        hub <--> mission
    end
    fclink <-->|"native link<br/>UDP"| hub
    bridge -->|"plans, start, pause<br/>from QGC"| mission
    bridge <-->|"MAVLink v2<br/>UDP 14550"| gcs["QGroundControl<br/>or offboard app"]
    agent["Agent"] -->|"HTTP: .plan, start,<br/>status, events"| mission
```

`link_pilot` can take the pilot's place for scripted link flights. On a board, sensor and ESC drivers take RealFlight's place, and the link runs over USB (built and bench-checked on the ARK FPV, [#155](https://github.com/wboayue/lapwing/issues/155)) or a UART (planned).

## Crates

The repository is a Cargo workspace. Lapwing was named Stable Flight through 0.4: those
releases are on crates.io as `stable-flight` and `stable-flight-*`.

| Crate | Purpose |
|---|---|
| [`lapwing`](crates/lapwing) | Flight-control core: pipeline traits, guidance and cascaded-PID stabilizers for copters, planes, tailsitters, and quadplanes, mixers, and `FlightLoop` (one control tick). `no_std`, with no simulator or I/O dependencies |
| [`lapwing-link`](crates/lapwing-link) | Wire protocol between the flight controller and a companion computer: `Uplink`/`Downlink` messages, versioned COBS frames, and the byte-level `Link` trait. `no_std` |
| [`lapwing-mavlink`](crates/lapwing-mavlink) | MAVLink message builders for the bridge: pure functions from core values to MAVLink payloads |
| [`lapwing-pilot`](crates/lapwing-pilot) | The companion computer's program: owns the flight controller's link, hosts services on it (the MAVLink bridge and the mission service; planners planned), one commanding at a time; for agents, `GET /status`, `GET /events`, `--json` events, and missions from a QGC plan file (`POST /mission`) |
| [`lapwing-bridge`](crates/lapwing-bridge) | The pilot's ground-station service, a library translating the native link to MAVLink for ground stations (QGC): params, state, arming, joystick and offboard setpoints, land, copter autotune, VTOL state and transitions |
| [`lapwing-sitl`](crates/lapwing-sitl) | Simulator-independent software-in-the-loop harness: commanders, the real-time `RealTimeRunner` + `ShutdownSignal`, and the per-tick `CsvRecorder` |
| [`lapwing-sitl-realflight`](crates/lapwing-sitl-realflight) | RealFlight backend: `RealFlightVehicle`, tuned `airframes`, and the RealFlight examples |
| [`lapwing-sitl-xplane`](crates/lapwing-sitl-xplane) | X-Plane backend: `XPlaneVehicle` over UDP datarefs, frame conversion, local-origin tracking, raw state captures, the tuned Alia 250, and the X-Plane examples |
| [`lapwing-drivers`](crates/lapwing-drivers) | Sensor drivers (unpublished) over `embedded-hal`: the IIM-42653 IMU, BMP3xx barometer, LIS2MDL magnetometer, and u-blox M10 GNSS receiver; mounting into the body frame, IMU averaging, pressure altitude, mag calibration. `no_std` |
| [`lapwing-sim`](crates/lapwing-sim) | Deterministic rigid-body multirotor, airplane, tailsitter, and quadplane simulator (unpublished) for closed-loop tests in `cargo test` and CI. `no_std` |
| [`lapwing-tools`](crates/lapwing-tools) | Developer binaries (unpublished): `plot_flight`, `generate_figure_eight`, `link_pilot`, `fc_diag` (the flight controller's diagnostics through the bridge), `check_frames`, `log_to_csv` (a flight log to a recorder CSV), `initial_gains` (an X quad's first gains from its bench measurements), and the flight-check tools `watch_run`, `lap_stats`, `flip_stats`, `estimator_stats`, and `thrust_curve` (a RealFlight model's thrust against motor command) |

Board firmware lives outside the workspace, one nested workspace per board:

| Board | Firmware | Status |
|---|---|---|
| [ARK FPV](https://arkelectron.com/product/ark-fpv/) (STM32H743) | [`firmware/ark-fpv`](firmware/ark-fpv) | Stub, does not fly: runs `FlightLoop` at 250 Hz on RTIC 2 on the estimator fed by its IMU, barometer, magnetometer, and GNSS; drives no motors; the companion link runs over USB ([#155](https://github.com/wboayue/lapwing/issues/155)); keeps changed params across a power cycle ([#148](https://github.com/wboayue/lapwing/issues/148)); logs each arming to its microSD card ([#408](https://github.com/wboayue/lapwing/issues/408)); runs the copter autotune when the link starts it ([#306](https://github.com/wboayue/lapwing/issues/306)) |

## Supported Simulators

Each simulator backend is its own crate, so a backend's dependencies never reach the others.

| Simulator | Crate | Status |
|---|---|---|
| [RealFlight](https://www.realflight.com) | [`lapwing-sitl-realflight`](crates/lapwing-sitl-realflight) | Flies QuadCopterX, Quail X4, the eXplora, and the Titan Cobra ([status](#status)) |
| [X-Plane 12](https://www.x-plane.com) | [`lapwing-sitl-xplane`](crates/lapwing-sitl-xplane) | Flies the Alia 250, its QGC map matching X-Plane's ([status](#status)) |

For `cargo test` and CI, [`lapwing-sim`](crates/lapwing-sim) flies the pipeline closed loop on deterministic in-repo multirotor, airplane, tailsitter, and quadplane models: no realism, no setup, the same flight every run.

Other simulators (Gazebo, JSBSim) can be added as `lapwing-sitl-<simulator>` crates; [simulators](docs/architecture/simulators.md) gives why RealFlight and X-Plane were chosen.

## Test Models

* [QuadCopterX](https://github.com/ArduPilot/SITL_Models/tree/master/RealFlight/Released_Models/Multicopters/QuadCopterX): the reference quadcopter; the copter gains are tuned on it.
* [Quail X4](https://github.com/wboayue/quail-x4-model): the printed 500 mm quad of the maiden hover, its RealFlight model built from its CAD ([`exports/rfx/quail_x4.RFX`](https://github.com/wboayue/quail-x4-model/tree/main/exports/rfx)).
* [eXplora VTOL](https://github.com/robustini/eXploraVTOL/tree/main/simulation): a tailsitter that tests copter-to-plane transitions. Its tuning: [tailsitter tuning guide](docs/tuning/tailsitter.md).
* [Titan Cobra VTOL](https://github.com/ArduPilot/SITL_Models/tree/master/RealFlight/Released_Models/QuadPlanes/Titan_Cobra_VTOL): a lift+cruise quadplane (four lift rotors, a pusher, an A-tail); on copter legs the pusher takes the nose-down pitch. Its tuning: [quadplane tuning guide](docs/tuning/quadplane.md).
* BETA Technologies Alia 250 (X-Plane 12's stock model): a full-size lift+cruise eVTOL, 2,857 kg at X-Plane's default load; its scripted lap flies plane legs offshore. Its tuning: [quadplane tuning guide](docs/tuning/quadplane.md).

ArduPilot's [SITL_Models](https://github.com/ArduPilot/SITL_Models/tree/master/RealFlight/Released_Models) repository has more RealFlight models.

## Prerequisites

* **Rust**: 1.89 or newer; install with [rustup](https://rustup.rs/).
* **RealFlight Simulator**: developed on RealFlight Evolution. RealFlight runs natively on Windows, and on macOS under virtualization software like Parallels. After installing it, enable RealFlight Link as described in the [`lapwing-sitl-realflight` README](crates/lapwing-sitl-realflight/README.md#setup).
* **X-Plane 12** (for the Alia 250): setup in the [`lapwing-sitl-xplane` README](crates/lapwing-sitl-xplane/README.md#setup).

## Getting Started

Runnable entrypoints are the crate examples (`crates/*/examples/`); run them from the repository root. Pick one that matches the input you want:

| Flight | Pilot | Run |
|---|---|---|
| Quadcopter, from a companion | QGC through the bridge, or `link_pilot` | `just fly-companion` + `just pilot` (or `just link-pilot`) |
| Quadcopter, scripted | Waypoint CSV | `just fly-auto` |
| Quadcopter autotune | None: tunes, prints gains, lands; or QGC: [guide](docs/tuning/copter-autotune-qgc.md) | `just fly-autotune`; `just fly-companion` + `just pilot` |
| Quadcopter, manual | Joystick or Spektrum transmitter | `just fly-manual` |
| Tailsitter, from a companion | QGC through the bridge (transition button) | `just fly-tailsitter-companion` + `just pilot --vehicle-type tailsitter` |
| Tailsitter, scripted | Waypoint CSV: hover, or a transition mission | `just fly-tailsitter-auto` |
| Tailsitter, manual | Joystick (D-pad picks copter or plane) | `just fly-tailsitter` |
| Quadplane (Titan Cobra), scripted | Waypoint CSV | `just fly-quadplane-auto` |
| Plane-side autotune (eXplora, Titan Cobra) | None: tunes in plane flight at 100 m, flies home, lands | `just fly-plane-autotune` |
| Alia 250 (X-Plane), manual | Joystick | `just fly-xplane` |
| Alia 250, scripted | Waypoint CSV: a transition lap | `just fly-xplane-auto` |
| Alia 250, from a companion | QGC through the bridge, or `link_pilot` | `just fly-xplane-companion` + `just pilot --origin <logged origin>` |
| Alia 250 autotune | None: hover or plane side | `just fly-xplane-autotune`; `just fly-xplane-plane-autotune` |

Scripts and joysticks fly the flight controller directly, for development and tests; missions come from the companion.

Every flight serves telemetry and params over the link, so `just pilot` + QGC can watch any of them. The tailsitter, quadplane, and autotune commands are in the [`lapwing-sitl-realflight` README](crates/lapwing-sitl-realflight/README.md#examples), the Alia's in the [`lapwing-sitl-xplane` README](crates/lapwing-sitl-xplane/README.md#examples); the commands behind the copter recipes:

```bash
# The pilot, with its MAVLink bridge: the examples send params and telemetry over the native
# link, and it speaks MAVLink to QGC (UDP 14550). Start it once; it keeps running across
# flights. Or: just pilot
cargo run -p lapwing-pilot

# Joystick (Logitech Extreme 3D) controlling a quadcopter in RealFlight
# (RealFlight host defaults to 10.211.55.3:8080; override with --host; --commander spektrum
# for a Spektrum transmitter through the WS3000T dongle). Or: just fly-manual
cargo run -p lapwing-sitl-realflight --example copter-manual-realflight

# Scripted figure-eight in RealFlight (script path is the first arg, --host to override host). Or: just fly-auto
cargo run -p lapwing-sitl-realflight --example copter-auto-realflight

# Flown from the native link, holding when it goes quiet; link_pilot plays the companion instead
# of the bridge. Or: just fly-companion, then just link-pilot
cargo run -p lapwing-sitl-realflight --example copter-companion-realflight
cargo run --bin link_pilot

# Joystick smoke test (no simulator required)
cargo run --example extreme_3d_commander
# Spektrum transmitter (WS3000T dongle) check: raw dongle values next to the command
cargo run --example spektrum_commander

# Regenerate flights/figure_eight.csv, centered on the start (flags like --half-width resize the path)
cargo run --bin generate_figure_eight
```

Scripted flights are CSV waypoint files under `flights/` (`x,y,altitude,cruise_speed`,
in meters and m/s, then optional `regime`, `heading`, and `hold_s`); `ScriptCommander::new(path)`
loads and loops them. [`flights/README.md`](flights/README.md) says which script checks which kind of change.

To inspect a scripted path without flying it, render it with `plot_flight`: `cargo run --bin plot_flight -- flights/figure_eight.csv figure_eight.svg`. The [`lapwing-tools` README](crates/lapwing-tools/README.md) covers it and the other developer tools.

Each example wires the same six-component pipeline. The [`lapwing` README](crates/lapwing/README.md) covers the pipeline, guidance, stabilizers, and mixers; the [`lapwing-sitl` README](crates/lapwing-sitl/README.md) covers the commanders and real-time runner; the [`lapwing-sitl-realflight` README](crates/lapwing-sitl-realflight/README.md) covers the RealFlight vehicle and airframes.

## Getting Involved

Ask questions and share ideas or flights in [Discussions](https://github.com/wboayue/lapwing/discussions), [open an issue](https://github.com/wboayue/lapwing/issues) for a bug or planned work, or submit a pull request. See [CONTRIBUTING.md](CONTRIBUTING.md) for how to send a change and [SECURITY.md](SECURITY.md) to report a vulnerability.
