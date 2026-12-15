# lapwing-mavlink

[![Build](https://github.com/wboayue/lapwing/actions/workflows/test.yaml/badge.svg?branch=main)](https://github.com/wboayue/lapwing/actions/workflows/test.yaml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![crates.io](https://img.shields.io/crates/v/lapwing-mavlink.svg)](https://crates.io/crates/lapwing-mavlink)
[![Documentation](https://docs.rs/lapwing-mavlink/badge.svg)](https://docs.rs/lapwing-mavlink)
[![Coverage Status](https://coveralls.io/repos/github/wboayue/lapwing/badge.svg?branch=main)](https://coveralls.io/github/wboayue/lapwing?branch=main)

MAVLink message builders for a [Lapwing](https://github.com/wboayue/lapwing) flight controller: pure functions from core values to MAVLink payloads (the [`mavlink`](https://crates.io/crates/mavlink) crate, `common` dialect). No connection, clock, or scheduling. When and where to send is the caller's job.

The companion bridge ([`lapwing-bridge`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-bridge)) builds its messages here, so the encoding is tested without I/O.

## Builders

Each builder returns a payload (`*_DATA`) for the caller to wrap; vehicle identity is a parameter.

- `heartbeat(vehicle_type, armed, mode)`: `HEARTBEAT` for a generic autopilot of the given `MavType`. The arm state, and the core `ControlMode` as standard `base_mode` flags that ground stations name (QGC: "Manual,Stabilize" for attitude). The mapping table is in the rustdoc.

- `attitude`, `local_position_ned`: `ATTITUDE` (Euler angles, yaw wrapped to [-π, π]) and `LOCAL_POSITION_NED` (the core's north/east/up as NED).
- `global_position_int`, `home_position`: `GLOBAL_POSITION_INT` (relative altitude from home; `None` for a non-finite position) and `HOME_POSITION`, projected through a `FlatEarth` around a `GeodeticOrigin` (`DEFAULT_ORIGIN`, or your own; `FlatEarth::new` rejects an out-of-range one with `InvalidOrigin`).
- `altitude`: `ALTITUDE`, above the local origin, home, and sea level, with no horizontal position needed. Once QGC has seen one it ignores the altitudes in `GLOBAL_POSITION_INT`, so keep sending it.
- `vfr_hud(state, thrust)`: `VFR_HUD`, throttle from the normalized commanded thrust, airspeed from the state (ground speed without air data).
- `extended_sys_state(landed_state, vtol_state)`: `EXTENDED_SYS_STATE`; `vtol_state(FlightMode)` maps a VTOL's flown mode to its `MAV_VTOL_STATE` (as PX4 does).
- `saturation(flags, time_boot_ms)`: one `NAMED_VALUE_INT` (0/1) per core `Saturation` flag (`SAT_TILT`, `SAT_THR`, `SAT_ROLL`/`PITCH`/`YAW`, `SAT_MIXTHR`, `SAT_MIXMOM`; `SATURATION_FLAGS` of them), so QGC's MAVLink Inspector charts each flag on its own.

```rust
use lapwing::ControlMode;
use lapwing_mavlink::heartbeat;
use lapwing_mavlink::mavlink::common::MavType;

let data = heartbeat(MavType::MAV_TYPE_QUADROTOR, true, ControlMode::Attitude);
```

## Mission items

`mission::MissionItem` is one step of a ground station's mission plan, read from a `MISSION_ITEM_INT` (`MissionItem::from_mavlink`) and written back (`to_mavlink`): takeoff, waypoint, land, return to launch, change speed, VTOL takeoff and land, transition, and land start. Positions stay latitude and longitude, altitudes above home or sea level as their frame says; whoever flies the plan places them. An item it can't read is an `ItemError`, whose `result()` is the `MISSION_ACK` that rejects the upload. The command and param table is in the rustdoc.

## Landed state

Telemetry-only estimates, stateful but with no clock or I/O, so every caller derives them the same way:

- `LandDetector`: the landed state from the arm state and the flight controller's ground reading (`TelemetryRecord::landed`, at any height, so an armed landing above home reads on the ground), or without one the height above home (in the air above 0.5 m, landed again below 0.2 m); on the ground while disarmed, and landing while in the air in the flight controller's land mode.
- `GroundTracker`: the detector fed the height above the flight controller's home (core `lapwing::home::Home`, which the flight controller's `HomeTracker` keeps from the latest arming), reporting when either changes so `HOME_POSITION` and `EXTENDED_SYS_STATE` can go out at once.

`mavlink` is re-exported (`lapwing_mavlink::mavlink`) so callers name the same types the builders return.

## Features

- `testing`: `testing::MockConnection`, an in-memory `MavConnection` with scripted receives (then `WouldBlock`) and recorded sends, optionally failing. For `[dev-dependencies]` only.
