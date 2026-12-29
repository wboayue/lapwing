# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

## [0.6.0] - 2026-12-29

### Changed

- Builds on `lapwing` 0.6.0; no changes of its own.

## [0.5.0] - 2026-12-15

### Changed

- **Breaking:** renamed from `stable-flight-mavlink` to `lapwing-mavlink`.
  The library is now `lapwing_mavlink` (was `stable_flight_mavlink`):
  update the dependency and its `use` paths.
  Earlier versions stay on crates.io as `stable-flight-mavlink`.

## [0.4.0] - 2026-12-15

### Added

- `mission` (#350): `MissionItem`, a mission plan's step (takeoff, waypoint, land, return to
  launch, change speed, VTOL takeoff and land, transition, land start), read from and written
  to `MISSION_ITEM_INT`; `ItemError` names why an item can't be read and the `MISSION_ACK`
  result that says so.
- `FlatEarth::local_m` and `FlatEarth::local_up_m` (#350): a global point and an altitude above
  sea level in the local frame, the inverse of `global_position` and `altitude_amsl_m`.
- `FlatEarth::project` is public (#847): a local position's latitude, longitude, and altitude
  above sea level, for a host reporting where the vehicle is.
- `heartbeat` reports `ControlMode::Descend` as it does a land, and `LandDetector` reports it
  landing in the air (#736).
- `altitude`: `ALTITUDE`, which carries the altitude of a vehicle with no horizontal position
  (#715).
- `HomeTracker::home_altitude_m` and `GroundTracker::home_altitude_m` (#715); since #722,
  core's `Home::altitude_m` and `GroundTracker::home`.

### Changed

- **Breaking:** `HomeTracker` moved to the core crate (`stable_flight::home`, #722).
  `GroundTracker::update` takes the flight controller's `Home` instead of latching its own, and
  `GroundTracker::home` replaces `home_m` and `home_altitude_m`.
- **Breaking (behavior):** `HomeTracker` and `GroundTracker` latch home's altitude and horizontal
  position apart (#715): the landed state needs only an altitude, and a horizontal position found
  in flight sets home at the arming's altitude instead of the current one.
- **Breaking:** `LandDetector::update` and `GroundTracker::update` take the flight
  controller's ground reading (`landed: Option<bool>`, #395). With one, it decides the landed
  state at any height, so an armed landing above home (a rooftop) reads on the ground; without
  one, the height above home does, as before.
- `heartbeat` reports `ControlMode::AltitudeHold` as manual and stabilized, as attitude
  (#441).

## [0.3.0] - 2026-11-12

### Changed

- **Breaking:** depends on `stable-flight` 0.3; the builders take its types, so upgrade the
  two together.

## [0.2.0] - 2026-10-30

### Added

- `vtol_state(FlightMode)` (#333): a VTOL's `MAV_VTOL_STATE` (`MC`, `FW`, and the
  transitions), as PX4 maps it.

### Changed

- **Breaking:** `extended_sys_state` takes the `vtol_state` to report (#333);
  `MAV_VTOL_STATE_UNDEFINED` for a vehicle that isn't a VTOL.
- `heartbeat` maps `ControlMode::AbsoluteRate` to `GUIDED` (offboard rates, neither manual
  nor stabilized) (#124).
- `vfr_hud` reports `VehicleState::airspeed_mps` as airspeed when present (#181); ground speed
  without it (`None`, NaN, or negative).

## [0.1.0] - 2026-10-10

First release.

### Added

- **`heartbeat`:** `HEARTBEAT` for a generic autopilot of a given `MavType`, reporting the arm
  state and the core `ControlMode` as standard `base_mode` flags (land reads as auto, like
  waypoints).
- **State builders:** `attitude`, `local_position_ned`, `global_position_int`, `home_position`,
  `vfr_hud`, and `extended_sys_state`, with the core's frames (north/east/up, FRD rates)
  converted to MAVLink's (NED) and fixed-point units; NaN reports MAVLink's "unknown" where it
  has one.
- **`saturation`:** one `NAMED_VALUE_INT` (0/1) per core `Saturation` flag (`SAT_TILT`, …),
  each its own chartable entry in a ground station.
- **Geodetic origin:** `GeodeticOrigin`, `DEFAULT_ORIGIN`, and `FlatEarth`, a flat-earth
  projection of local position for global position and home; `FlatEarth::new` rejects an
  out-of-range origin with `InvalidOrigin`.
- **`HomeTracker`, `LandDetector`, and `GroundTracker`:** home latched at each arming, the
  landed state from the arm state, height above home, and land mode (`LANDING`), and both together with change flags.
- Builders return payloads (`*_DATA`) and take vehicle identity as a parameter.
- **`mavlink` re-export**, so callers use the version the builders return.
- **`testing` feature:** `testing::MockConnection`, a scripted `MavConnection` (receives in
  order, then `WouldBlock`; sends recorded, optionally failing) for tests.

[unreleased]: https://github.com/wboayue/lapwing/compare/lapwing-mavlink-v0.6.0...HEAD
[0.6.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-mavlink-v0.6.0
[0.5.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-mavlink-v0.5.0
[0.4.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-mavlink-v0.4.0
[0.3.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-mavlink-v0.3.0
[0.2.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-mavlink-v0.2.0
[0.1.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-mavlink-v0.1.0
