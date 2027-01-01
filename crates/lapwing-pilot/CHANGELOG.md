# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `POST /arm` refuses a copter that leans past the flight controller's `FS_ARM_LEAN` (30°), the
  blocker named `Leaning` (#993).
- `POST /disarm?force=drop` and `ArmSwitch::force_disarm` (#1068): disarm even while guidance reads
  the vehicle in the air, stopping a mission that commands it; a vehicle in the air falls.

### Changed

- **Breaking (behavior):** a mission with a copter waypoint from 1 m under home to less than 0.5 m
  over it is refused, saying to end with a land (#1104): the flight controller no longer lands on
  one.
- **Breaking (behavior):** a mission's copter waypoint at most 2.5 m over home counts as reached
  after 5 s of hovering over it, too high to reach it otherwise, with a `reached_high` event (#1104):
  after a touch of the ground there the flight controller hovers over where it touched.
- **Breaking (behavior):** a mission's plane flies the line to a waypoint that a transition, land,
  return, or the plan's end follows (#1143). It cut onto a loiter circle around the waypoint,
  36.5 m off the line on the eXplora.
- **Breaking:** `POST /disarm` with any other query is `400`; it was ignored (#1068).

## [0.6.0] - 2026-12-29

### Added

- `POST /autotune/start` and `POST /autotune/stop` on the HTTP server (#306), the bridge's: an
  agent starts or stops the flight controller's autotune with no ground station.
- A `crashed` event and `/status`'s `fc.crashed` (#986): the flight controller's crash check
  disarmed it.
- `GET /status` carries `attitude` (#820): the flight controller's roll, pitch, and compass
  heading in degrees, for the board suite's guided tilts.
- `GET /params` and `POST /params` on the HTTP server (#844), the bridge's: read and set the flight
  controller's params from a script.
- `POST /arm?hold_s=<n>` and `POST /disarm` (#953), through a new `arm` service: an agent arms
  the vehicle with no ground station (refused at once, naming the blockers, while arm blockers
  stand), the service holds the arm, heartbeating the flight controller at idle, for `hold_s`
  (default 120 s, 1 to 3600) and then disarms it; the hold ends sooner on a disarm, the ground
  station taking over, or a mission starting. A disarm is refused while guidance reads the vehicle in the
  air (`landed` false, reported only in altitude-hold, waypoint, and land flight; in attitude or
  rate flight it goes through, as QGC's does). `fc_diag arm` and `fc_diag disarm` call them.
- `Service::control_lost`, called on the service that stops being the active source (#953);
  nothing by default.

### Changed

- **Breaking:** `status::Api::new` takes the arm service's `ArmSwitch` as well (#953).
- A start that doesn't arm logs that, after a touchdown, the flight controller refuses a start
  within `FS_REARM_QUIET` (1 s), each repeated arm restarting it (#933).
- **Breaking (behavior):** a mission's plane legs fly through their waypoints, turning onto the
  next leg before each: a waypoint with no hold time followed by another goes out with the leg
  into it and the next waypoint (the target horizon), and is passed on the corner's bisector.
  A plane arriving outside the altitude acceptance loiters over the waypoint until within it
  (#896).

### Fixed

- `GET /status` right after start no longer answers before the pilot's first status (#987): a
  request that arrives first waits for it, rather than reading `active_source: null`.
- After a flight controller reboot over USB on macOS, the pilot could stop sending to it (the
  link failsafe stayed active) and then ignore SIGTERM; the serial link now sends on the
  reopened port and exits on SIGTERM within about 1 s (#905).

## [0.5.0] - 2026-12-15

### Changed

- **Breaking:** renamed from `stable-flight-pilot` to `lapwing-pilot`.
  The library is now `lapwing_pilot` (was `stable_flight_pilot`):
  update the dependency and its `use` paths.
  Earlier versions stay on crates.io as `stable-flight-pilot`.

## [0.4.0] - 2026-12-15

First release.

The companion computer's one program (#847). It owns the flight controller's native link
(`--link`, UDP or serial) and hosts the MAVLink ground-station bridge on it as the `gcs` service,
with every option the `stable-flight-bridge` binary had. One service at a time, the active
source, sends the flight controller control (heartbeats, commands, arm, regime); params,
autotune, and diagnostics pass from any. For agents: `GET /status` and `GET /events?since=<seq>`
on the bridge's HTTP server, `--json` events on stdout (connected, lost, armed, mode, landed,
link failsafe, source), `--log` flight logs as the bridge wrote them, and a clean SIGTERM (exit 0,
flight log flushed, the vehicle left to its link failsafe; exit 1 when it can't start, 3 on a
second signal).

The mission service (#350), `mission`, flies the plan QGC uploads through the bridge: takeoff,
waypoints (acceptance radius, hold), land, return to launch (`--rtl-alt`), speed changes
(`--mission-speed`), and VTOL transitions, placed around `--origin`. It takes control from `gcs`
while a mission flies (or holds at the end of a plan that doesn't land) and the vehicle is
armed, and hands it back when the mission stops, lands, or the ground station takes over; a link
loss stops it until a new start. `GET /status` and the `mission` event report the item flown and
its state.

An agent flies a mission with no ground station (#847): `POST /mission` takes a QGC plan file
(simple items, checked as an upload is), `POST /mission/start?item=<n>` arms a disarmed vehicle
and flies it (stopping if it isn't armed in 5 s), and `POST /mission/{pause,continue,clear}`;
`GET /status` reports the vehicle's `position`, local and through `--origin`.

[unreleased]: https://github.com/wboayue/lapwing/compare/lapwing-pilot-v0.6.0...HEAD
[0.6.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-pilot-v0.6.0
[0.5.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-pilot-v0.5.0
[0.4.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-pilot-v0.4.0
