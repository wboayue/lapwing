# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- The liftoff guard's `FS_TKO_*` params in the QGC param metadata (#985), and copter guidance's
  `GUID_GND_EXIT_*` (#1067), and a quadplane's `TRAN_ASPD_HOLD` (#1068).
- A tailsitter's `TRAN_ALT_LOSS` and `TRAN_ALT_DEC` in the QGC param metadata (#1121).

### Changed

- **Breaking:** speaks link protocol 33 (#1121): update the flight controller with it.

## [0.6.0] - 2026-12-29

### Added

- `POST /autotune/start` and `POST /autotune/stop` (#306): start or stop the flight controller's
  autotune from a script with no QGC, answered with the report that answers the request
  (`"Started"`, `{"Refused": ...}`, `"Reverted"`, `"Idle"`); `503`, `409`, and `504` as the
  diagnostics routes' (no flight controller, another request in flight, no answer in 2 s).
- The crash check's `FS_CRASH_*` params in the QGC param metadata (#986).
- `GET /diagnostics/raw-sensors` carries the gyro's rate, `gyro_radps`, before its bias is
  removed (#820).
- QGC's param metadata covers a board's rotation, `SENS_BOARD_ROT`, listing its rotations by
  name (`values`) and saying a change needs a reboot (`rebootRequired`) (#843).
- QGC's param metadata covers a board's magnetometer calibration, the nine `MAG_` params, with
  their units and ranges (#844).
- `GET /params` and `POST /params` (#844): the flight controller's params as JSON, and setting up
  to 16 in one call, each with its echo and whether it was accepted; `?require=disarmed` refuses
  the call while armed, with a `409` whose body says `"armed": true`. Nothing is saved until
  `POST /diagnostics/params/save`.
  `BridgeConfig::param_set_timeout` (2 s) bounds the wait for the echoes.
- QGC's param metadata covers the link failsafe's `FS_` params (#779).
- QGC's param metadata covers the righting params `STAB_ATT_RRATE` and `STAB_ATT_RERR`
  (#892).
- `SET_ATTITUDE_TARGET` with the attitude ignored flies its body rates and thrust as
  absolute body rates (`ControlInput::AbsoluteRate`); all three rates must be included
  (#419).
- `GET /diagnostics/crash` carries a processor fault's record (`fault`) beside a panic's, and
  `/diagnostics/health` a heartbeat task row (#805).
- Param autosave (#148): a `PARAM_SET` forwarded to the flight controller is saved to its
  flash once the params go unchanged for 1 s, at most once per 2 s, and only disarmed (a save
  refused while armed waits for disarm); the ground station gets "Params saved" or "Param
  save failed" as a `STATUSTEXT`. A flight controller that keeps no params (SITL) answers
  unsupported, and the bridge stops asking.
- `GET /diagnostics/params` (the param store's state), `POST /diagnostics/params/save`, and
  `POST /diagnostics/params/erase` (#148).
- `GET /diagnostics/log` (#408): the on-board flight log's state, `{"FlightLog": {...}}`.
- `GET /diagnostics/stages` (#322): where the flight loop's tick spends its time, stage by
  stage, `{"StageTiming": {...}}`; `null` from a flight controller that times no stages (SITL).
  Its `estimate_parts` split the estimate stage by the estimator's parts (#942).
- `POST /diagnostics/stages/reset` (#942): the stage timing as it stood, then zeroed on the
  flight controller; allowed armed.
- QGC's param metadata carries each param's airframe default (#229), as the flight controller
  reports it: QGC highlights a value off its default and its "Reset To Default" restores it.
  Each listing with other defaults rebuilds the files at new CRC-versioned paths; while the
  flight controller's first listing runs, QGC's `COMPONENT_METADATA` request waits for it,
  up to `BridgeConfig::metadata_wait` (1 s; QGC resends).
- QGC's "Reset all to firmware's defaults" (`MAV_CMD_PREFLIGHT_STORAGE`, param1 2) sets each
  param off its default back to it, 8 sets in flight at a time, sending unanswered ones again
  (`BridgeConfig::reset_resend_after`, `reset_resends`) and stopping if the flight controller
  arms, then saves them as a `PARAM_SET` is (#229); `DENIED`
  while armed, `TEMPORARILY_REJECTED` before the listing completes, `UNSUPPORTED` from a
  flight controller that reports no defaults.

### Changed

- **Breaking:** speaks link `PROTOCOL_VERSION` 32 (#243, #883, #658, #805, #148, #408, #229,
  #322, #942, #820, #986); update the flight controller with it.
- **Breaking:** `BridgeConfig::metadata` and `ComponentMetadata` are gone (#229): the bridge
  builds the metadata from `BridgeArgs::start` and rebuilds it with the flight controller's
  defaults. The metadata paths carry the CRC as 8 hex digits. `BridgeConfig` gains
  `metadata_wait`, `reset_resend_after`, and `reset_resends`: a literal needs them, or
  `..BridgeConfig::default()`.
- **Breaking (behavior):** a plane flying an offboard `SET_POSITION_TARGET_LOCAL_NED` with a
  velocity loiters around the target once past it, instead of flying the line on, until the
  next target arrives (#658).

### Fixed

- `SET_ATTITUDE_TARGET` with a non-finite `thrust` is dropped, not forwarded: the flight
  controller read a NaN thrust as idle (#419).

## [0.5.0] - 2026-12-15

### Changed

- **Breaking:** renamed from `stable-flight-bridge` to `lapwing-bridge`.
  The library is now `lapwing_bridge` (was `stable_flight_bridge`):
  update the dependency and its `use` paths.
  Earlier versions stay on crates.io as `stable-flight-bridge`.

## [0.4.0] - 2026-12-15

### Added

- The MAVLink mission protocol (#350): a ground station uploads a plan of mission type
  `MISSION` (`MISSION_COUNT`, `MISSION_REQUEST_INT`, `MISSION_ITEM_INT`, `MISSION_ACK`, asking
  again on a timeout), reads it back, and clears it. The bridge keeps the plan in its host's
  `Missions` (`Pump::with_missions`), or a `MissionList`. An item it can't fly rejects the
  upload with the ack that names why. `MISSION_REQUEST_LIST` no longer answers an empty mission.
- Mission start, pause, and progress (#350): `MAV_CMD_MISSION_START` (from the item param1
  names; denied while disarmed) and `MAV_CMD_DO_PAUSE_CONTINUE` go to the host's `Missions`
  (`start`, `pause`), whose refusal (`MissionRefused`) QGC shows as a STATUSTEXT;
  `MISSION_CURRENT` reports the item flown and its state (`MissionProgress`) on a change and
  every second. A deliberate ground station act (a stick moved past PX4's `MAN_OVERRIDE_SPD`
  speed, an offboard setpoint, an arm, land, or transition command) stops a mission
  commanding the vehicle, held at a plan's end included (`Missions::take_over`, which says
  whether one was). While one commands the vehicle, an upload or clear is denied.
  `qgc/MissionActions.json` gives QGC start, pause, and continue as MAVLink Actions.
- A library target (#847): `BridgeArgs` (the command-line options, flattened into a host's, and
  `start`), `Pump` (the ground station's I/O, handed the flight controller's messages by its
  host), `BridgeConfig`, and `http::Routes` for a host's own HTTP routes, which see the query
  string apart from the path and the request's body (by `Content-Length`, up to 1 MiB; `413`
  past it, `411` for a chunked one).
- The HTTP server refuses any request but `GET` that carries an `Origin` header (`403`), so a web
  page open in a browser can't reboot the flight controller or start a host's mission.
- An autotune start a flight controller refuses for want of a probe buffer shows as
  "AutoTune: not started: no probe buffer" (#828).
- `GET /diagnostics/raw-sensors` (#132): the flight controller's sensors before calibration, for
  `fc_diag mag-cal`.

- `--link serial:<path>:<baud> | udp:<bind>,<peer>` (#216): the flight controller's link, over a
  serial port (the ARK FPV's USB port: `--link serial:/dev/ttyACM0:921600`) or UDP. Without it,
  `--link-bind`/`--link-peer` name the UDP link as before. The README covers running on a
  Raspberry Pi (a udev rule and a systemd unit).
- Diagnostics over HTTP (#804): `GET /diagnostics/health`, `GET /diagnostics/crash`,
  `POST /diagnostics/reboot`, and `POST /diagnostics/dfu` on the `--http-bind` server send the
  link's diagnostics request and answer with the flight controller's reply as JSON (arm blockers
  by name). One request in flight, a 2 s wait; `503` with no flight controller, `409` while busy,
  `504` on a timeout. `fc_diag` (`stable-flight-tools`) reads them.
- `--log <path>` (#409): saves every message the flight controller sends as a flight log
  (`stable_flight_link::flight_log`), flushed after each pass that received any.
- A flight controller descending on a lost height (`ControlMode::Descend`, #736) shows as
  landing, and a ground station's land is accepted without replacing the descend.
- Autotune from a ground station (#307): `MAV_CMD_DO_AUTOTUNE_ENABLE` with a non-zero param1
  starts the flight controller's autotune, 0 stops it and reverts its gains (mid-run, or after
  it ended), on a copter (`--vehicle-type copter`). Acked once the flight controller's report answers it.
  Each step of the run reaches the ground station as "AutoTune: …" `STATUSTEXT` (a failed
  stage at `ERROR`, which QGC pops up). `qgc/AutotuneActions.json` puts both in QGC's Fly view
  as MAVLink Actions.
- `ALTITUDE` at 10 Hz, so a ground station shows the altitude above home and the landed state of
  a flight controller with no horizontal position (#715). A horizontal position found in flight
  sets home at the arming's altitude.

### Changed

- **Breaking:** the `stable-flight-bridge` binary is gone (#847): `stable-flight-pilot` owns the
  flight controller's link and hosts the bridge, with the same options (`just bridge` and
  `just pilot` run it). A systemd unit or script running `stable-flight-bridge` runs
  `stable-flight-pilot` instead.
- **Breaking (behavior):** the HTTP server binds `--http-bind` even with `--no-metadata`, for
  the diagnostics routes (#804). A second bridge on the same machine needs its own
  `--http-bind`.
- **Breaking (behavior):** `MAV_CMD_NAV_LAND` from a flight controller with no horizontal
  position lands it level where it is (#421), instead of `TEMPORARILY_REJECTED`; that answer is
  left for before its first state.
- **Breaking (behavior):** `MANUAL_CONTROL`'s throttle is a climb rate by default
  (`--throttle climb`, #441): forwarded as `ControlInput::AltitudeHold`, centered (z 500, QGC's
  virtual joystick released) holding the height. `--throttle thrust` keeps the throttle as
  collective thrust, for a stick that stays where it's left.
- `EXTENDED_SYS_STATE`'s landed state follows the flight controller's ground reading from
  its heartbeat (#395), so an armed landing above home reads on the ground; without one, the
  height above home, as before.
- **Breaking:** speaks link `PROTOCOL_VERSION` 21 (#307, #395, #722, #736, #804, #132, #842,
  #828, #129); pair it with flight controllers built on the same link release.

### Fixed

- A bridge restarted in flight keeps home (#722): `HOME_POSITION` and relative altitude come
  from the flight controller's home, kept since its arming and sent in its heartbeat, instead of
  a latch of the bridge's own, which set home to wherever the vehicle was when the bridge came
  back (QGC read 0 m in a 10 m hover).

## [0.3.0] - 2026-11-12

### Changed

- Built on `stable-flight` 0.3: QGC's parameter list and metadata include its new params
  (copter guidance and wind limits, plane total energy time constants, transition pitch,
  off-nose speed, the rate loop's yaw I limit, and the gyro notch).

## [0.2.0] - 2026-10-30

### Added

- **VTOL** (#333): `--vehicle-type copter|tailsitter|quadplane` sets the `HEARTBEAT` type
  (`QUADROTOR`, `VTOL_TAILSITTER_DUOROTOR`, `VTOL_FIXEDROTOR`). A VTOL reports its VTOL state
  in `EXTENDED_SYS_STATE` and takes `MAV_CMD_DO_VTOL_TRANSITION` (QGC's transition button) as
  a `Control::Regime` request, acked once the flight controller shows it and withdrawn when
  refused. A tailsitter's attitude and heading are reported in its hover view while it
  hovers.
- `SET_POSITION_TARGET_LOCAL_NED`'s `yaw`, when its mask includes it, is the waypoint's
  heading (#470), as ArduPilot's guided mode and PX4's offboard mode fly it.

### Changed

- Speaks link `PROTOCOL_VERSION` 9 (#391, #333, #470); update the flight controller with it.
- `VFR_HUD` airspeed is the flight controller's airspeed when it reports one (RealFlight
  does), ground speed otherwise.

## [0.1.0] - 2026-10-10

First release.

### Added

- **Bridge binary:** native link (UDP, `--link-bind`/`--link-peer`) ⇄ MAVLink v2
  (`--gcs`, any `mavlink::connect` address), presenting the flight controller as system 1,
  component 1.
- **Heartbeat:** `HEARTBEAT` at 1 Hz from the flight controller's (arm state and mode flags, built
  by `stable-flight-mavlink`), only while it is alive.
- **Params:** `PARAM_REQUEST_LIST` and `PARAM_SET` forwarded; the flight controller's params
  and write echoes sent as `REAL32` `PARAM_VALUE`s with their index and count;
  `PARAM_REQUEST_READ` served from a cache, refilled whenever the flight controller appears.
- **Loop:** reads both sides in bounded batches each pass; sleeps 1 ms under traffic and backs
  off to 8 ms while idle. Failures are logged at most once a second per side.
- **State:** `ATTITUDE`, `LOCAL_POSITION_NED`, `GLOBAL_POSITION_INT`, and `VFR_HUD` at 10 Hz
  from the flight controller's latest state; `HOME_POSITION` and `EXTENDED_SYS_STATE` at 1 Hz
  and on change (payloads, home, and landed state from `stable-flight-mavlink`). Global position
  and home projected around `--origin` (or none with `--no-origin`); throttle from the flight
  controller's `Output`.
- **Saturation:** one `NAMED_VALUE_INT` per core `Saturation` flag (`SAT_TILT`, …) at 10 Hz,
  set if any `Output` since the last reported it, for graphing in QGC's MAVLink Inspector.
- **Arming:** `MAV_CMD_COMPONENT_ARM_DISARM` forwarded as `Control::Arm`, acked once the flight
  controller's heartbeat confirms it (`FAILED` after 1 s).
- **Land:** `MAV_CMD_NAV_LAND` forwarded as a land at the latest position, acked once the
  heartbeat shows the land mode; `EXTENDED_SYS_STATE` reports `LANDING` meanwhile.
- **Setpoints:** `MANUAL_CONTROL` forwarded as attitude commands, and
  `SET_POSITION_TARGET_LOCAL_NED` (`LOCAL_NED`, position included) as waypoints capped at
  `--offboard-speed`, and `SET_ATTITUDE_TARGET` (attitude and thrust included; body rates
  ignored) as absolute attitudes.
- **Status text:** the flight controller's `Downlink::Status` sent as `STATUSTEXT` (warning).
- **Link heartbeat:** `Control::Heartbeat` to the flight controller at 5 Hz while the ground
  station is alive, so losing it triggers the flight controller's failsafe.
- **QGC connect sequence:** empty `MISSION_COUNT` per mission type, `AUTOPILOT_VERSION` and
  `COMPONENT_METADATA` on request, `UNSUPPORTED` for other commands.
- **Param metadata:** descriptions, units, groups, and ranges from the core's param tables,
  served to QGC as component metadata (plain JSON over HTTP at CRC-versioned paths;
  `--http-bind`, `--http-url`, `--no-metadata`).

[unreleased]: https://github.com/wboayue/lapwing/compare/lapwing-bridge-v0.6.0...HEAD
[0.6.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-bridge-v0.6.0
[0.5.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-bridge-v0.5.0
[0.4.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-bridge-v0.4.0
[0.3.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-bridge-v0.3.0
[0.2.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-bridge-v0.2.0
[0.1.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-bridge-v0.1.0
