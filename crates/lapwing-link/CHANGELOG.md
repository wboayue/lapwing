# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `HealthReport::arm_blockers` can name `Leaning` (#993), a bit older readers skip; the message's
  shape and `PROTOCOL_VERSION` are unchanged.

### Changed

- **Breaking:** `PROTOCOL_VERSION` is 33: `ModeRefusal` has another variant, `AltitudeLoss` (#1121).
  Update both ends of the link together.
- `LinkPublisher` says "Quadchute: transition lost height" for it (#1121).

## [0.6.0] - 2026-12-29

### Added

- `hil` (#243): hardware in the loop over the link. `Uplink::Sensors` (`HilSensors`) carries a
  tick's sensor readings to the board and `Downlink::Actuators` (`HilActuators`) its actuator
  commands back; `HilLink::wire` adds them to an `FcLink`'s poller and publisher and returns
  `LinkSensors`, the board's `Sensors`; `HilPlant` is the host's simulator side.
- `UplinkRouter::with_sensors`: routes `Uplink::Sensors` to a queue.
- `hil::HilPacer` (#243): when a HIL host sends its next frame, on each answer but on a grid of
  the board's period (averaging no more than one a period), and a new frame after an answer
  timeout.
- `hil::route_from_board`, `hil::route_from_companion` (`HilRoute`, #243): what a HIL host does with
  each message it relays.
- `SerialRx::wait` (#243): blocks until a frame is queued or a timeout passes, for a host that
  idles without a busy loop.
- Crash records kept across a reset (#805): `PanicLocation::to_words` and `from_words`
  (`PANIC_RECORD_WORDS`), and `FaultRecord` (`FaultFrame`, `FAULT_RECORD_WORDS`), a processor
  fault's stacked registers and fault status registers, as words a board keeps in memory a
  reset doesn't clear, each valid by a magic word written last. `ResetFlags` and
  `ResetCause::from_flags`: the cause from the MCU's reset flags, several set at once.
- `TaskId::Heartbeat` (#805); `MAX_TASKS` is 7.
- The param store over diagnostics (#148): `DiagnosticsRequest::ParamStore`, answered with
  `ParamStoreStatus` (`StoreBoot`: what the boot loaded; `StoreActivity`: the last save or
  erase, `StoreFailure`), and `SaveParams` and `EraseParams`, answered at once with a
  `StoreReply` (`Started`, `RefusedArmed`, `Busy`, `Unsupported`, or `Failed` when the params
  can't be laid out as a record).
- On-board flight logs (#408): `flight_log::encode_frame` (`MAX_LOG_FRAME_LEN`), the log's frame
  as `LogWriter` writes it, `no_std`; `flight_log::LogRing`, a byte ring a board's publisher
  pushes whole frames into (`LogProducer`, a `LinkTx`) and its writer task drains
  (`LogConsumer`): drop-newest when full, counted, gated by the writer, with a high-water mark
  (`RingStats`). `LinkPublisher::with_log` taps every frame of an armed tick to a log sink, the
  same bytes as the link's, with records on an interval of its own; the log's failures aren't
  link send errors. `LinkPublisher` gains a log type parameter, defaulted to `NoLog`.
- `DiagnosticsRequest::FlightLog` (#408), answered with `FlightLogStatus`: the log's `LogState`
  (`Unsupported`, `NoCard`, `Ready`, `Logging`, `Full`, or `Error` with a `LogFault`), its file
  number and bytes, frames dropped, write errors, the ring's high-water mark and capacity, and
  the longest write and the longest create.
- `DiagnosticsRequest::StageTiming` (#322), answered with `Option<StageTiming>` (`None` from a
  host that doesn't time its stages): the ticks timed, the longest tick, and a `StageHealth` row
  per `StageId` (`Wait`, `Link`, `Estimate`, `Control`, `Telemetry`), each stage's mean and
  longest run since boot and its time in the longest tick. `MAX_STAGES` is 8.
- `StageTiming::estimate_parts` (#942): a `PartHealth` row per `EstimatePartId` (`Start`,
  `Predict`, `Baro`, `Mag`, `GnssPosition`, `GnssVelocity`, `Output`) splitting the `Estimate`
  stage by the estimator's parts, each with the ticks it ran on, its mean over those, its
  longest run, and its time in the longest tick. `MAX_ESTIMATE_PARTS` is 10.
- `DiagnosticsRequest::StageTimingReset` (#942): answered with the stage timing as it stood,
  then zeroed, so the next read covers only the ticks since; allowed armed.
- `ParamServer::snapshot_defaults` and `FcPoller::snapshot_defaults` (#229): copy the params'
  values when the flight loop is built from its airframe, before saved params load over it;
  every `ParamValue` then carries them as its `default`. `params::MAX_DEFAULTS` (256) params
  keep one.

### Changed

- `LinkPublisher` announces the link failsafe's hold turning into a land, "Link quiet:
  landing" (or "Link back: landing; move sticks to take control" while the link is back
  but waits for the sticks), as it announces each failsafe state change (#1034).
- `LinkPublisher` announces a disarm while the link failsafe's fallback flies, "Link quiet:
  disarmed", or "Link back: disarmed" while the link is back but waits for the sticks (#1047).
- `autotune::serve` reports `AutotuneProgress::Reverted` when the link is lost mid-run: core's
  `AutotuneHold` ends on the link failsafe's fallback and the run reverts (#1001).
- **Breaking (behavior):** a `LinkCommander` under a `FailsafeCommander` no longer re-arms a
  vehicle whose land touched down while its `Arm(true)` repeats: the request must stop for
  core's `FailsafeConfig::rearm_quiet_s` (1 s, `FS_REARM_QUIET`) and come again (#933). No
  message changes.
- `RawSensors::mag_ut` is the field in the board's axes (the chip's mounting applied), the axes
  a fit of the `MAG_` params is in; on the ARK FPV, whose chip is mounted square, unchanged
  (#844).
- **Breaking:** `PROTOCOL_VERSION` 23: `Uplink::Sensors` and `Downlink::Actuators` are new
  variants (#243), and `Record` carries the estimator's health (`estimator_health`, from
  `TelemetryRecord::estimator_health`), so a flight log or a HIL host reads when the estimate
  was trusted (#883), and a waypoint carries the target after it (`next_position_m`, #658).
  Both ends must be rebuilt.
- **Breaking:** `PROTOCOL_VERSION` 24 (#805): `CrashReport::fault` carries a processor fault's
  record, `TaskId::Heartbeat` is a new variant, and a health report holds up to 7 task rows.
  Both ends must be rebuilt.
- **Breaking:** `PROTOCOL_VERSION` 25 (#148): the param store's diagnostics requests and
  replies are new variants. Both ends must be rebuilt.
- **Breaking:** `PROTOCOL_VERSION` 26 (#408): the flight log's diagnostics request and reply
  are new variants. Both ends must be rebuilt.
- **Breaking:** `PROTOCOL_VERSION` 27 (#229): `ParamValue` carries `default: Option<f32>`, the
  airframe's value, `None` from a flight controller that took no snapshot. Both ends must be
  rebuilt.
- **Breaking:** `PROTOCOL_VERSION` 28 (#408): `FlightLogStatus` carries `longest_create_ms`,
  the longest start of a log file. Both ends must be rebuilt.
- **Breaking:** `PROTOCOL_VERSION` 29 (#322): the stage timing's diagnostics request and reply
  are new variants. Both ends must be rebuilt.
- **Breaking:** `PROTOCOL_VERSION` 30 (#942): `StageTiming` carries `estimate_parts`, and
  `DiagnosticsRequest::StageTimingReset` is a new variant. Both ends must be rebuilt.
- **Breaking:** `PROTOCOL_VERSION` 31 (#820): `RawSensors` carries `gyro_radps`, the gyro's
  rate before its bias is taken off, for the board suite's bias check. Both ends must be rebuilt.
- **Breaking:** `PROTOCOL_VERSION` 32 (#986): `Downlink::Heartbeat::crashed` and
  `Record::crashed` carry the crash check's disarm, and `LinkPublisher` sends "Crash: disarmed"
  once as status text when it starts.

### Fixed

- `SerialLink` (#905): each reopen of a lost port starts a fresh writer thread and queue on the
  new port and retires the old writer, so sends reach the flight controller after a reboot even
  while a call on the lost port is stuck (on macOS, the old port's close outlasted 3 min). Frames
  still queued for the lost port are dropped. Dropping either half waits at most 1 s for its
  thread, then leaves it running, so a stuck write, close, or reopen no longer hangs the drop.
  A thread left running in a stuck call is logged as a warning (`log`, a new dependency of the
  `serial` feature).

## [0.5.0] - 2026-12-15

### Changed

- **Breaking:** renamed from `stable-flight-link` to `lapwing-link`.
  The library is now `lapwing_link` (was `stable_flight_link`):
  update the dependency and its `use` paths.
  Earlier versions stay on crates.io as `stable-flight-link`.

## [0.4.0] - 2026-12-15

### Added

- `diagnostics::firmware_version_from` (#839): a build stamp or version text cut to fit
  `FirmwareVersion` on a character boundary, so a stamp longer than the field keeps its commit
  and `-dirty`.
- `DiagnosticsRequest::RawSensors` and `DiagnosticsReply::RawSensors` (#132): the sensors' newest
  readings before calibration (magnetometer in its own axes, accelerometer before its offset,
  barometer's height above boot before the estimator, and the GNSS receiver's newest solution
  (#129)), for calibrations a companion fits and bench checks.
- `stream` (#155, #216): frames over a byte stream. `FrameReader` collects bytes into whole
  frames at each `0x00`, dropping and counting a run past `MAX_FRAME_LEN` and resyncing at the
  next delimiter. `FrameQueues` splits into the flight task's `QueueRx`/`QueueTx` (a `Link`) and
  the I/O task's `StreamIn` (bytes in) and `StreamOut` (frames out), over two lock-free SPSC
  queues; a full transmit queue refuses the newest frame with `SendError::QueueFull`, which a
  `LinkPublisher` counts in `send_errors`.
- `serial::SerialLink` (`serial` feature, #216): a `Link` over a serial port (a board's USB-CDC
  port, a UART), its blocking I/O in a reader and a writer thread; a lost port is reported once
  and reopened. Dropping a half returns once its thread has closed the port (#860): on macOS, a
  process exiting with a USB-CDC port open in those threads could leave every later open of it
  waiting about 100 s.
- Diagnostics over the link (#804): `Uplink::Diagnostics(DiagnosticsRequest::{Health,
  CrashReport, Reboot { to_bootloader }})`, each answered with one
  `Downlink::Diagnostics(DiagnosticsReply)`: a `HealthReport` (uptime, versions, core's
  `EstimatorHealth`, `ArmBlockers`, and `SensorReport`, task, bus, and link rows), an
  `Option<CrashReport>` (panic location, `ResetCause`), or a `RebootReply` (`Accepted`,
  `RefusedArmed`, `Unsupported`). The largest report frame is 376 of `MAX_FRAME_LEN`'s 384
  bytes. `FcLink` routes the requests to `FcPoller::diagnostics_request` and sends what the host
  gives `FcPoller::reply_diagnostics`; `UplinkRouter::with_diagnostics`,
  `LinkPublisher::with_diagnostics_replies`.
- `FcPoller::received` (#804): what every poll received, summed (`RouteStats::saturating_add`);
  `LinkPublisher::frames_sent`, the frames it sent.
- `flight_log` (#407, #409): a flight log is a `LogHeader` frame (writer, start time), then each
  `Downlink` as a companion received it, as link frames. `flight_log::frames` reads one back,
  skipping empty frames and yielding each damaged frame's error before reading on;
  `LogWriter` (`std`) writes one.
- Carries `ControlInput::Descend` (`DescendCommand`) and `ControlMode::Descend` (#736), in
  `PROTOCOL_VERSION` 14. A link that goes quiet during a descend announces "Link quiet: landing".
- Carries `ControlInput::AltitudeHold` and `ControlMode::AltitudeHold` (#441), in the same
  `PROTOCOL_VERSION` 11.
- Autotune over the link (#307): `Uplink::Autotune(AutotuneRequest::{Start, Stop})` and
  `Downlink::Autotune(AutotuneReport)`, each step of a run without its measurements
  (`AutotuneReport::from_event`) and the answers to a request. `FcLink` routes the requests to
  `FcPoller::autotune_request` and sends what the host gives `FcPoller::report_autotune`;
  `autotune::serve` drives the host's `Autotune` between ticks, from an `AutotuneHold`. `UplinkRouter::with_autotune`,
  `LinkPublisher::with_autotune_reports`.

### Changed

- **Breaking:** `PROTOCOL_VERSION` 19 (#842): `HealthReport::buses` holds up to `MAX_BUSES`
  (6) rows, room for a board's UARTs beside its sensor buses. `MAX_FRAME_LEN` is 512 bytes (was
  384); the largest report frame is 412 bytes.
- **Breaking:** `PROTOCOL_VERSION` 17 (#804): the diagnostics messages.
- **Breaking:** `PROTOCOL_VERSION` 18 (#132): `DiagnosticsRequest::RawSensors` and its reply.
- **Breaking:** `PROTOCOL_VERSION` 20 (#828): `AutotuneProgress::Refused` carries core's
  `StartError::NoProbeBuffer`, the answer of a flight controller with no probe buffer lent.
  `autotune::serve`'s host lends one to its `FlightLoop` (`FlightLoop::lend_probe_buffer`).
- **Breaking:** `PROTOCOL_VERSION` 21 (#129): `RawSensors::gnss`.
- **Breaking:** `Downlink::Heartbeat` carries `home` (#722), which `LinkPublisher` keeps on the
  flight controller from the latest arming (core `HomeTracker`), so a companion restarted in
  flight has the takeoff point; `PROTOCOL_VERSION` 16.
- **Breaking:** `Record` carries `tick`, `time`, `wind`, and `landed` (#407), so a logged
  record is a whole `TelemetryRecord`; `PROTOCOL_VERSION` 15. The worst-case record frame is
  343 of `MAX_FRAME_LEN`'s 384 bytes.
- **Breaking:** `PROTOCOL_VERSION` 14 (#736): `ControlInput::Descend` and
  `ControlMode::Descend`.
- **Breaking:** `Record` carries `elapsed` and `armed` (#81, #190); `PROTOCOL_VERSION` 13.
- **Breaking (behavior):** `LinkPublisher` paces its streams on `TelemetryRecord::elapsed`, so
  they keep their rates when the loop overruns (#81), and `Downlink::Heartbeat`'s `armed` reports
  the loop's arm gate (`TelemetryRecord::armed`), not the commander's request (#190).
- **Breaking:** `Downlink::Heartbeat` carries the flight controller's ground reading,
  `landed` (`TelemetryRecord::landed`, #395); `PROTOCOL_VERSION` 12.
- **Breaking:** `PROTOCOL_VERSION` 11 (#307): the autotune messages.

### Fixed

- A burst of control messages between two ticks no longer drops the newest, an `Arm` or a
  `Regime` included (#808): `UplinkRouter::poll` stops reading while a wired control queue is
  full, leaving the rest in the transport for the next poll, and `FcLink`'s `CONTROLS`
  defaults to 16, holding a full poll (15 ≥ the default 8 frames per poll).

## [0.3.0] - 2026-11-12

### Changed

- **Breaking:** depends on `stable-flight` 0.3; the messages carry its types, so upgrade the
  two together. The wire format is unchanged (`PROTOCOL_VERSION` 10).

## [0.2.0] - 2026-10-30

### Added

- `Control::Regime` (#333): a companion's regime request (e.g. a ground station's VTOL
  transition). `LinkCommander` latches it like `Arm` and flies it in `Command::regime`.
- `LinkPublisher` announces each new `ModeRefusal` as `Downlink::Status` text (#333), e.g.
  "Transition refused: too low".

### Changed

- `Record::telemetry` leaves core's new `TelemetryRecord::wind` `None`: the link doesn't
  carry the wind estimate (#473).
- **Breaking:** `PROTOCOL_VERSION` 10 (#450): core `ModeRefusal::BelowPlaneMinAltitude`
  changes the `Downlink::Heartbeat` and `Record` shapes. `LinkPublisher` announces it as
  "Quadchute: below plane minimum height".
- **Breaking:** `PROTOCOL_VERSION` 9 (#470): core `WaypointCommand` gains `heading_rad`, which
  changes the `Control` and `Record` shapes.
- **Breaking:** `PROTOCOL_VERSION` 8 (#333): `Control::Regime` changes the `Control` shape.
- **Breaking:** `LinkCommander` ignores a `Command`'s `regime`, as it ignores its `arm` (#333);
  request a regime with `Control::Regime`.
- **Breaking:** `PROTOCOL_VERSION` 7 (#391): core `Setpoint::Blend` changes the `Record`
  shape.
- **Breaking:** `PROTOCOL_VERSION` 6 (#391): core `ControlOutput` gains `cruise`, which
  changes the `Record` shape.
- **Breaking:** `MAX_FRAME_LEN` is 384 bytes (was 256), so the largest `Record`, with a
  lift+cruise VTOL's `cruise` output, fits (#391). Fixed-size buffers sized by hand grow with
  it.
- **Breaking:** `PROTOCOL_VERSION` 5 (#326): core `AttitudeSetpoint`, `RateSetpoint`, and
  `BodyRateSetpoint` gain `idle`, which changes the `Record` shape.
- **Breaking:** `PROTOCOL_VERSION` 4 (#388): core `AttitudeSetpoint` and `PlaneSetpoint`
  gain `transition`, which changes the `Record` shape.
- **Breaking:** `PROTOCOL_VERSION` 3 (#124): core `ControlInput::AbsoluteRate`,
  `ControlMode::AbsoluteRate`, `Setpoint::BodyRate`/`Plane`/`PlaneRate`, and
  `ModeRefusal::RollError` change the message shapes.
- **Breaking:** `PROTOCOL_VERSION` 2 (#181): `Downlink::Heartbeat` carries the flown
  `flight_mode` (a core `FlightModeReport`), `Record` gains `flight_mode`, and the core message
  types changed shape (`Command::regime`, `VehicleState::airspeed_mps`; `AttitudeCommand::mode`,
  `RateCommand::mode`, and `WaypointCommand::roll_rad` removed). Flight controller and companion
  must both update.

## [0.1.0] - 2026-10-10

First release.

### Added

- **Messages:** `Uplink` (`Control`: heartbeat, core `Command`, arm; `ParamRequest`) and `Downlink`
  (heartbeat with arm state and core `ControlMode`, `VehicleState`, `Output`, `Record` telemetry, `ParamValue`, status text). `Output` is the control
  output streamed with state: commanded thrust and the `Saturation` flags. `Record` is an owned
  `TelemetryRecord`, convertible both ways, for opt-in debugging. The heartbeat's `link_ok` is `false` while a
  failsafe flies its fallback.
- **Frames:** `[version][postcard][crc16]`, COBS-encoded and `0x00`-terminated, through the
  sealed `Message` trait (`encode`/`decode`, with `EncodeError`/`DecodeError`). Rejects bad
  COBS, bytes after the delimiter, short frames, CRC mismatches, other `PROTOCOL_VERSION`s,
  and invalid payloads. Every message fits `MAX_FRAME_LEN`.
- **`Link`:** non-blocking, byte-level transport, split into `LinkRx` + `LinkTx`
  (blanket-implemented) so a receiver and a sender can each own one half.
- **Message I/O:** `SendMessage::send_message` / `RecvMessage::recv_message`, blanket over
  `LinkTx` / `LinkRx`: encode-and-send and receive-and-decode with a caller-supplied buffer,
  failing with `LinkError` (transport, encode, or decode; a bad frame loses only itself).
- **Params:** `params::ParamServer` serves a core `Params` between ticks over bounded
  `heapless::spsc` queues, paced and lossless.
- **Router:** `router::UplinkRouter` decodes uplinks and routes params and `Control` messages
  to optional queues, independent of the active commander.
- **Publisher:** `publisher::LinkPublisher`, a core `TelemetryPublisher`: heartbeat, state (each
  followed by an `Output` whose saturation flags are ORed over every tick since the last), and
  optional records at configured rates, and paced param replies; each failsafe change is
  announced once as status text.
- **`fc::FcLink`:** the flight controller's side (param queues, router, param server, publisher)
  wired in one call (`wire`, or `wire_with` and `FcLinkConfig` for publisher rates and per-poll
  limits); its `FcPoller` runs between ticks. `wire_linked` also routes control messages to a
  `LinkCommander`.
- **`commander::LinkCommander`:** flies from the link's `Control` messages (latest command;
  arming only from `Arm`), and implements core `LinkedCommander` for a `FailsafeCommander`:
  any message keeps a waypoint fresh, only commands keep a stream (sticks, absolute attitude)
  fresh; `sync_arm` drops a stale
  latched arm at a failsafe handover.
- **`std` feature:** `udp::UdpLink`, a non-blocking UDP transport to one fixed peer, one frame
  per datagram, with rx/tx halves; `bind`s or wraps a connected socket; tolerates an absent peer.
  `DEFAULT_FC_ADDR` / `DEFAULT_BRIDGE_ADDR` are the localhost ports both ends default to.
- **`testing` feature:** `loopback::Loopback`, an in-memory `Link` pair with rx/tx halves, and
  `loopback::FailingLink` for error paths.
- **`no_std`** (without `std`), allocation-free; builds for `thumbv7em-none-eabihf`.

[unreleased]: https://github.com/wboayue/lapwing/compare/lapwing-link-v0.6.0...HEAD
[0.6.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-link-v0.6.0
[0.5.0]: https://github.com/wboayue/lapwing/releases/tag/lapwing-link-v0.5.0
[0.4.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-link-v0.4.0
[0.3.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-link-v0.3.0
[0.2.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-link-v0.2.0
[0.1.0]: https://github.com/wboayue/lapwing/releases/tag/stable-flight-link-v0.1.0
