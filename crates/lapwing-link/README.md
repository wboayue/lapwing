# lapwing-link

[![Build](https://github.com/wboayue/lapwing/actions/workflows/test.yaml/badge.svg?branch=main)](https://github.com/wboayue/lapwing/actions/workflows/test.yaml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![crates.io](https://img.shields.io/crates/v/lapwing-link.svg)](https://crates.io/crates/lapwing-link)
[![Documentation](https://docs.rs/lapwing-link/badge.svg)](https://docs.rs/lapwing-link)
[![Coverage Status](https://coveralls.io/repos/github/wboayue/lapwing/badge.svg?branch=main)](https://coveralls.io/github/wboayue/lapwing?branch=main)

Wire protocol between a [Lapwing](https://github.com/wboayue/lapwing) flight controller and a companion computer (or a laptop running the bridge). It provides the message types, the frame codec, and the byte-level `Link` trait (`LinkRx` + `LinkTx`) that transports implement. It is `no_std` and allocation-free, so the flight controller and the host share one implementation. See [`docs/architecture/link.md`](https://github.com/wboayue/lapwing/blob/main/docs/architecture/link.md#link) for design rationale.

## Messages

- `Uplink` (companion → FC): `Control` (heartbeat, a core `Command`, or arm), `Param` (a `ParamRequest`: set one, or list all), `Autotune` (an `AutotuneRequest`: start a run, or stop one and revert its gains), `Diagnostics` (a `DiagnosticsRequest`: a health report, the crash report, the raw sensors, a reboot, to the firmware or its bootloader, the param store's state, a save, or an erase, the on-board flight log's state, or the flight loop's stage timing), and `Sensors` (a `hil::HilSensors`: one tick's sensor readings, under hardware in the loop).
- `Downlink` (FC → companion): `Heartbeat` (armed, the command's `ControlMode`, the flown `FlightModeReport`, `link_ok`: false while a failsafe flies its fallback, the ground reading `landed`, and `home`: the takeoff point the publisher keeps from the latest arming, so a companion restarted in flight still has it), `State` (a core `VehicleState`), `Record` (an owned copy of a tick's `TelemetryRecord`), `Param` (a `ParamValue`: name, value, index, count), `Status`, `Autotune` (an `AutotuneReport`: a run's step without its measurements, or the answer to a request, with the stage and stage count), `Diagnostics` (a `DiagnosticsReply`, one per request: a `HealthReport`, the `CrashReport` if the flight controller kept one, a `RebootReply`: accepted, refused while armed, or unsupported, the param store's state, a `StoreReply`, a `FlightLogStatus`, or the `StageTiming`), `Actuators` (a `hil::HilActuators`: one tick's actuator commands, the answer to a `Sensors`).

Parameter names are the core's [`params`](https://docs.rs/lapwing/latest/lapwing/params/) names.

## Flight-controller side

- `router::UplinkRouter` drains a `LinkRx` and routes each `Uplink` to its consumer's queue, if it was given one: param requests to the `ParamServer`, `Control` to a link-fed commander, autotune and diagnostics requests to the host, sensor frames to a board under hardware in the loop. It's separate from any commander, so params work whichever commander flies.
- `publisher::LinkPublisher` is a core `TelemetryPublisher` that sends heartbeat, state (each followed by an `Output`: commanded thrust and the `Saturation` flags hit on any tick since the last, so a one-tick saturation isn't lost), and optional records (debug data, about 225 bytes each) at configured rates, plus at most M param replies per tick and every queued autotune report and diagnostics reply. It counts the frames it sent (`frames_sent`) and the sends that failed (`send_errors`). `with_log` taps it for a board's on-board log: every frame of an armed tick also goes to a log sink (a `flight_log::LogRing`), the same bytes, with records on the log's own interval (every tick on a board); the log's failures aren't send errors.
- `params::ParamServer` serves the flight controller's core `Params` over the link: the commander queues `ParamRequest`s inside the tick, and `poll(&mut flight_loop)` between ticks applies them and queues `ParamValue` replies for the publisher. Pacing and reply rules: its [rustdoc](https://docs.rs/lapwing-link/latest/lapwing_link/params/struct.ParamServer.html). Wiring into a SITL run: [`copter-manual-realflight`](https://github.com/wboayue/lapwing/blob/main/crates/lapwing-sitl-realflight/examples/copter-manual-realflight.rs).
- `fc::FcLink` wires all three in one call: it owns the queues, and `wire`/`wire_with` (`FcLinkConfig`: publisher rates, per-poll limits) return the publisher, to use as the flight loop's telemetry, and an `FcPoller`, whose `poll(&mut flight_loop)` runs between ticks (routes, then serves params). `wire_linked` also returns a `commander::LinkCommander` for a vehicle flown from the companion. The poller also carries autotune: `autotune_request()` hands the host the link's requests, and `report_autotune(report)` queues an `AutotuneReport` (`autotune::AutotuneReport::from_event` maps the supervisor's events) for the publisher. `autotune::serve` drives the host's core `Autotune` from them between ticks, starting and reverting it and flying it from an `AutotuneHold`; wiring: [`copter-companion-realflight`](https://github.com/wboayue/lapwing/blob/main/crates/lapwing-sitl-realflight/examples/copter-companion-realflight.rs). Diagnostics go the same way: `diagnostics_request()` hands the host a request, and `reply_diagnostics(reply)` queues its answer; `received()` sums what every poll received, for the report's link row.
- `commander::LinkCommander` flies from the link's `Control` messages: the latest `Command` says what to fly (its `arm` and `regime` fields are ignored), `Arm` arms and disarms, `Regime` requests copter or plane flight (latched like `Arm`, put in `Command::regime`), and freshness depends on what it flies: any message keeps a waypoint (or nothing yet) fresh, but only commands keep sticks (attitude or rate) fresh, so a joystick stream that stops goes stale while the link still heartbeats. It implements core `LinkedCommander`, so a `FailsafeCommander` falls back when the link goes quiet (and disarms a land on touchdown, then refuses an `Arm` until none has come for `FS_REARM_QUIET`, 1 s), and syncs its latched arm to the vehicle's and its regime to the fallback's when control comes back, so an `Arm` sent while the fallback flew, or a plane request from before the link went quiet, is dropped (send it again). Wiring into a SITL run: [`copter-companion-realflight`](https://github.com/wboayue/lapwing/blob/main/crates/lapwing-sitl-realflight/examples/copter-companion-realflight.rs).

## Diagnostics

A companion asks; nothing is sent unasked. The flight controller's host answers each `DiagnosticsRequest` between ticks:

- `Health` → `HealthReport`: uptime (ms), protocol and firmware versions, core's `EstimatorHealth` and `ArmBlockers` (what refuses an arm now), a `SensorStatus` row each for the IMU, barometer, magnetometer, satellite navigation, and radio receiver (present, enabled, healthy; readings and unusable readings since boot; ms since the last; readings in the last second) from core `SensorStats` (`Fused::sensor_stats`, `Sensed::sensor_stats`), up to 6 `TaskHealth` rows (`TaskId`; runs, target and measured rate, longest run in µs, overruns, slips), up to 3 `BusHealth` rows (`BusId`: SPI, I²C, UART; transactions, errors), and a `LinkHealth` row (`LinkHealth::new` from `FcPoller::received` and the publisher's counts).
- `CrashReport` → `Option<CrashReport>`: where the firmware last panicked (`PanicLocation`: the file's last 64 bytes, line, column) and the `ResetCause`; `None` where nothing is kept (a simulator).
- `RawSensors` → `RawSensors`: the newest readings before calibration, for a fit a companion runs (`fc_diag mag-cal`): the magnetometer in µT along the board's axes (its chip's mounting applied), before hard- and soft-iron calibration and the board's rotation, the accelerometer in m/s² forward-right-down, before its offset, and the barometer's height above boot in meters, before the estimator; `None` for a sensor the host lacks (every one, in a simulator).
- `Reboot { to_bootloader }` → `RebootReply::Accepted` (then the restart), `RefusedArmed`, or `Unsupported` (a simulator).
- `ParamStore` → `Option<ParamStoreStatus>`: what the boot loaded (`StoreBoot`: `Empty`, `Invalid`, or `Loaded` with the sector, its sequence, and how many params it held, set, didn't know, and refused) and the last save or erase (`StoreActivity`: `Idle`, `Saving`, `Saved`, `Erasing`, `Erased`, `Failed`); `None` where params aren't kept (a simulator, a hardware in the loop build).
- `SaveParams`, `EraseParams` → a `StoreReply` at once: `Started` (then `ParamStore` follows it to its end), `RefusedArmed`, `Busy` (one running), `Unsupported`, or `Failed` (the params can't be laid out as a record: too many changed, more params than the store's snapshot, a name too long). A save keeps the params changed from the firmware's defaults across a power cycle; an erase forgets them, so the next boot flies the defaults.
- `FlightLog` → `FlightLogStatus`: what the on-board log is doing (`LogState`: `Unsupported` in a simulator or a hardware in the loop build, `NoCard`, `Ready`, `Logging`, `Full`, or `Error` with the `LogFault`: mount, create, write, sync, close), the log file's number and bytes, and since boot the frames dropped (the ring was full), the card writes that failed, the ring's high-water mark against its capacity, the longest write in ms, and the longest create (the start of a log file) in ms. `fc_diag log` exits 0 only for `Ready` or `Logging` with no frame dropped and no card write failed since boot (a log a failed write cut short reads `Ready` again after the next disarmed probe).
- `StageTiming` → `Option<StageTiming>`: where the flight loop's tick spends its time. The ticks timed, the longest tick in µs, and up to `MAX_STAGES` (8) `StageHealth` rows, one per `StageId` in tick order (`Wait`: from the sensor read that completed the tick's sample to the tick's start; `Link`: the estimator's health to the failsafe and the poll; `Estimate`: the state source's `state`; `Control`: the rest of the step; `Telemetry`: `publish`), each with its mean and longest run since boot and its time in the longest tick; then up to `MAX_ESTIMATE_PARTS` (10) `PartHealth` rows splitting `Estimate` by the estimator's parts, one per `EstimatePartId` in declaration order (`Start`, `Predict`, `Baro`, `Mag`, `GnssPosition`, `GnssVelocity`, `Output`), each with the ticks it ran on, its mean over those, its longest run, and its time in the longest tick; `None` where the host doesn't time its stages (a simulator). `fc_diag stages` prints each stage's and part's share of the longest tick, the time no stage covers, and the `Estimate` time no part covers (the sensor reads and the host's timing bookkeeping); a part with no runs is left out of its table.
- `StageTimingReset` → `Option<StageTiming>`: the timing as it stood, then zeroed, so the next `StageTiming` covers only the ticks since; allowed armed. `fc_diag stages --reset`.

The largest report fits one frame. A SITL host answers through `lapwing_sitl::diagnostics`; a companion asks through the bridge's `/diagnostics/*` HTTP routes ([`lapwing-bridge`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-bridge#diagnostics)), which the `fc_diag` tool reads (`just fc-diag health`). In JSON, `ArmBlockers` is a list of names (`["EstimatorTilt"]`); on the wire, its bits. Why the report is split between core and the link: [`docs/architecture/link.md`](https://github.com/wboayue/lapwing/blob/main/docs/architecture/link.md#diagnostics-over-the-link).

## Hardware in the loop

`hil` flies a board's firmware against a simulator, in lockstep: the host sends each tick's sensor readings (`HilSensors`: a `seq`, the `dt` they cover, a core `SensorFrame`), and the board steps once per frame and answers with the tick's `HilActuators`, echoing the `seq`. On the board, `HilLink::wire` adds this to an `FcLink`'s poller and publisher and returns `LinkSensors`, the board's core `Sensors`: fly the loop on `Fused<LinkSensors, _>` and step it only when `LinkSensors::pending_dt` has a frame, on that `dt` (held within 1–100 ms, so no frame can stop the loop or wind it up). On the host, `HilPlant` reads a simulated `Vehicle` through a `SensorModel` into the next frame, and applies an answer only if it answers the last frame sent; after a lost answer the host reads a new frame rather than resending one, so the board flies each frame once. Design: [simulators](https://github.com/wboayue/lapwing/blob/main/docs/architecture/simulators.md#hardware-in-the-loop).

## Frames

A frame is `[version u8][postcard payload][crc16 LE]`, COBS-encoded and terminated by `0x00`; every message fits `MAX_FRAME_LEN` (512 bytes). `decode` rejects bad COBS, bytes after the delimiter, a CRC mismatch, another `PROTOCOL_VERSION`, or an invalid payload (`DecodeError`). Why it looks this way: [`docs/architecture/link.md`](https://github.com/wboayue/lapwing/blob/main/docs/architecture/link.md#link).

`SendMessage::send_message` and `RecvMessage::recv_message` (blanket-implemented over the link halves) do the encode-and-send and receive-and-decode in one call, with a caller-supplied buffer; a `LinkError::Decode` loses only that frame. Underneath:

```rust
use lapwing_link::{Control, Link, MAX_FRAME_LEN, Message, Uplink};

let mut frame = [0u8; MAX_FRAME_LEN];
let len = Uplink::Control(Control::Arm(true)).encode(&mut frame)?;
link.send(&frame[..len])?;

if let Some(len) = link.try_recv(&mut frame)? {
    let msg = Uplink::decode(&mut frame[..len])?; // CRC, then version, then payload
}
```

## Flight logs

`flight_log` saves the downlink on the companion: a `LogHeader` frame (who wrote the log, when), then each `Downlink` as it arrived, as link frames, each after a `0x00`. The records in it (`Downlink::Record`, at the publisher's `record_interval`) carry the tick number and time, so a time gap past the interval shows the records lost. A flipped byte or a torn write costs one frame, and a zero-filled gap reads as empty frames. `flight_log::frames` reads a log back in place; `LogWriter` (`std`) writes one. A log decodes only under the `PROTOCOL_VERSION` that wrote it, and its header names the build. `link_pilot --log` and the bridge's `--log` write one; `log_to_csv` (`lapwing-tools`) turns it into a recorder CSV.

A flight controller writes its own log on board, the same bytes: `LinkPublisher::with_log` pushes each frame into a `flight_log::LogRing` between ticks (whole frames after a `0x00`, a frame that doesn't fit dropped and counted, nothing taken while the writer keeps it closed), and a writer task below the flight loop drains the ring to the card (`lapwing-drivers`' `log_store`), starting the file with a header from `flight_log::encode_frame`, which is `no_std`.

```rust
use lapwing_link::flight_log::{self, LogEntry, LogHeader, LogWriter};

let mut log = LogWriter::new(file, &LogHeader::now("my-companion 1.0"))?;
log.write(&downlink)?;

for entry in flight_log::frames(&mut bytes) {
    if let Ok(LogEntry::Downlink(Downlink::Record(record))) = entry { /* record.telemetry() */ }
}
```

## Transports

A transport implements `LinkRx` (non-blocking `try_recv`) and `LinkTx` (non-blocking `send`, may drop); `Link` is blanket-implemented over both, and the split lets a commander and a telemetry publisher each own one half. `udp::UdpLink` (`std` feature) connects one fixed peer over UDP, one frame per datagram, for SITL and the bridge on a host. A byte stream (USB-CDC, a UART) needs its frames cut back out: `stream::FrameReader` collects bytes up to each `0x00` (dropping and counting a run past `MAX_FRAME_LEN`, then resyncing), and `stream::FrameQueues` carries whole frames between the flight task and the task doing the I/O over two lock-free queues, so the flight task's `QueueRx`/`QueueTx` never wait on the wire (a full transmit queue refuses the frame, which the publisher counts). The ARK FPV firmware runs its USB port this way. `serial::SerialLink` (`serial` feature) is the companion's end: a serial port read and written in its own threads. Which one runs where is in [`docs/architecture/link.md`](https://github.com/wboayue/lapwing/blob/main/docs/architecture/link.md#link).

## Features

- `std`: `flight_log::LogWriter` and `LogHeader::now`; `udp::UdpLink`, a non-blocking UDP transport (splittable into rx/tx halves; `bind`, or `TryFrom` a connected `UdpSocket`). An absent peer drops sends and receives nothing, without error. `DEFAULT_FC_ADDR` (`127.0.0.1:14560`) and `DEFAULT_BRIDGE_ADDR` (`127.0.0.1:14561`) are the ends' default addresses.
- `serial` (implies `std`): `serial::SerialLink::open(path, baud)`, a `Link` over a serial port (`/dev/ttyACM0`, `/dev/cu.usbmodem*`; USB-CDC ignores the baud rate), splittable into rx/tx halves. A reader thread queues whole frames, a writer thread writes the queued ones, so both halves stay non-blocking. A port that goes away is reported once as a receive error, then reopened at the same path every 0.5 s, each reopen on a fresh writer thread so a call stuck on the lost port never holds up sends; a full queue drops frames (a send returns `WouldBlock`). Dropping a half returns once its thread has closed the port, or after 1 s, leaving a stuck thread running, so drop the link before a program exits (on macOS, a USB-CDC port left open by an exiting process's threads can stall later opens for about 100 s).
- `testing`: `loopback::Loopback`, two connected in-memory `Link` ends (each splittable into rx/tx halves), and `loopback::FailingLink`, whose every call fails. For `[dev-dependencies]` only.
