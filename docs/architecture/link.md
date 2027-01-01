Part of the [architecture overview](../../architecture.md).

## Link

`lapwing-link` is the native protocol between the flight controller and a companion
computer. The wire format is the core types themselves (`Command`, `VehicleState`, an owned
`TelemetryRecord`) in postcard, so the flight controller carries no MAVLink dialect; the bridge
translates to MAVLink in `std` code.

* **Frame.** `[version u8][postcard payload][crc16 LE]`, COBS-encoded, `0x00`-terminated. COBS
  gives the length. Postcard isn't self-describing (a reordered field decodes as garbage, not an
  error), so every frame carries `PROTOCOL_VERSION` and the receiver rejects a mismatch; any
  message shape change bumps it. The CRC (CRC-16/IBM-3740, bitwise to save flash) is checked
  before the version, so a corrupted version byte reads as corruption.
* **Sealed messages.** Only `Uplink` and `Downlink` implement `Message`.
* **Fixed size.** Every message fits `MAX_FRAME_LEN` (512 bytes; a test checks the worst case),
  so both ends use stack buffers.
* **One frame per decode.** `decode` rejects bytes after the delimiter, so a transport that hands
  over two frames at once fails loudly instead of losing the second.
* **Transport-agnostic.** `Link` moves encoded frames without blocking. Like `Vehicle`, it is two
  traits blanket-joined (`LinkRx` + `LinkTx`), so the router and the publisher each own one half
  of the same transport. Every transport carries the same frames:

| Setup | `Link` |
|---|---|
| Tests | `loopback::Loopback` (`testing` feature) |
| SITL flight controller and bridge on one host | `udp::UdpLink` (`std` feature) |
| Board (ARK FPV, USB) | `stream::QueueRx`/`QueueTx` over the board's USB-CDC port ([`firmware/ark-fpv`](../../firmware/ark-fpv/README.md)) |
| Bridge to a board | `serial::SerialLink` (`serial` feature), the board's USB port or a UART |

A byte stream (USB-CDC, a UART, a serial port) carries frames back to back, so its receiver
collects bytes up to each `0x00` (`stream::FrameReader`); COBS keeps `0x00` out of a frame, so
a receiver that joins mid-frame or loses bytes resyncs at the next delimiter, and a run past
`MAX_FRAME_LEN` without one is dropped. On the board, the flight task and the USB task share
only two SPSC queues of whole frames (`stream::FrameQueues`): the flight task's `try_recv` and
`send` never wait on the bus, and a full transmit queue drops the newest frame, counted in
`LinkPublisher::send_errors` (and `LinkHealth`), since an SPSC producer can't drop the oldest.
A UART on TELEM is the same queues behind another I/O task. The bridge's `SerialLink` reads and
writes in its own threads for the same reason, and reopens a port that goes away (the board
replugged or rebooted). Each reopen starts a fresh writer thread and queue on the new port and
retires the old writer, dropping what was queued for the lost port: a call on a lost port can
stay in the kernel for minutes (on macOS, the close of a rebooted USB-CDC port outlasted 3 min,
[measured](../findings/macos-usb-cdc-close-after-reboot.md)), and a writer that took the new
port only between frames never reached it. Dropping a half waits at most 1 s for its thread,
then leaves it running, so a stuck call can't hold up a program's exit on SIGTERM. Each stall
leaves one retired thread and its descriptor until the program exits. Rejected: non-blocking
writes with a per-frame deadline, which bound a write and skip xnu `ttylclose`'s output drain
but not IOSerialFamily's waits in `IOSerialBSDClient::close` (which of the two holds the close
wasn't determined), and need platform code, an `unsafe` flag change, and handling for partial
frames; a bounded drop alone, which exits but leaves the uplink dead after the reboot; closing
lost ports on a detached thread, which the writer per port already does.

On the flight controller, reading the link is separate from commanding: `UplinkRouter` drains
`LinkRx` between ticks and routes each uplink to a bounded queue (params to the `ParamServer`,
`Control` to a link-fed commander, autotune and diagnostics requests to the host), so params
work whichever commander flies. A full queue drops the newest message, since a ground station
retries a param or diagnostics request, but a control message (an `Arm`, a `Regime`) can't be
retried, so controls are never dropped: the router stops reading while the control queue is
full, leaving the rest in the transport for the next poll, and `FcLink`'s default control queue
holds a poll's worth, so a burst between two ticks arrives whole (#808). Coalescing a full queue
(replacing the oldest `Command`, keeping `Arm` and `Regime`) was rejected: it needs a queue other
than an SPSC one, and waiting a poll loses nothing. `LinkPublisher` is the
`TelemetryPublisher` that owns `LinkTx`.

### Target horizon

The companion streams a route one target at a time: each `ControlInput::Waypoint` carries the
leg into the target (`velocity_mps`) and the target after it (`next_position_m`), and the
companion replaces it as the vehicle passes each one. The pair is PX4's
`position_setpoint_triplet` (previous, current, next), the previous implied by the leg.

* **The flight controller turns.** Plane guidance turns onto the line from the target to the
  next within the turn distance (ArduPlane reaches a waypoint at
  `AP_L1_Control::turn_distance` in `verify_nav_wp`), or farther out when its turn radius at
  the bank cap needs more lead: it knows its L1 distance, bank cap, airspeed, and ground speed
  each tick, where the companion hears state at 10 Hz. ArduPlane's lead stops at `WP_RADIUS`
  (90 m) and PX4's at `DirectionalGuidance::switchDistance` (at most 500 m), neither from the
  turn radius: a plane turning wider than that swings past the next leg by about the
  difference (the Alia, 650 m, #899). The turn latches for that target,
  since the turn carries the vehicle back out of the turn distance.
* **The companion advances** once the vehicle crosses the corner's bisector
  (`guidance::horizon::passed_waypoint`; square to the leg without a next target, as PX4's
  `MissionBlock::is_mission_item_reached_or_completed`). A turn begun early ends on the next
  leg, past that line, so the two can't deadlock; and the advanced target's line is the one
  already flown, so the bank doesn't step. `WaypointFollower` and the pilot's mission
  `Sequencer` advance the same way.
* **A low waypoint may never be reached by its altitude.** The flight controller climbs off ground
  it touches under a copter waypoint and hovers up to 2.5 m over the known ground
  ([only a land goes down to the ground](flight-loop.md#flight-stabilization-loop)), more than the
  0.8 m altitude acceptance over the waypoint. The mission `Sequencer` counts such a waypoint as
  reached after 5 s of hovering over it; `WaypointFollower` and `ScriptCommander`, test and SITL
  tools, wait there. A companion that streams its own waypoints must handle it itself: move on after
  a time, or send the land.
* **No next target across a back transition.** A plane leg into a rotor-borne leg carries
  none, so the plane flies level to the waypoint the back transition starts at instead of
  starting it mid-turn (24° of bank on the eXplora, #658); `ScriptCommander` leaves it out,
  and on a leg ending in a maneuver too, which would start and stay banked (#1116),
  and a mission streams a next target only from a waypoint to the waypoint after it (none into
  a transition, land, or return).
* **The leg goes out without a next target too.** Plane guidance flies a target with no leg as a
  loiter around it, and joins that circle well off the line: 36.5 m off the eXplora's last leg
  before its back transition (#1143). A mission leaves the leg out only where it means to loiter:
  a waypoint with a hold, or one reached outside its altitude acceptance.
* **The horizon runs out** (the last target passed, the companion quiet): plane guidance loiters
  around it until a new target arrives or the link failsafe's timeout hands over.

Rejected: a `ControlInput::Horizon` variant (every guidance and mode match grows an arm for
what a field carries), an explicit previous target (the leg already gives it), and the
companion advancing early at the turn distance (it would need guidance's L1 params and act on
state 0.1 s old); for the turn distance, the turn radius's lead alone (a small plane
needs L1's longer one: 6 m past the next leg at 90° became 15 m) and L1's lead under a larger
cap, as PX4's 500 m (the Alia still swung 278 m past at 90°), on `lapwing-sim` (#899).

### The companion's program

The link has one peer, so one companion program owns it: the pilot, which hosts every companion
job on the link in one process, one job at a time commanding the vehicle. Its design, and the
framework for composing pilots: [`pilot.md`](pilot.md).

### The bridge

The pilot's `gcs` service, `lapwing-bridge`, presents the flight controller as MAVLink system 1,
component 1, so MAVLink never runs on the board. It is a pure state machine (messages in,
messages out, clock injected) behind a thin I/O loop, holding only what translation needs: the
flight controller's last heartbeat (to send `HEARTBEAT` only while it is alive, and to confirm an
arm, disarm, land, or transition before acking it, and the autotune report that answers a
start or stop), when the ground station was last heard (to
send `Control::Heartbeat` only while it is; the pilot passes it only while the bridge is the
active source), and a param cache (to answer `PARAM_REQUEST_READ`
without a round trip). Param listings and writes go to the flight controller, whose echo is
forwarded unchanged, so the flight controller stays the only judge of a value. Staleness,
failsafe, and arm decisions stay on the flight controller; the bridge translates and never
decides. What it translates: the [bridge README](../../crates/lapwing-bridge/README.md).

It also decides when the flight controller saves its params (`ParamSaver`): QGC's param editor
sends only `PARAM_SET` (`ParameterManager::_factRawValueUpdated`) and has no save action, so
after a forwarded write the bridge asks for a save once the params have gone 1 s unchanged, at
most every 2 s, and only disarmed, as PX4's `ParamAutosave` does on its own flight controller,
and tells the ground station how it ended in a `STATUSTEXT`. The policy sits on the companion,
the mechanism on the flight controller, which only refuses while armed. Rejected: the flight
controller saving on its own after each write, a timer and wear policy in firmware the
companion can hold; and a save per write, as ArduPilot's `GCS_MAVLINK::handle_param_set` does
into its log-structured store, where each of ours erases a sector.

The params' [defaults](config.md#params) ride in every `ParamValue`, so the bridge's QGC
metadata carries them once a listing completes, rebuilt (new content, new CRC-versioned paths)
whenever a listing completes with other defaults: one after the flight controller was gone
(3 s without a heartbeat) or came back with another param count. A QGC still connected keeps
the files it fetched, since it asks once per connection. QGC asks for the metadata once per connection, before listing params
(`InitialConnectStateMachine`), so while the flight controller's first listing runs the bridge
leaves that request unanswered, up to 1 s, and QGC's resend (`MavCommandQueue`, every 1.2 s) is
answered with the defaults. QGC's "Reset all to firmware's defaults" (`MAV_CMD_PREFLIGHT_STORAGE`
param1 2, `ParameterManager::resetAllParametersToDefaults`) is the bridge's too: it sets each
param off its default back to it, refused while armed, and saves them as it does any write.
The sets go out 8 at a time, each echo sending the next, since the flight controller's request
queue (32 on the board) drops a burst; one unanswered for 1 s goes out again, 3 times, and the
save waits for the last echo. Arming stops a reset under way, as it refuses one to start. The
flight controller needs nothing new: the sets are ordinary writes. Rejected: answering at once
without defaults (that QGC session never gets them); holding the heartbeat until the listing
completes (the vehicle appears late); and a reset on the flight controller (an erase plus a live
revert in firmware, for what writes and a save already do).

Scripts set params over HTTP (`GET /params`, `POST /params`), through the bridge because the pilot
owns the link. `ParamCalls` tracks the one set call in flight with no I/O, as `DiagnosticsService`
does a request. A `ParamValue` says nothing of what caused it: this call's write, QGC's, a
listing, or a late echo. What tells is its value, since the flight controller echoes one it takes
bit for bit, so a match settles a param at once and any other value counts as a rejection only
once the 2 s timeout passes with no match. Writes go out 2 ms apart, at most 16 a call: the ARK FPV
takes uplink frames from a queue of 7 each 4 ms tick, which a burst would overflow. Each call says
what it left unanswered, and saving stays the caller's act, so a script can check the echoes
first. Rejected: taking the first value back as the echo (a listing running reports a false
rejection); a request id in `ParamValue` (a protocol change to spare a rejection its 2 s); and
resending unanswered writes (the caller can, since a write repeated changes nothing).

Home is the flight controller's too: `LinkPublisher` keeps it from each arming (core
`HomeTracker`) and sends it in every `Downlink::Heartbeat`, so a bridge restarted in flight
reports the same takeoff point instead of wherever the vehicle was when it came back. PX4 and
ArduPilot answer a reconnecting ground station the same way, from home kept on the vehicle
(PX4's `HOME_POSITION` stream from Commander's `HomePosition`; ArduPilot's
`GCS_MAVLINK::send_home_position` from AHRS home). In the heartbeat rather than a request after
a reconnect (a new uplink, and a window with no home) or the 50 Hz state (bytes for a value that
changes at arming); riding with `armed`, it never pairs one arming's state with another's home.
The heartbeat's `crashed` says the [crash check](flight-loop.md#crash-check) or the
[liftoff guard](flight-loop.md#liftoff-guard) disarmed the vehicle,
from that disarm until the next arming, and the publisher sends "Crash: disarmed" once as status
text when it starts, which the bridge shows in QGC (`STATUSTEXT`) and the pilot reports as a
`crashed` event and in `/status`. A flag beside `armed` rather than a disarm reason: the
companion needs only this one, and a crashed vehicle reads the same to a ground station that
connects later.

### Flight logs

A companion saves the downlink as a flight log (`flight_log`): a header frame naming the writer
and its start, then every downlink message as the link framed it. The records in it are
`Downlink::Record`, an owned `TelemetryRecord`, at the publisher's record interval; each carries
the loop's tick number and its time since the first tick, so a log has its own timestamps and a
time gap past the interval shows the records lost, and the estimator's health, so `log_to_csv`
writes the `est_*_ok` columns `estimator_stats` reads. Time, not ticks: the publisher paces records
on measured time, and a loop catching up after a stall packs more ticks into one interval (a
RealFlight run's 39-tick gap held no lost record,
[#751](https://github.com/wboayue/lapwing/pull/751)). A full-rate log is the board's SD
card's job ([#408](https://github.com/wboayue/lapwing/issues/408)), in the same format.

* **Link frames on disk.** The COBS delimiter resyncs at the next frame and the CRC catches a
  flipped bit, so damage costs one frame. Each frame follows a `0x00` of its own, so a write
  torn mid-log ends there and doesn't take the next frame with it. PX4's ULog has no checksum
  and resyncs on a magic marker written every 500 ms (its logger's sync message); ArduPilot's
  DataFlash has no checksum and resyncs on two header bytes (`AP_Logger`, pymavlink's
  `DFReader`).
* **Version-locked, not self-describing.** A log decodes only under the `PROTOCOL_VERSION` that
  wrote it, and its header names the build that reads it. A schema in the file, as ULog's
  format messages and DataFlash's `FMT` describe their records, was rejected for now: the
  records are core types in postcard, and a self-describing schema for them is a project of its
  own. A separate set of log records was rejected too: they would embed the same core types, so
  they would change with them all the same.
* **On board, the publisher's frames.** A board's log is tapped from `LinkPublisher`
  (`with_log`): every frame of an armed tick goes to the log too, the bytes encoded once for
  both, and records on the log's own interval (every tick), so the card holds what the downlink
  would at full rate. The tap pushes into `flight_log::LogRing`, whole frames or none, and a
  writer task below the flight loop drains it to the card (`lapwing-drivers`' `log_store`), so a
  slow card costs dropped frames, counted, never a late tick. A second publisher for the log was
  rejected: it would encode every message twice and keep a second copy of the stream pacing and
  status edges. A tee at the transport (`LinkTx`) was rejected too: it sees only the link's
  frames, so the log's records couldn't run faster than the link's.
* **The clock is the loop's.** `tick` and `time` come from `FlightLoop`, so the downlink, the SD
  log, and a SITL recording agree on them; `log_to_csv` replays a log into the SITL recorder's
  column sets, so a log and a recording read alike.

### Autotune over the link

A ground station starts and stops an autotune (`Uplink::Autotune`) and follows it
(`Downlink::Autotune`); the run itself stays on the flight controller. Its host drives the
supervisor between ticks with `autotune::serve`, which maps requests and reports onto core's
`tuning::autotune::held`: a start engages an `AutotuneHold` where the vehicle is, a stop or
the pilot's sticks mid-run revert the run, and each step goes down as an `AutotuneReport`. A
link lost mid-run ends the run: with the link gone nothing can stop it, so the hold lets go of
the link failsafe's fallback, the run reverts to its start gains, and the fallback's hold keeps
the vehicle where it was, then lands it if the link stays lost, as on any link loss. ArduPilot does the same: a radio or ground
station failsafe changes mode, and leaving AUTOTUNE (`ModeAutoTune::exit`) restores the
original gains (`AC_AutoTune::stop`). A disarm reverts too. The ARK FPV serves it in its flight task after each poll, and its reports
reach the on-board flight log while armed, as every downlink frame does. An agent starts and
stops a run through the pilot's HTTP server (`POST /autotune/start`, `POST /autotune/stop`,
answered with the report that answers the request), as a ground station does with the command.

* **The plan is the flight controller's.** A start carries no preset: the airframe picks
  its plan, so a ground station can't run a large copter's plan on a small one.
* **Reports are data; the bridge writes the words.** A report is the supervisor's event
  without its measurements (a few dozen bytes), and the bridge formats it as `STATUSTEXT`,
  keeping string formatting off the board. Status text formatted on the flight controller was
  rejected for its flash.
* **One-shot commands.** The bridge takes `MAV_CMD_DO_AUTOTUNE_ENABLE` with ArduPlane's
  param1 (non-zero starts, 0 stops) and acks it on the report that answers it. PX4's re-sent start
  answered `IN_PROGRESS` was rejected: QGC's generic plugin keeps such a command pending and
  fails the next send. Imitating ArduPilot's AUTOTUNE flight mode was rejected too: it needs
  the heartbeat to claim to be ArduPilot. QGC sends the commands from a MAVLink Actions file.

### Diagnostics over the link

A companion, or an agent judging a bench check or a flight, asks the flight controller how it
is doing (`DiagnosticsRequest::Health`), why it last reset (`CrashReport`), for its sensors'
newest readings before calibration (`RawSensors`, what a calibration fits), for a reboot
(`Reboot { to_bootloader }`), or for its param store's state, a save, or an erase
(`ParamStore`, `SaveParams`, `EraseParams`), for its on-board log's state (`FlightLog`), or for
where its flight loop's tick spends its time (`StageTiming`, or `StageTimingReset` to read and
zero it), and gets one `Downlink::Diagnostics` back. The host takes the
requests from `FcPoller::diagnostics_request` between ticks and answers with
`FcPoller::reply_diagnostics`; the publisher sends the answer on its next tick, as autotune
reports go.

* **On request only.** No periodic report: a companion restarting mid-flight asks again, and
  the downlink's bandwidth stays with the state stream.
* **The report is split between core and the link.** Core computes what it owns: each
  sensor's `SensorStatus` (present, enabled, healthy, as MAVLink's `SYS_STATUS` bitmaps; rate,
  age, unusable readings) from `SensorStats`, which `Fused` and `Sensed` feed from every
  `SensorFrame` so a board and SITL both get it; `EstimatorHealth`; and the `ArmBlockers`,
  the parts of the estimate `EstimatorFailsafe` won't arm without and `CrashDisarm`'s
  [lean](flight-loop.md#arming-lean). The link's `HealthReport`
  carries those beside what core doesn't own: task timing (runs, target and measured rate,
  longest run, overruns, slips, as ArduPilot's `AP_Scheduler` keeps per task), bus and link
  counters, versions, and uptime, which the host fills. As `TelemetryRecord` in core and
  `Record` on the link, one source serves the simulator, SITL, and the board, without board
  concepts in core. Rejected: all in core, which would gain task names, link counters, and
  capacities it doesn't own; all in the link, which would compute the arm blockers apart from
  the arm gate, and leave sim tests unable to read them without the link.
* **Fixed size, one frame.** Tasks and buses are bounded lists (7 task rows: the ARK FPV's
  flight loop, IMU, baro, mag, GNSS, USB, and heartbeat; 6 bus rows: a board's IMU, baro, and mag
  buses and its GNSS, receiver, and telemetry UARTs), the version and a panic's file bounded
  strings; the largest report is 440 of `MAX_FRAME_LEN`'s 512 bytes (a test checks it), room for
  two task rows more. Rejected: smaller rows, which save too little (a bus row
  is 12 bytes at most), and buses in a reply of their own, a second request for one report.
* **Stage timing is a reply of its own.** A `TaskHealth` row times the flight loop's tick whole;
  `StageTiming` splits it into its stages (wait for the tick, link, estimate, control,
  telemetry), each with its mean, its longest run, and its time in the longest tick, so a long
  tick names the stage it went to. Rejected: a task row per stage, which takes the health
  report's seven task rows to 12 and its largest encoding to about 581 bytes, past one frame
  (10 rows already take about 525).
* **The estimator's parts are rows of the same reply.** `estimate_parts` splits the `Estimate`
  stage by the estimator's parts (start, predict, each fuse, output), each with the ticks it
  ran on and its mean over those: a GNSS fuse runs on one tick in 50, so a mean over every tick
  would hide its cost. The estimator reports each part as it ends (`FusionNav::estimate_with`),
  and the host times the gaps with its own clock, so core keeps no clock. Its largest reply,
  8 stage rows and 10 part rows, is 340 of `MAX_FRAME_LEN`'s 512 bytes (a test checks it
  fits). Rejected: a `StageId` per part, which breaks the stages adding up to the tick (the
  parts are inside `Estimate`), and a request of its own, whose read and the stages' could
  straddle a new longest tick and split two different ticks.
* **A reset reads, then zeroes.** `StageTimingReset` answers with the timing as it stood and
  zeroes the stages and the parts together, so a window over an armed flight starts at the
  reset and nothing between the read and the zero is lost. It's allowed armed: it touches only
  counters. Rejected: zeroing on the arming edge, which leaves no way to time a window that
  starts later, and reading since boot and differencing by hand, which can't recover the
  longest tick within the window.
* **Reboots are refused while armed,** with no override (ArduPilot's
  `GCS_MAVLINK::handle_preflight_reboot` reboots armed on a force value), and a host that
  can't reboot (a simulator) answers `Unsupported`.
* **The ARK FPV reboots after its reply is out,** 100 ms later, unless it armed in the meantime, and
  into DFU through a mark in an RTC backup register that the next boot reads before any setup: it
  arms the independent watchdog and jumps to the ROM bootloader. The ROM's DFU leave never runs the
  firmware on this board, so the watchdog boots it after flashing, and `just fw-flash` writes one
  128 KB sector per dfu-util call to stay inside its window ([DFU
  finding](../findings/ark-fpv-dfu.md)). Rejected: detecting the leave at startup and resetting,
  since no instruction of the firmware runs after it; rewriting the option bytes over DFU to force a
  reset, where one wrong byte can set read protection for good; and a bootloader of our own, a
  larger piece of work than the watchdog's ~35 s wait.
* **The ARK FPV also enters DFU on a 1200-baud touch:** a host that opens its USB port at 1200
  baud and closes it, as Arduino's `arduino-cli` resets boards into their bootloaders. It needs
  no link protocol, so a host on another `PROTOCOL_VERSION` than the board, whose frames the
  board drops, can still reflash it; `just fw-flash` tries it after the link request. It is
  refused while armed, silently. Rejected: one DFU request frame frozen across versions, which
  keeps a reply but puts a permanent exception into the link's versioning and still fails when
  the link's framing breaks.
* **The ARK FPV keeps its crash record in RTC backup registers.** The panic handler writes the
  panic's location, and a `HardFault` handler the fault's stacked registers and fault status
  registers, as words (`PanicLocation::to_words`, `FaultRecord::to_words`), each record's magic
  word last, so a reset mid-write leaves none. The next boot reads them and the reset flags
  (`RCC_RSR`, the cause by `ResetCause::from_flags`) before `embassy_stm32::init`, which can reset
  the backup domain, clears them, and answers from RAM all that boot. A crash restarts the board
  once it has run 10 s; earlier it halts with red lit, so a crash at every boot doesn't loop. The
  fault handler runs on a stack of its own, so a stack overflow is recorded, not a lockup.
  Rejected: a `.uninit` RAM record, since AXI SRAM's ECC loses writes narrower than 64 bits
  across a reset and can fault on a word nothing wrote since power-on ([DFU
  finding](../findings/ark-fpv-dfu.md)); backup SRAM, which has the same ECC; a flash sector,
  whose erase and program in a fault handler take milliseconds and wear the sector; and the
  panic's message, whose formatting code costs about 20 KB of flash.
* **Param saves start at once and are followed by status.** `SaveParams` and `EraseParams`
  answer `Started` (or `RefusedArmed`, `Busy`, `Unsupported`, or `Failed` for params that can't be laid out as a record) as soon as the host takes them;
  the erase behind them takes about 2 s, past the bridge's 2 s reply timeout, so the companion
  asks `ParamStore` until its activity reads `Saved`, `Erased`, or `Failed`. `ParamStore` also
  says what the boot loaded (the record's sector and sequence, and how many params it held,
  set, didn't know, and refused). Saves are refused while armed, though a save doesn't stall
  the ARK FPV's loop ([finding](../findings/ark-fpv-flash-store.md)): none is needed in flight,
  and a refusal keeps a ground station's mid-flight edits from wearing the flash. A host with
  no store (SITL, the ARK FPV's `hil` build) answers no status and `Unsupported`. Rejected:
  replying when the save ends, which outlasts the reply timeout and holds the one request in
  flight for 2 s; MAVLink's `MAV_CMD_PREFLIGHT_STORAGE`, which QGC sends only to reset params
  to defaults, never to save (the bridge answers that reset with writes, [above](#the-bridge)).
* **A SITL host fills the report from its runner.** `lapwing_sitl::diagnostics` gives the
  flight loop one task row from `RunStats`: the average rate since priming (at 250 Hz, one
  tick in or out of the runner's 0.5 s rate window moves its rate 0.8%, most of a 1% check),
  the longest `step`, steps longer than
  the period as overruns, and the runner's resyncs as slips. It answers no crash report and a
  reboot `Unsupported`.
* **The companion asks over HTTP, through the bridge.** The pilot owns the link's companion port,
  so a client beside it (QGC flying, an agent checking health) can't speak the link itself. Its HTTP
  server, already serving QGC's metadata, sends each request and waits for the reply (2 s, one in
  flight): `GET /diagnostics/health`, `/crash`, `/raw-sensors`, `/params`, and `/log`, `POST
  /diagnostics/reboot`, `/dfu`, `/params/save`, and `/params/erase`, the reply as JSON, and a missing flight controller, a busy request, or a timeout as an
  HTTP error. A reply carries no request id, only its kind, so after a timeout a request of that
  kind waits one more timeout, or for the late reply, which is dropped; an id would need a protocol
  change for a case a 2 s timeout makes rare. `fc_diag` reads them as tables or JSON, its exit
  status the answer; with `--serial <port>` it speaks the link on the board's USB port itself, for
  when no bridge runs (`just fw-flash` asks the bridge first). `Bridge` stays pure
  (`DiagnosticsService` matches a reply to its request and times it out); `Pump` carries requests in
  and answers out over a channel to the server's thread. Rejected: a tool speaking the link directly
  as the only way, which works only with no bridge or `link_pilot` on the port; and a MAVLink
  mapping (`SYS_STATUS`, `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`) first, left until the report settles.

## Link Failsafe

A companion's link drops (late USB enumeration, brownouts, a crashed bridge), and the flight
controller, not the companion, decides what happens. `FailsafeCommander<P, F>` (core
`commanders::failsafe`) is a commander like any other, ahead of guidance. Its state
(`FailsafeState`, limits from `FailsafeConfig`):

```mermaid
stateDiagram-v2
    [*] --> Fallback: first tick
    Primary --> Fallback: stale for timeout_s (rate_stream_timeout_s on body rates)
    Fallback --> Primary: fresh for recover_after_s, fallback releases; waypoint or disarmed
    Fallback --> AwaitingSticks: same, but armed on sticks
    AwaitingSticks --> Primary: an axis moves takeover_stick_delta
    AwaitingSticks --> Fallback: stale
```

The fallback flies in `Fallback` and `AwaitingSticks`; after `land_after_s` of it over an armed
vehicle, it lands, and after `ground_disarm_after_s` it disarms a copter at rest on the ground. The
rules:

* The primary is a `LinkedCommander`, which reports `since_update_s`: time since its last valid
  message, measured on the flight controller from the `dt` it is given, so no clock sync with
  the sender is needed. It runs every tick, flying or not, so it keeps draining its queue.
* What counts as fresh is the primary's call: `LinkCommander` takes any message while it flies a
  waypoint, but only commands while it flies sticks, so a joystick stream that stops falls back
  even though the link still heartbeats.
* **Falls back** when the primary has gone `timeout_s` without a message, or was never heard: it
  starts in the fallback. The `Fallback` is engaged once per switch with the current state and
  the last command flown; `HoldCommander` latches that position and arm state, or, if that
  command was an armed land, finishes the land at the same position (as PX4 does). It latches the
  altitude apart from the horizontal position, so a vehicle without one holds its height and
  drifts with the wind until the hold lands it (below).
* **Body-rate streams fall back sooner**, after `rate_stream_timeout_s` (0.2 s): an
  `AbsoluteRate` stream that stops keeps turning the vehicle at its last rates until the
  fallback flies, where a stopped attitude stream holds an attitude and a waypoint a position.
  On the sim's quad, a 720°/s roll stream cut mid-roll turns 704° before a 1 s timeout hands
  over, 132° before 0.2 s (`lapwing-sim` `tests/failsafe.rs`, #779). PX4 and ArduPilot both fly
  the last rates until one timeout for every offboard input (PX4's `COM_OF_LOSS_T`, 1 s,
  checked in `OffboardChecks::checkAndReport`; ArduPilot Copter's `GUID_TIMEOUT`, 3 s, in
  `ModeGuided::angle_control_run`, which then levels). Rejected: zeroing the rates in the gap
  (it stops the vehicle wherever it is, inverted included, and hover thrust then drives it
  down: 49–50 m lost on the sim at 170–720°/s, against 11–30 m) and leveling with the last
  thrust after 0.1 s of gap (mixed: less rotation until level at 170 and 360°/s, 203° and 262°
  against 352° and 364°, and less height lost at 360°/s, 21 m against 30 m, but 26 m against
  11 m at 720°/s, with no altitude loop in the gap and a third control law beside the two
  commanders), and flying the last rates for 0.2 s, then leveling until the hold takes over
  at 0.5 or 1 s (worst height lost over the three rates 31 m, against 30 m). Rate sticks keep
  `timeout_s`: they are capped at the stabilizer's full-scale rates, and a ground station's
  joystick stream is slower and less regular than an offboard app's.
* **Righting:** a hold that takes over an overturned vehicle rights it with the copter loops
  it flies anyway, not a stage of its own. The attitude loop caps its rates at 220°/s (PX4's
  `MC_ROLLRATE_MAX`) instead of its everyday cap while both the tilt error and the measured
  tilt are past 60° (`AttitudeControllerConfig::righting_rate_radps`, `righting_error_rad`).
  The tilt gates it so a full stick reversal doesn't trip it (a 90° error between two 45° rolls:
  the error alone flew it at 220°/s against a 115°/s cap, `lapwing-sim` `tests/righting.rs`),
  and `validate` holds the threshold at or above the tilt the angle caps combine to (60° for
  45° caps), so a full diagonal reversal can't reach it either: with 50° caps under the
  default 60° it flew at 1.18× the cap, at 60° caps 1.81×. The error keeps a vehicle that
  tracks a setpoint far from level at the everyday cap; only a unit row of
  `rate_limits_radps` shows it, since a gate on the tilt alone passes every sim flight,
  tailsitter transitions included.
  ArduPilot's copter turns at no fixed cap (`ATC_RATE_R_MAX` 0) on a square-root law of the
  error (`AC_AttitudeControl::update_ang_vel_target_from_att_error`).

  How much it gains depends on what else turns the vehicle upright. The QuadCopterX's own fall
  does: drag acting above its center of mass turns it upright faster than either cap
  ([quadcopterx-fall-rights](../findings/quadcopterx-fall-rights.md)). On `lapwing-sim`'s
  `quadcopter_x()`, fitted to it, a hold taking over past 110° of a 170, 360, or 720°/s roll
  streamed up to 1 s (the issue's range) loses at worst 11.6 m and levels within 1.92 s,
  against 11.7 m and 1.93 s without the righting rate (`tests/quadcopter_x.rs`). Swept at
  0.05 s steps, one handover (126°) loses 2.3 m less with it but comes level 0.5 s later. A
  longer stream, past a full turn, loses more: at 360°/s for 1.25 s, handed over at 115°,
  18.0 m with the righting rate and 20.6 m without. On `quad_x`, whose drag acts through its
  center and whose
  everyday cap is 115°/s, the attitude loop alone turns it upright: a 170°/s roll handed over
  at 105–173° comes level in 1.2–2.6 s and loses 17–21 m, against 2.1–3.1 s and 23–25 m
  (#892).

  Rejected:
  - A least thrust past where the tilt boost fades (0.12, PX4's `MPC_THR_MIN`), to keep the
    mixer a motor spread to turn with upside down. On the unfitted sim it cut the worst loss
    from 28.5 to 19.9 m, but in RealFlight the QuadCopterX lost more with it: inverted it adds
    about 1.9 m/s² downward, 7.4 m and 1.83 s against main's 6.0 m and 1.00 s at 360°/s
    handed over near 113° ([#892's run table](https://github.com/wboayue/lapwing/issues/892#issuecomment-7875010793)).
    On a first fit of the sim to those runs (eight of them, before the tick-rate screen) it
    cost height in every variant swept: worst 13.2 m against 12.3 m for the rate alone.
  - A righting stage in `HoldCommander` (a third control law, and only the hold would right),
    airmode raising the motors at zero collective (it acts at any tilt), and the rate cap
    raised at any error (every large stick input turns at 220°/s).
  - Leveling in the 0.2 s gap before the hold: on the unfitted sim it lost more at every rate
    (22.8, 13.7, 19.2 m against 20.2, 10.1, 14.7 m for the hold at 0.2 s).
* **Lands a link lost for good:** once the fallback has flown an armed vehicle for
  `land_after_s` (10 s, `FS_LAND_AFTER`; 0 never lands), counted from when it took over, the
  failsafe tells it to land (`Fallback::land`), and `HoldCommander` lands at its hold point
  (level where it is, without a horizontal position); the land disarms on touchdown (below). A
  quadplane that cruised past the point flies back first
  ([land return](flight-regimes.md#land-return)). A
  copter already on the ground disarms sooner (next rule). With the 1 s `timeout_s` the descent starts 11 s after the last message. Both upstream stacks
  end a lost ground link in a land or return too, after a wait: ArduPilot Copter after
  `FS_GCS_TIMEOUT` (5 s) takes the `FS_GCS_ENABLE` action (`Copter::failsafe_gcs_on_event`;
  its land pauses 4 s before descending), PX4 after `COM_DL_LOSS_T` (10 s, the default here)
  takes `NAV_DLL_ACT`'s, holding `COM_FAIL_ACT_T` (5 s) first. The time keeps counting while
  the link is back but waits for sticks to move, so a forgotten joystick can't keep the vehicle
  up (a link back for 1 s on a hands-off joystick still lands 10 s later). A link back mid-land
  takes the vehicle back as from the hold, a waypoint at once, sticks
  once they move: the primary's command is the operator's act. ArduPilot and PX4 instead keep
  the land until a mode change (`Copter::failsafe_gcs_off_event` only announces; PX4's
  `NAV_DLL_ACT` actions clear on a mode change or disarm, not on the link's return), a mode
  change this layer has no equivalent of. Rejected: the timer in `HoldCommander`
  (`AutotuneHold` flies its own hold on a live link, and would land every run), the failsafe
  rewriting the fallback's input into a land (wrong for a fallback that isn't a waypoint hold),
  and a return to home first (no trusted home reaches the commander: `HomeTracker` lives in
  the link's publisher; [#1048](https://github.com/wboayue/lapwing/issues/1048)).
* **Disarms a copter on the ground:** a hold never lands, so no touchdown disarms a vehicle armed
  on the ground. Once the fallback has flown it armed for `ground_disarm_after_s`
  (4 s, `FS_GND_DISARM`), it disarms, held for the re-arm quiet as after a land, if it has also
  rested without a break for the touchdown hold (`FS_TD_HOLD`, 1 s): guidance reads it landed,
  its vertical speed is under `FS_TD_SPD` (0.1 m/s; an unknown one doesn't count as still), and
  its speed across the ground isn't known to reach 1.5 m/s, guidance's own landed limit
  (`DEFAULT_MAX_HORIZONTAL_MPS`, PX4's `LNDMC_XY_VEL_MAX`; an estimate with no ground speed still
  disarms). With the 1 s `timeout_s` that is 5 s after the last message, ArduPilot's
  `FS_GCS_TIMEOUT`, when its `Copter::should_disarm_on_failsafe` disarms a landed copter; PX4
  disarms one that hasn't taken off `COM_DISARM_PRFLT` (10 s) after arming, link or not. The
  application hands the reading over before each tick (`FailsafeCommander::set_landed`, through
  `CrashDisarm::update` on the board's stack), as it does the estimator failsafe's health;
  without it the vehicle stays armed.

  The rest waits for a lull in a noisy climb rate, so on an estimate the disarm can come later.
  On `FusionNav`, over 100 seeds of the sim, all disarm: with a GNSS velocity error of 0.03 m/s
  each by 5.1 s, at 0.06 m/s (the sim's default) all but 2 (12.4 s at worst), at 0.1 m/s all but
  20 (13.8 s), at 0.2 m/s all but 62 (19.2 s).

  A short dropout keeps the arm only if the link takes the vehicle back before the 4 s are up: a
  waypoint does once the link has been back for `recover_after_s`, so after a dropout under 4 s.
  Sticks left at idle, which the pilot's arm service sends, don't: the failsafe waits for them to
  move, the hold flies on, and its time counts. Nor, after sticks, does a restarted pilot that
  sends only heartbeats: the link stays stale (after a waypoint, heartbeats alone bring it back).
  Both disarm 5 s after the last message before the dropout, however short it was past
  `timeout_s`.

  The 4 s bound the hold, not a land, which disarms after its own rest (**Landing**, below): a
  copter on the ground disarms 1 s after `FS_LAND_AFTER` starts the land, though `FS_GND_DISARM` is
  longer, and one whose link drops during a land there disarms once it has rested for 1 s of the
  land.

  Both conditions are needed. Guidance reads a copter at or below the height it last stood at as
  landed when the fallback takes over from an idle throttle, even hundreds of meters up over a
  valley, until its sink shows it flies: for up to 0.10 s on the sim
  ([#1067](https://github.com/wboayue/lapwing/issues/1067)). While guidance kept that reading for
  up to 6.8 s, the rest alone kept the copter armed: it falls, and was at rest for 0.072 s at most
  of the 1 s, over 1,344 rows of four quads (weak motors, updrafts to 10 m/s, ground speed known
  or not).

  **Copters only.** A vehicle with a wing hands over nothing and stays armed on the ground after
  a lost link ([#1069](https://github.com/wboayue/lapwing/issues/1069)). A wing can hold it level
  in rising air, which looks like rest, so only guidance's reading would keep it armed there.

  Rejected ([#1047](https://github.com/wboayue/lapwing/issues/1047)):
  - Guidance's reading and the 4 s, without the rest: 92 of the 1,344 copter rows disarm in the
    air, at 280 m or more.
  - The reading as the fallback takes over, as ArduPilot disarms at once: 9 of 79 rows disarm in
    the air (a throttle chopped in a hover under 1 m, on a `timeout_s` of 0.2 s or less), and any
    dropout past the timeout ends the arm.
  - Rest without the reading: every hover disarms (45 of the 79 rows).
  - The touchdown detector without its descent, on the fallback's land: 12 s, and never with
    `FS_LAND_AFTER` 0.
  - `FlightLoop` pushing the reading through a `Commander` method: a wider trait, and a wrapper
    that forgets to forward it fails as silently as a missed hand-off.
* **Params:** `FailsafeConfig` is `FS_` params (`FS_TIMEOUT`, `FS_RATE_TIMEOUT`, `FS_RECOVER`,
  `FS_STICK_DELTA`, `FS_TD_SPD`, `FS_TD_HOLD`, `FS_REARM_QUIET`, `FS_LAND_AFTER`,
  `FS_GND_DISARM`). `FailsafeCommander` serves them through `Commander::params`, which a wrapping
  commander forwards, and `FlightLoop` lists them after its guidance's and stabilizer's.
* **Returns** only after the primary has been fresh for `recover_after_s` without a break, and
  the fallback allows it (`can_release`; `HoldCommander` always does, mid-land included).
* **Arming:** the fallback may keep the vehicle armed or disarm it but never arms it; a fresh
  primary's disarm is always honored, even during recovery. At the handover back, the primary's
  latched arm is synced to the vehicle's (`LinkedCommander::sync_arm`), so an arm request made
  while the fallback flew, which a ground station has already seen fail, doesn't arm the vehicle
  later; a new request does.
* **Regime:** a link requests a regime with `Control::Regime`, latched like `Arm`, not with each
  command's `regime`: setpoint streams (a joystick, an offboard app) then can't transition the
  vehicle as a side effect, and a ground station's transition needs no input to resend. At the
  handover back, the primary's regime is synced to the fallback's (`sync_regime`; a hold flies
  copter), so a VTOL the hold brought back to a hover stays there until a new request.
* **Sticks after a hold:** to an armed vehicle, a stick input takes over only once an axis moves
  `takeover_stick_delta` from where it was at recovery, so a forgotten joystick at low throttle
  can't drop the vehicle out of a hold; a waypoint, or anything to a disarmed vehicle, takes over
  at once. Stopping an external commander from arming at all waits for a pilot arm source (RC,
  [#134](https://github.com/wboayue/lapwing/issues/134)).
* The state reaches telemetry through `Commander::failsafe` → `TelemetryRecord::failsafe`
  (`Primary`, `Fallback`, or `AwaitingSticks`); the link heartbeat's `link_ok` is `false` while
  the fallback flies, and each change, the fallback's hold turning into a land, and a disarm while
  it flies, is announced once as status text, which the bridge shows in QGC (`STATUSTEXT`).
* **Landing:** while an armed `ControlInput::Land` flies, from the primary or the fallback, the
  failsafe disarms on touchdown and syncs the primary's arm. Guidance tells it the touchdown where
  guidance has a check of its own, as copter guidance does (**A copter's land pushes**, below); a
  `TouchdownDetector`, which goes by the climb rate alone, stands in where it has none. Both are
  read here, not in the primary, because the primary runs every tick even while the fallback flies:
  a hold that follows the land's descent would read as touchdown and disarm the vehicle in the air
  once the link returned. A land that carries on across a handover keeps what it has read; any
  interruption (a hold, a disarm, another input) starts it over.

  <a id="land-push"></a>**A copter's land pushes to tell the ground**
  ([#1125](https://github.com/wboayue/lapwing/issues/1125),
  [#1079](https://github.com/wboayue/lapwing/issues/1079),
  [#937](https://github.com/wboayue/lapwing/issues/937)). The climb rate alone tells it badly both ways. An
  estimate that reads a sink on the ground, as after a touch leaning into the wind, keeps a landed
  copter armed for tens of seconds; a descent that starts gently, or meets rising air, stops sinking
  for 1 s in the air and is disarmed there. So once a land has flown under 0.6 of hover thrust,
  climbing or sinking under 1 m/s and accelerating under 1 m/s² (low-passed), for 0.5 s, guidance adds
  0.3 of hover thrust for 0.3 s (`LandPushConfig`, `GUID_PUSH*`). In free air that changes the climb
  rate by 0.88 m/s; on the ground the rest of the weight holds the copter. Under 0.2 of that, twice in a
  row, is the ground. It compares two climb rates 0.3 s apart, so a steady error cancels. A land
  disarms about 1.9 s after touchdown.

  It is the quadplane's [ground check](#ground-check) with its own idea of still, and shares its push
  cycle (`GroundPush`). Guidance adds the thrust and reads the answer
  (`Guidance::touched_down`); the application hands it to both failsafes before each tick
  (`set_touched_down`, or `CrashDisarm::update`). Without the hand-off the detector decides, as it does
  for a vehicle with a wing, for a copter whose thrust floor (`GUID_THR_MIN`) is 0.6 of hover thrust or
  more, which never flies little enough to push, for `WaypointFollower`, and for the simulators' autotune land, which so
  keep its faults ([#1102](https://github.com/wboayue/lapwing/issues/1102)).

  Measured on the sim's five multirotors, disarmed on the pushes and on the climb rate alone:

  | Lands | | In the air | Over 2.1 s after touchdown | Over 15 s | Worst |
  |---|---|---|---|---|---|
  | 960 from 3 m, ground up to 1 m higher than known, 0 and 6 m/s of wind, on `FusionNav` | pushes | 0 | 0 | 0 | 1.9 s |
  | | climb rate | 0 | 356 | 4 | 42 s |
  | 960 from a low waypoint, the same | pushes | 0 | 17 | 2 | 17.8 s |
  | | climb rate | 0 | 424 | 19 | 67 s, and 2 never |
  | 100 with a 0.2 m/s GNSS velocity error | pushes | 0 | 0 | 0 | 1.9 s |
  | | climb rate | 0 | 35 | 0 | 4.3 s |
  | 9,600 gentle, after a throttle chop, or in updrafts to 20 m/s, touchdown hold 1 s and 0.2 s | pushes | 0 | 212 | 16 | 26.7 s |
  | | climb rate | 2,790 | 39 | 8 | 21.9 s |

  The slow ones wait for a climb rate that reads under 1 m/s, or for a thrust that comes down. In
  steady rising air to 15 m/s with a gust, the pushes disarmed none of the 4,200 lands they were set on
  in the air, and 2 of 25,200 with new gusts: both had landed, and a gust up during the pushes lifted
  them 0.05 and 0.21 m as they disarmed. The climb rate disarms before such a gust, and none in the
  air. The pushes leave more landed copters armed at the end, about 350 of each 4,200 against 245: the
  air goes on holding them light. The limits are
  the motors' lag and the hover thrust ([`LandPushConfig`](../../crates/lapwing/src/guidance/copter/land_push.rs)).

  Rejected: ArduCopter's conditions without a push (low thrust, under 1 m/s, a small acceleration, for
  1 s, `Copter::update_land_detector`), which disarm in the air in 332 of 600 lands in updrafts of 8 to
  20 m/s; one push, which a gust cancels in 72 of 4,200; and keeping the 1 s detector beside the pushes
  for a sooner disarm, which keeps its disarms in the air.

  The detector needs a descent first, so a land that starts on the ground, asked for there or
  begun by either failsafe, never reads as touched down on it
  ([#1066](https://github.com/wboayue/lapwing/issues/1066)). A copter in a land is therefore also
  down once it has rested without a break for `FS_TD_HOLD` since the land started, the rest
  **Disarms a copter on the ground** uses: 1 s, as ArduCopter (`LAND_DETECTOR_TRIGGER_SEC`) and
  PX4 (`MulticopterLandDetector`) wait. The estimator failsafe reads its land the same way
  (`EstimatorFailsafe::set_landed`). On the sim's `quad_x` a land on the ground disarms 1.0 s after
  it starts; on an estimate settled for 40 s, 100 seeds each, so do all on `ComplementaryFilter`,
  and all but 1 on `FusionNav` (2.0 s, its climb rate noisy). Soon after boot the climb rate is
  still settling, which delays the disarm but never prevents it: with the land 0.2 s after arming,
  `ComplementaryFilter` waits past 1.1 s on up to 18 seeds in 100 armed 3 to 6 s after boot (3.9 s
  at worst) and on none from 8 s; `FusionNav` on up to 18 in 100 armed 2 to 6 s after boot (5.8 s
  at worst), 4 at 12 s, and none at 20 s. With the pushes such a land disarms on whichever comes
  first. Neither reading replaces the other: the pushes and the detector disarm a vehicle that
  slides, or that guidance reads as landed later, and the rest one that never sank. Rejected: the detector without its descent (a land whose descent speeds up at 0.05 m/s²,
  `GUID_DESC_ACC`, disarms 5 m up), and guidance's reading without the 1 s (a throttle chopped
  for one tick before the land disarms 0.6 m up). A vehicle with a wing hands over no reading and
  stays armed in such a land ([#1069](https://github.com/wboayue/lapwing/issues/1069)).

  A wing can also stop the descent in the air, with the rotors landing the vehicle: in rising
  air, or in the back transition even in calm. While guidance says the
  [wing may carry it](../glossary.md#wing-may-carry), a stop doesn't count and the descent is
  remembered, so the vehicle disarms `FS_TD_HOLD` after the wing lets go
  ([#1068](https://github.com/wboayue/lapwing/issues/1068)). The application hands the flag over
  before each tick (`set_wing_may_carry` on both failsafes, or `CrashDisarm::update`); guidance
  keeps its own touchdown reading by the same flag, or the lift rotors idle in the air (but for a
  [land return](flight-regimes.md#land-return), which only the failsafes need told). PX4's
  `VtolLandDetector::_get_landed_state` never reads an armed vehicle landed in fixed-wing flight,
  and otherwise takes the multicopter's reading; ArduPilot's `QuadPlane::check_land_complete`
  waits for the motors at their lower limit for 5 s and the height within `Q_LAND_ALTCHG` (0.2 m)
  for 4 s.
  Neither looks at airspeed.

  Measured with the link lost in cruise on the sim's `quadplane`, 2,016 rows of 0–16 m/s of
  headwind and 0–3 m/s updrafts: without the flag 598 disarm in the air, 52 of them with no
  updraft; with it none, on half the hold too, nor any of 384 `alia250` rows (11 without). The
  tailsitters disarm in the air in none either way, but by a smaller margin: on half the hold 30
  of 2,016 `tailsitter` rows and 2 of `explora`'s do, just after the rotors take over, where the
  flag is down. The airspeed limit holds at 0.6 of `TRAN_ASPD_MIN`, on half the hold too,
  and fails at 0.8 (17 rows), so it is half; at 0.4 it leaves 1,680 of the 2,016 armed on the
  ground, against 732. Rejected: the flag outside copter
  flight alone, since rising air holds the vehicle level in a hover too (405 rows); and reading an unknown
  airspeed as no wind once the vehicle has flown on its wing, which disarms 361 rows in the air on
  a sensor that dies with the link. One that never left hover flies as if it had no wing, but for
  its land.

  <a id="ground-check"></a>**Without an airspeed, a push tells the ground**
  ([#1098](https://github.com/wboayue/lapwing/issues/1098)). A vehicle held up by its wing in rising
  air, its rotors stopped, reads just as one on the ground: still, level, no thrust. So on a true
  land (over its point, not on its way back there) at an unknown airspeed, `GroundCheck` waits until
  the vehicle has been still for 0.5 s and adds 0.3 of hover thrust for 0.3 s. In free air that
  changes the climb rate by 0.88 m/s; under 0.1 of that, twice in a row, is the ground. Until then
  `wing_may_carry` is `true`, so both failsafes and guidance's own ground reading wait. A sensor
  lost in cruise lands the same way.

  It lives in guidance, beside the flag it answers and the thrust it adds, and on the flight
  controller, since a lost link lands with no companion. It reads the change of climb rate, not the
  acceleration: the two tell the ground as well, and every estimate has a climb rate.

  Measured on `FusionNav` over 0–12 m/s of headwind and 0–2 m/s of updraft, 1,120 flights of the sim's
  `quadplane` a row, with the updraft from the start or rising partway down:

  | Brought down by | Updraft | Disarm over 0.1 m up, without the check | With it |
  |---|---|---|---|
  | A land | From the start | 52 | 0 |
  | A lost link | From the start | 68 | 0 |
  | A land | Partway down | 75 | 0 |
  | A lost link | Partway down | 82 | 0 |

  In the third row the air starts to rise 0.5 to 5.2 s into the land, before it is over. Of those still
  armed on the ground in it, some are carried off again, up to 19 m (3.7 m without the check).

  Nor does any flown on the true state (65 of 4,480 without), nor any `alia250` flight, which has
  none without the check either. In level wind of 0–12 m/s every one disarms on the ground by
  itself, 2.64 s after touchdown by the median and 4.21 s at most (1.03 and 2.60 without), and none
  leaves the ground. A sensor lost in cruise, 288 flights of both airframes: none disarmed by
  itself, now 254 do; the other 34 hang in rising air or stay armed on the ground in it. A program
  that doesn't hand the flag over disarms at the 1 s hold, before the check's answer, and none of
  560 in the air (35 without the check): each push moves the vehicle before the hold is up. Pushes
  that never answer leave the vehicle armed: over 60 vehicle-minutes on the ground, a push each 0.8
  s, nothing winds up. The `quadplane` rests, its integrals held, but for a second or two, 5 times,
  when the estimate's noise breaks the rest and the land asks for up to 12° of tilt and full moment.
  The `alia250` rests for as little as 29% of its first minute, asking for little meanwhile (2.1° of
  tilt, 0.15 of the moment), and for nearly all of it after.

  The cost is about 1.6 s more on the ground with the rotors live, and in gusts a hop: in turbulence of
  1 m/s RMS over 10–12 m/s of level wind, 53 of 384 flights leave the ground by over 0.1 m, 1.10 m at
  most (8 and 0.35 m without the check), and the slowest disarms 11.4 s after touchdown.

  Rejected, on the sim's 96 worst lands unless said:

  - **A 0.2 s push, 0.2 of free as the limit.** Lift rotors with 0.15 s of lag, which X-Plane's Alia
    has (0.17 s), disarm in the air in 25, and a `GUID_ALT_HOVER` at half the true thrust in 18; now
    none in either (2 of 2,021 at half thrust in a wider sweep).
  - **Ending a push as soon as the vehicle rises.** In that turbulence it hops less often (33 of
    384) but as high (1.10 m), and on gear at 2 Hz (damping 0.3) all 16 stay armed, where now none does.
  - **Judging by the acceleration.** As good, and a state without one would need its own rule.
  - **Starting the count of pushes over at any jolt.** On gear at 3 Hz with little damping (0.1) all 16
    stay armed (with a 0.2 s push); counting on through one under 0.2 m/s, all 16 disarm.
  - **One push.** A gust can cancel it: 13 of 107 in turbulence.
  - **Cutting thrust instead**, as the estimator failsafe's descent does: the rotors are already
    stopped where the wing holds the vehicle.

  <a id="ground-check-position-lost"></a>**With the position lost too**
  ([#1123](https://github.com/wboayue/lapwing/issues/1123)), the check doesn't know the speed across.
  It counts only a speed it knows as moving: an unknown one says neither, and the pushes alone
  answer. Read as moving, as it was, it kept every push from starting, and the vehicle stood armed
  on the ground for good. ArduPilot's quadplane land detector (`QuadPlane::land_detector`) reads no
  horizontal speed at all, only rotors at their lower limit and a steady height. PX4's multicopter
  one, which its VTOLs use in hover, sets horizontal movement aside while the horizontal velocity is
  invalid (`MulticopterLandDetector::_get_ground_contact_state`).

  Each such push lasts 0.45 s (`GNDCHK_LOST_S`), not 0.3: a vehicle with no position flies level
  instead of leaning into the wind, so its wing takes back more of a push, and on slow lift rotors
  pushes of 0.3 s read a flying vehicle as on the ground. A push starts long, or becomes long, with
  the first unknown speed in it. One whose speed is known throughout is as before.

  Lands of the sim's `quadplane` in 6–12 m/s of headwind and 1–1.5 m/s of updraft, 480 a cell, the
  position and velocity across lost from 1 s before the land to 5 s into it, disarmed over 0.1 m up:

  | Lift rotors' lag | Speed known | Lost, pushes of 0.3 s | Lost, 0.45 s |
  |---|---|---|---|
  | 0.05 s, as modeled, to 0.2 s | 0 | 0 | 0 |
  | 0.25 s | 0 | 64 | 0 |
  | 0.3 s | 9 | 186 | 0 |
  | 0.4 s | 54 | 223 | 4 (15 on other seeds) |
  | 0.5 s | 52 | 221 | 97 |

  As modeled, over 9,600 lands and lost links in 4–12 m/s of headwind and 0.5–1.5 m/s of updraft, with
  the estimate withheld or `FusionNav`'s GNSS cut, 6 of 25,701 pushes in the air read as ground, and none disarmed.
  Rejected, at 0.3 s of lag, 96 lands each with pushes of 0.3 s: three in a row instead of two (37
  disarm in the air), watching for 0.3 s after a push (15), and starting over at any jolt (14).
  Pushes of 0.6 s disarm none up to 0.5 s of lag, but leave more vehicles armed on the ground in
  turbulence (77 of 540, against 67) and disarm 0.3 s later.

  From a 30 m hover in calm air and 6 m/s, `quadplane` and `alia250` disarm in all 240 flights,
  2.9 s after touchdown by the median and 6.7 s at most (7.0 s on other seeds); none did before. Without GNSS the
  estimate's climb rate can drift past what counts as still, and the disarm waits for it: up to
  39 s in level wind of 8–12 m/s, and 72 s for an `alia250` that loses its position in cruise.

  The table's thrust curve and hover thrust are right. With the curve left linear the lost lands
  disarm in the air from 0.1 s of lag (18 of 480; 221 at 0.2 s), as known ones do (29 and 41)
  ([tuning guide](../tuning/quadplane.md#the-ground-check)).

  A missed reading isn't a failed sensor, so the last airspeed stands in for `TRAN_ASPD_HOLD`
  (0.25 s, ArduPilot's age limit for a CAN airspeed sample). Read as unknown, one missed tick each
  0.5 s restarts the stopped second for good: all 2,016 rows stay armed after touchdown, against
  732 with a sensor that works, and 732 with the hold. In the air a sensor that dies on a low
  reading reads as calm for the hold, so it is a quarter of `FS_TD_HOLD`. None of the 2,016 rows
  disarms in the air with the sensor dying as it first reads low, as the airspeed rises back
  through the limit, or 0.75 s into a stop, nor do 2,808 with a short 8 m/s gust. With it dying as
  the airspeed rises, none does on holds up to 1.5 s, and 2 do on 3 s (9 of the 2,808), so the
  param stops at 1 s. A negative reading counts as missing, not as 0: airspeed is a magnitude, so
  one is noise, which the hold bridges, or a forward-only sensor with the wind behind it, which 0
  would hide.

  The cost is a land in wind: a quadplane down in a steady wind above half its
  `TRAN_ASPD_MIN` stays armed, its lift rotors turning, until the wind drops or someone disarms
  it ([pilot](pilot.md): `POST /disarm?force=drop`, or QGC's Emergency Stop), and so does one
  whose airspeed sensor froze at cruise airspeed. A vehicle armed on the ground costs a
  person's act; one disarmed in the air is lost
  ([#1082](https://github.com/wboayue/lapwing/issues/1082) is for evidence of the ground that a
  wing can't imitate). An airspeed sensor stuck at 0 reads as no wind,
  and still disarms in the air
  ([#1081](https://github.com/wboayue/lapwing/issues/1081)).

  After the touchdown the vehicle stays disarmed until the primary's arm
  request has stayed dropped for `rearm_quiet_s` (1 s, `FS_REARM_QUIET`) and comes back: a
  request is the primary's `arm` on a tick, whichever commander flies; one before then is
  refused, synced away, and starts the quiet over, so a companion repeating `Arm(true)` can't
  re-arm the landed vehicle ([#933](https://github.com/wboayue/lapwing/issues/933)). A disarm
  counts as quiet, the fallback's arm state never counts, and a link that comes back after the
  quiet still asking to arm makes a new request and arms. The rationale is the estimator
  failsafe's ([flight loop](flight-loop.md#estimator-failsafe)).

Estimator-health failsafes are [#66](https://github.com/wboayue/lapwing/issues/66).
