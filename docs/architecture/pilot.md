Part of the [architecture overview](../../architecture.md).

## Pilot

The link has one peer, so one companion program owns it: the pilot (`lapwing-pilot`). It hosts
every companion job on the link as a `Service` in one process: the MAVLink bridge, the mission
service, and the arm service today, planners ([#772](https://github.com/wboayue/lapwing/issues/772)) planned. A
`Hub` reads the link, writes the flight log, hands every downlink to every service, and steps each
in turn on one thread; a service does its own I/O without blocking, and a slow job (vision) runs on
its own thread behind a channel its service polls. A step-polled service on one thread keeps the hub
deterministic and its tests free of threads, as the bridge's `Bridge`/`Pump` split already did for
translation.

* **One active source commands.** Only the active service's `Uplink::Control` (the link
  heartbeat, commands, arm, regime) reaches the flight controller; params, autotune, and
  diagnostics pass from any. The heartbeat rides with the control on purpose: the flight
  controller's link stays fresh only while the source flying it is alive, so a quiet source
  (QGC closed, a mission service stopped) ends in the flight controller's failsafe, not in a
  vehicle flying on another service's heartbeat. A switch is an event.
* **A service claims control; the default takes it back.** The bridge is the default source; the
  mission service claims control while a mission commands the vehicle (flying, paused, or holding at
  a plan's end) and the vehicle is armed, after a start the ground station or an agent sent, and
  while an agent's start arms it; the arm service, below it, while it arms, holds, or disarms the
  vehicle for an agent. The hub re-picks
  after each service steps, so a ground station taking over (a stick moved on purpose, an offboard
  setpoint, a command) stops the mission, releases the arm service's hold, and its own command
  goes out in that pass. A service that stops being the active source is told
  (`Service::control_lost`), so one that sends control only while it holds it (the arm service's
  idle command) stops before a later claim could send it to a vehicle another source flies. A fixed priority
  list was rejected: the mission must yield to a deliberate act, not to QGC's virtual joystick
  streaming centered sticks, and only the bridge can tell them apart.
* **An agent drives it unattended.** One command (`just pilot`), `GET /status` and
  `GET /events?since=<seq>` on the bridge's HTTP server (polled: the server answers one
  connection at a time, so a held-open stream would block diagnostics), `--json` events on
  stdout, and SIGTERM, which flushes the flight log and sends nothing more, never a disarm: the
  flight controller's failsafe takes over. A crash disarm is an event (`crashed`) and a
  `/status` field, so a run watching for the end of a flight sees it as such. Exit codes: the
  crate README.
* **An agent flies a mission without a ground station.** `POST /mission` takes QGC's plan file,
  each item read as the same `MISSION_ITEM_INT` an upload carries, so both paths share one set of
  checks; `POST /mission/{start,pause,continue,clear}` do what QGC's commands do. With no ground
  station to arm, an agent's start arms a disarmed vehicle, as ArduCopter's `AUTO_OPTIONS`
  "Allow Arming" lets a start in Auto (`ModeAuto::allows_arming`): the mission claims control at
  once, so its heartbeat keeps the link fresh while it asks, and stops if the vehicle isn't armed
  within 5 s. After a land touches down, the flight controller refuses arm requests until none
  has come for `FS_REARM_QUIET` (1 s; [link failsafe](link.md#link-failsafe), **Landing**), and
  each refused one restarts that quiet: a start within it repeats its arm for the 5 s and stops
  unarmed, and a start after it arms.
* **An agent arms with no ground station.** `POST /arm` and `POST /disarm`, as MAVSDK's `Action`
  plugin offers arm and disarm apart from a mission, go through the arm service, which is the
  source that heartbeats the armed vehicle: it asks the flight controller's health first (its
  blockers refuse the arm at once, nothing sent; the link has no arm ack, so the blockers come
  from `HealthReport`), then sends a heartbeat, an arm, and a neutral command (level, zero
  throttle) every 100 ms until the heartbeat shows the vehicle armed, and holds it there, at
  idle, for `hold_s` (120 s by default, an hour at most), then disarms it: a deadman for an agent
  that stopped. The heartbeats come first because the flight controller's `FailsafeCommander`
  hands over from its fallback only after 1 s of a fresh link and drops an arm latched before,
  and the command because a link that has flown a stream (QGC's sticks) stays fresh only on
  commands. The hold ends on the flight controller disarming or going quiet, a ground station
  taking over, or a mission's claim. A disarm is refused while guidance reads the vehicle in the
  air, as ArduCopter's `AP_Arming_Copter::disarm` and PX4's `Commander::disarm` refuse a ground
  station's unless forced; only altitude-hold, waypoint, and land flight read the ground, so in
  attitude or rate flight a disarm goes through, as the bridge passes QGC's.
  `POST /disarm?force=drop` disarms regardless, stopping a mission that commands the vehicle, as
  QGC's disarm does: a quadplane landed in wind stays armed with its reading in the air
  ([link failsafe](link.md#link-failsafe), **Landing**), and its mission, waiting for the disarm,
  holds control. The value names what it does to a vehicle in the air, and any other query is
  `400`: `force=1` or `force=true`, which a script adds without thinking, was rejected, as were a
  second route (two disarms to keep apart) and a confirmation round trip (an agent would answer
  its own). An arm route with no holder was rejected: no source would heartbeat
  the armed vehicle, and every armed bench would run in the flight controller's link failsafe.
  So was the bridge heartbeating the flight controller with no ground station while an HTTP arm
  stands: "QGC gone, failsafe" would then hold only sometimes. A hold with no end was rejected
  for the deadman, and an arm ack carrying the blockers for a link change (a `PROTOCOL_VERSION`
  bump and firmware flash) the health request already covers.

A router with one process per job, as `mavlink-router` serves MAVLink clients
(`Mainloop::route_msg` writes a message to each endpoint whose `Endpoint::accept_msg` has seen
its target system and component) and Rpanion-server runs its logger and video beside it, was
rejected: routing needs addresses in every message, which the native link doesn't carry, and
command ownership split across processes needs a protocol of its own. One process hosting
services, as MAVSDK's `mavsdk_server` hosts its plugins (`GrpcServer::run` registers each
plugin's service over one `Mavsdk` connection), needs neither; a later process that wants the
vehicle talks to the pilot's HTTP routes.

## A framework for composing pilots (planned)

Planned in [#868](https://github.com/wboayue/lapwing/issues/868); nothing in this section
is built yet. Today's program fixes its one composition in `run::serve`, and the crate depends on
the bridge, so no pilot runs without MAVLink and services share nothing but the link. The pilot
becomes a framework for in-process tasks, and `just pilot` one composition of it. An operator
composes their own pilot: with or without the MAVLink bridge, with a mission task, a planner, a
vision task, or a task of their own.

The model is components with typed ports wired in one place, as NASA's F´ composes flight
software, rather than ROS's global topics: the wiring of a pilot reads in one file and the
compiler checks it. From elsewhere it takes ROS's keep-last queues and its split of streams,
services, and actions; supervision from Erlang/OTP; and command arbitration as framework code,
since which source flies the vehicle is the pilot's main safety property. The upstream behavior
behind each is cited in [#868](https://github.com/wboayue/lapwing/issues/868)'s
investigation once checked in source.

### Roles

* **The framework** (`lapwing-pilot`) owns what every pilot needs and no task may bypass:
  the link, the flight log, the active-source gate, supervision, events and status, the HTTP
  server and diagnostics, signals, exit codes, and the run loop. It depends on the link crate
  only, never on the bridge.
* **A task** does one job: the ground station (`gcs`, from the bridge crate), missions,
  a planner, vision.
* **A pilot** is a `main` that adds tasks, wires their ports, and names the active source. The
  stock pilot, run by `just pilot`, is one such `main` in a package of its own composing the
  framework and the bridge.

### Tasks

A task, today's `Service` renamed, has a name and typed ports, its inputs and outputs, declared
as fields. Each step it reads its inputs, writes its outputs, and answers whether whatever drives
it is alive. It never names another task: what feeds it is the composition's choice, so a planner
is tested with its inputs fed by hand and deployed fed by vision.

One trait serves two placements, chosen when the pilot is composed, not by the task:

* **Inline** (the default; close to F´'s queued component, to be confirmed in
  [#868](https://github.com/wboayue/lapwing/issues/868)): stepped on the hub's thread, in
  the order added. Deterministic, and tested by stepping, with no threads. An inline task never
  blocks.
* **On a thread** (F´'s active component, likewise): the framework runs the task on a thread of
  its own at a rate the composition sets, and carries its ports across through channels. Work that
  blocks or takes long (vision inference, file or network I/O) goes here. The task's code doesn't
  change, so it is tested inline and deployed threaded.

### Ports and wiring

The composition connects an output to inputs of the same type
(`pilot.connect(&vision.detections, &planner.obstacles)`); a mismatch fails to compile, and an
input left unconnected is an error when the pilot starts. One output may feed many inputs. Data
flow is the list of `connect` calls, so a reviewer sees what feeds the planner without searching
every task, and `GET /status` lists the wiring with each connection's counters.

A port carries one of three kinds of interaction, each typed:

* **Stream:** values flowing one way (detections, vehicle state). Each input keeps its latest N
  and drops the oldest past that, counting the drops, which `GET /status` shows; or it keeps the
  latest value alone, for state. Nothing grows without bound.
* **Request:** a question with one answer (read or set a param). The answer arrives in a later
  pass; nothing waits for it.
* **Goal:** a job that runs over time with progress, a result, and a cancel (fly a mission, run
  an autotune). The framework serves each goal a task exposes over HTTP in one shape (start,
  progress, cancel, result), so an agent drives every long job the same way.

Delivery rules for all three:

* **Next pass.** A message an inline task writes in one pass reaches inline inputs in the next,
  so the order tasks were added never changes what they see.
* **Cloned per input.** Each input gets its own copy; a large message (a camera frame) travels as
  an `Arc`, so the copy is a reference count.

The framework has ports of its own: the flight controller's downlink (a stream out), the uplink (a
stream in, through the active-source gate, which knows each message's sender), and events. A task
never holds the link.

### Supervision

Each task has a policy for when it panics, set in the composition. A task that isn't alive is
not a failure (the `gcs` task with QGC closed): it stays running, and only as the active source
does its silence matter, through the failsafe.

* **Stop** (the default): the task stops, an event says why, and `GET /status` shows it stopped;
  the other tasks run on.
* **Restart,** up to a count in a window, then stop: for a task that isn't the active source
  (vision, a logger).

The active source is never restarted: a restart would resume control nobody chose. It stops, the
flight controller's failsafe flies, and an operator or agent chooses the next source.

### Record and replay

Planned in [#870](https://github.com/wboayue/lapwing/issues/870), after the ports.
The framework can record every message on every connection, with its pass and time, beside the
flight log. Replaying feeds one task the inputs it saw and compares its outputs with the ones
recorded: an inline task replays exactly, and a threaded one sees the same inputs it saw live.
A planner's decision in flight is reproduced offline, and an agent judges a change to a task by
replaying a recorded run through it.

### Invariants

No composition can break these; they live in framework code tasks can't reach:

* One owner of the link, the framework.
* `Uplink::Control` reaches the flight controller only from the active source, and the link
  heartbeat rides with it, so the flight controller's failsafe flies when the active source goes
  quiet.
* A task that panics or goes quiet reads as not alive; as the active source, its control stops and
  the failsafe flies. The framework catches a task's panic (`catch_unwind`; the companion's build
  profile must unwind, not abort) and applies its policy ([Supervision](#supervision)). A threaded
  task that stalls stalls only its thread. An inline task that blocks stalls the hub, and with it
  every task and the heartbeat: the flight controller's failsafe flies. Nothing can enforce that
  an inline task never blocks, which is why blocking work goes on a thread.
* Stopping sends the flight controller nothing, never a disarm; the exit codes stay as the crate
  README documents them.

### What leaves the bridge

A pilot without MAVLink still needs the HTTP server, the flight controller's diagnostics, and
rate-limited error reports, so these move from the bridge into the framework: `http` and its
`Routes` (each task adds its own), the `/diagnostics/*` routes, and `ErrorReport`. The bridge keeps
MAVLink translation and its own options, and becomes a crate that depends on the framework and
exports the `gcs` task. Mission storage, kept today in the bridge's `MissionList` (or a host's
`Missions`), becomes a mission task's state; the bridge translates the MAVLink mission protocol to
and from that task's ports ([#350](https://github.com/wboayue/lapwing/issues/350)). The
plan's item type, today `lapwing-mavlink`'s `MissionItem`, moves to a crate with no MAVLink
dependency that the mission task and the bridge share, and `lapwing-mavlink` converts
`MISSION_ITEM_INT` to and from it: a headless pilot can't depend on `mavlink`.

### Without a ground station

`gcs` is optional, and any task can take its place as the active source; the framework gives it
no special role. A pilot without it still has to do what QGC does today:

* **Something else arms and commands.** A pilot with no active source leaves the flight
  controller in its link failsafe: safe, but it can't fly. A headless pilot makes another task
  active, typically a mission task an agent drives over HTTP.
* **Params and autotune over HTTP.** In the pilot today they reach the flight controller only
  through QGC. The framework serves them as its own requests and goals over HTTP (read and set a
  param; an autotune as a goal), sending the link's param and autotune requests, which pass the
  active-source gate from any task.
* **The arm policy names no source.** Whether the link may arm the vehicle is the flight
  controller's call, the same whichever task sends the arm. Today the link arms from disarmed
  whatever source sends it, with the flight controller's arm checks still applying; planned in
  [#231](https://github.com/wboayue/lapwing/issues/231): with external arming off, only the
  transmitter arms from disarmed.

### Composing a pilot

A pilot is a `main`. A sketch of the stock pilot, with names to be settled in
[#868](https://github.com/wboayue/lapwing/issues/868):

```rust
let mut pilot = Pilot::builder(link).log(args.log).http(args.http_bind);
let gcs = pilot.task(lapwing_bridge::Gcs::start(&args.bridge)?);
pilot.connect(&pilot.downlink(), &gcs.downlink);
pilot.connect(&gcs.uplink, &pilot.uplink());
pilot.active(&gcs);
pilot.run() // until SIGTERM; returns the exit code
```

Three compositions ship as examples, with the how-to in the pilot README:

* **Stock:** the `gcs` task, active: QGC flies the vehicle (today's `just pilot`).
* **Headless:** a mission task, active, and no bridge: an agent posts a plan over HTTP and the
  pilot flies it, with no MAVLink in the build.
* **Ground station, planner, and vision:** `gcs`, a planner, and a vision task on its own thread
  whose detections are wired to the planner; the active source switched between `gcs` and the
  planner over HTTP.

### Rejected

* **ROS's global topics:** any task may publish or subscribe to any name, so a pilot's data flow
  lives in every task and shows only at run time, and topics carry no notion of which source
  commands (ROS leaves that to add-ons such as `twist_mux`). Explicit wiring keeps both in the
  composition.
* **ROS 2 itself:** its intra-process path skips DDS, but the DDS middleware and its runtime
  still come with the build, with a C++ toolchain on the companion, for tasks that live in one
  process (to be confirmed in [#868](https://github.com/wboayue/lapwing/issues/868)).
* **Actors addressing each other** (OTP, `ractor`): a sender naming its receiver couples tasks
  the way wiring avoids, and fanning out a stream to many readers is clumsy. OTP's supervision is
  taken, its addressing isn't.
* **Arbitration by priority** (a mux handing control to the highest-priority live source): it
  can hand the vehicle to a source nobody chose. The active source changes only when asked, and
  each change is an event.
* **An async runtime (tokio):** stepping on one thread keeps tasks deterministic and tested
  without threads, and an async runtime would make every task and dependency async to gain
  little; the companion's I/O is a few sockets and a serial port, polled without blocking.
* **Separate processes per job:** rejected above, for the pilot as a whole.
* **Loading tasks at run time** (plugins, a config file naming tasks): composition is Rust code,
  checked by the compiler, until a need appears.
