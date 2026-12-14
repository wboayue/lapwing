Part of the [architecture overview](../../architecture.md).

## Pilot

The link has one peer, so one companion program owns it: the pilot (`stable-flight-pilot`). It hosts
every companion job on the link as a `Service` in one process: the MAVLink bridge today, the mission
service ([#350](https://github.com/wboayue/stable-flight/issues/350)) and planners
([#772](https://github.com/wboayue/stable-flight/issues/772)), planned. A `Hub` reads the link,
writes the flight log, hands every downlink to every service, and steps each in turn on one thread;
a service does its own I/O without blocking, and a slow job (vision) runs on its own thread behind a
channel its service polls. A step-polled service on one thread keeps the hub deterministic and its
tests free of threads, as the bridge's `Bridge`/`Pump` split already did for translation.

* **One active source commands.** Only the active service's `Uplink::Control` (the link
  heartbeat, commands, arm, regime) reaches the flight controller; params, autotune, and
  diagnostics pass from any. The heartbeat rides with the control on purpose: the flight
  controller's link stays fresh only while the source flying it is alive, so a quiet source
  (QGC closed, a mission service stopped) ends in the flight controller's failsafe, not in a
  vehicle flying on another service's heartbeat. A switch is an event.
* **An agent drives it unattended.** One command (`just pilot`), `GET /status` and
  `GET /events?since=<seq>` on the bridge's HTTP server (polled: the server answers one
  connection at a time, so a held-open stream would block diagnostics), `--json` events on
  stdout, and SIGTERM, which flushes the flight log and sends nothing more, never a disarm: the
  flight controller's failsafe takes over. Exit codes: the crate README.

A router with one process per job, as `mavlink-router` serves MAVLink clients
(`Mainloop::route_msg` writes a message to each endpoint whose `Endpoint::accept_msg` has seen
its target system and component) and Rpanion-server runs its logger and video beside it, was
rejected: routing needs addresses in every message, which the native link doesn't carry, and
command ownership split across processes needs a protocol of its own. One process hosting
services, as MAVSDK's `mavsdk_server` hosts its plugins (`GrpcServer::run` registers each
plugin's service over one `Mavsdk` connection), needs neither; a later process that wants the
vehicle talks to the pilot's HTTP routes.

## A framework for composing pilots (planned)

Planned in [#868](https://github.com/wboayue/stable-flight/issues/868); nothing in this section
is built yet. Today's program fixes its one composition in `run::serve`, and the crate depends on
the bridge, so no pilot runs without MAVLink and services share nothing but the link. The pilot
becomes a framework for in-process tasks, as ROS is for nodes, and `just pilot` one composition
of it. An operator composes their own pilot: with or without the MAVLink bridge, with a mission
task, a planner, a vision task, or a task of their own.

### Roles

* **The framework** (`stable-flight-pilot`) owns what every pilot needs and no task may bypass:
  the link, the flight log, the active-source gate, events and status, the HTTP server and
  diagnostics, signals, exit codes, and the run loop. It depends on the link crate only, never
  on the bridge.
* **A task** does one job: the ground station (`gcs`, from the bridge crate), missions,
  a planner, vision.
* **A pilot** is a `main` that builds the framework with a set of tasks and names the active
  source. The stock pilot, run by `just pilot`, is one such `main` in a package of its own
  composing the framework and the bridge.

### Tasks

A task, today's `Service` renamed, is the framework's node: it has a name, and at start it
declares the topics it reads and writes and the HTTP routes it adds; then it steps, each step
reading its subscriptions and publishing, and answers whether whatever drives it is alive.

One trait serves two placements, chosen when the pilot is composed, not by the task:

* **Inline** (the default): stepped on the hub's thread, in the order added. Deterministic, and
  tested by stepping, with no threads. An inline task never blocks.
* **On a thread:** the framework runs the task on a thread of its own at a rate the composition
  sets, and carries its topics across through channels. Work that blocks or takes long (vision
  inference, file or network I/O) goes here. The task's code doesn't change, so it is tested
  inline and deployed threaded.

### Topics

Tasks talk through typed topics, as ROS nodes do, in process:

* **Typed.** A topic is a `const` pairing a name with a message type (`Topic<T>`, `T: Clone +
  Send`), declared by the task or crate that owns the message. A publisher and a subscriber that
  disagree on the type fail to compile; topics looked up by string and downcast at run time were
  rejected for that reason.
* **Bounded.** Each subscription keeps its latest N messages and drops the oldest past that,
  counting the drops, which `GET /status` shows per task and topic, after ROS 2's keep-last
  history (its semantics in rclcpp, cited in
  [#868](https://github.com/wboayue/stable-flight/issues/868) once checked in source). A
  subscriber can also read the latest message alone. Nothing grows without bound.
* **Cloned per subscriber.** Each subscriber gets its own copy; a large message (a camera
  frame, a detection list) travels as an `Arc` so the copy is a reference count.
* **Delivered next pass.** A message an inline task publishes in one pass reaches inline
  subscribers in the next, so the order tasks were added never changes what they see.
* **Built in:** the flight controller's downlink, the uplink (through the active-source gate),
  events, and status. A task never holds the link; it publishes uplinks, and the framework sends
  those the gate allows.

### Invariants

No composition can break these; they live in framework code tasks can't reach:

* One owner of the link, the framework.
* `Uplink::Control` reaches the flight controller only from the active source, and the link
  heartbeat rides with it, so the flight controller's failsafe flies when the active source goes
  quiet.
* A task that panics or goes quiet reads as not alive; as the active source, its control stops and
  the failsafe flies. The framework catches a task's panic (`catch_unwind`; the companion's build
  profile must unwind, not abort) and stops only that task. A threaded task that stalls stalls
  only its thread. An inline task that blocks stalls the hub, and with it every task and the
  heartbeat: the flight controller's failsafe flies. Nothing can enforce that an inline task never
  blocks, which is why blocking work goes on a thread.
* Stopping sends the flight controller nothing, never a disarm; the exit codes stay as the crate
  README documents them.

### What leaves the bridge

A pilot without MAVLink still needs the HTTP server, the flight controller's diagnostics, and
rate-limited error reports, so these move from the bridge into the framework: `http` and its
`Routes` (each task adds its own), the `/diagnostics/*` routes, and `ErrorReport`. The bridge keeps
MAVLink translation and its own options, and becomes a crate that depends on the framework and
exports the `gcs` task. Mission storage, kept today in the bridge's `MissionList` (or a host's
`Missions`), becomes a mission task's state; the bridge translates the MAVLink mission protocol to
and from that task's topics ([#350](https://github.com/wboayue/stable-flight/issues/350)). The
plan's item type, today `stable-flight-mavlink`'s `MissionItem`, moves to a crate with no MAVLink
dependency that the mission task and the bridge share, and `stable-flight-mavlink` converts
`MISSION_ITEM_INT` to and from it: a headless pilot can't depend on `mavlink`.

### Without a ground station

`gcs` is optional, and any task can take its place as the active source; the framework gives it
no special role. A pilot without it still has to do what QGC does today:

* **Something else arms and commands.** A pilot with no active source leaves the flight
  controller in its link failsafe: safe, but it can't fly. A headless pilot makes another task
  active, typically a mission task an agent drives over HTTP.
* **Params and autotune over HTTP.** In the pilot today they reach the flight controller only
  through QGC. The framework serves them as routes of its own (read and set a param, start and
  stop an autotune, its report), sending the link's param and autotune requests, which pass the
  active-source gate from any task.
* **The arm policy names no source.** Whether the link may arm the vehicle is the flight
  controller's call, the same whichever task sends the arm. Today the link arms from disarmed
  unrestricted; planned in [#231](https://github.com/wboayue/stable-flight/issues/231): with
  external arming off, only the transmitter arms from disarmed.

### Composing a pilot

A pilot is a builder chain in `main`. A sketch of the stock pilot, with names to be settled in
#868:

```rust
let gcs = stable_flight_bridge::GcsTask::start(&args.bridge)?;
Pilot::builder(link)
    .log(args.log)
    .http(args.http_bind)
    .task(gcs)
    .active("gcs")
    .run() // until SIGTERM; returns the exit code
```

Three compositions ship as examples, with the how-to in the pilot README:

* **Stock:** the `gcs` task, active: QGC flies the vehicle (today's `just pilot`).
* **Headless:** a mission task, active, and no bridge: an agent posts a plan over HTTP and the
  pilot flies it, with no MAVLink in the build.
* **Ground station, planner, and vision:** `gcs`, a planner, and a vision task on its own thread
  publishing detections the planner subscribes to; the active source switched between `gcs` and
  the planner over HTTP.

### Rejected

* **ROS 2 itself:** a DDS middleware and its runtime to talk between tasks in one process, and a
  C++ toolchain on the companion (sources cited in
  [#868](https://github.com/wboayue/stable-flight/issues/868)'s investigation). Its model, nodes
  and typed topics with keep-last queues, composed into one process, is what the framework takes.
* **An async runtime (tokio):** stepping on one thread keeps tasks deterministic and tested
  without threads, and an async runtime would make every task and dependency async to gain
  little; the companion's I/O is a few sockets and a serial port, polled without blocking.
* **Separate processes per job:** rejected above, for the pilot as a whole.
* **Loading tasks at run time** (plugins, a config file naming tasks): composition is Rust code,
  checked by the compiler, until a need appears.
