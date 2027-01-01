# lapwing-pilot

[![Build](https://github.com/wboayue/lapwing/actions/workflows/test.yaml/badge.svg?branch=main)](https://github.com/wboayue/lapwing/actions/workflows/test.yaml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![crates.io](https://img.shields.io/crates/v/lapwing-pilot.svg)](https://crates.io/crates/lapwing-pilot)
[![Documentation](https://docs.rs/lapwing-pilot/badge.svg)](https://docs.rs/lapwing-pilot)
[![Coverage Status](https://coveralls.io/repos/github/wboayue/lapwing/badge.svg?branch=main)](https://coveralls.io/github/wboayue/lapwing?branch=main)

The companion computer's one program for a [Lapwing](https://github.com/wboayue/lapwing) flight controller. It owns the flight controller's native link ([`lapwing-link`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-link)), which has one peer, and shares it among the services it hosts: the MAVLink ground-station bridge ([`lapwing-bridge`](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-bridge)), the mission service, which flies the plan QGC or an agent uploads, and the arm service, which arms the vehicle for an agent and holds the arm; planners ([#772](https://github.com/wboayue/lapwing/issues/772)) are planned. An agent starts it from one command, follows it over HTTP or stdout, and stops it with SIGTERM. Design: [`docs/architecture/pilot.md`](https://github.com/wboayue/lapwing/blob/main/docs/architecture/pilot.md).

```bash
just pilot                                  # SITL over UDP, QGC on 127.0.0.1:14550
just pilot --json --log flight.log          # events on stdout, the downlink saved
curl -s http://127.0.0.1:14580/status
curl -s --data-binary @survey.plan http://127.0.0.1:14580/mission   # a QGC plan file
curl -s -X POST http://127.0.0.1:14580/mission/start                # arms, then flies it
curl -s -X POST 'http://127.0.0.1:14580/arm?hold_s=300'             # arms, held 5 min
curl -s -X POST http://127.0.0.1:14580/disarm
```

`just bridge` runs the same program.

## Services and the active source

Each pass, the pilot reads the link, hands every message from the flight controller to its flight log and to every service, steps each service, and sends what they queued. One service at a time is the *active source*: only its `Uplink::Control` (the link heartbeat, commands, arm, and regime) reaches the flight controller; params, autotune, and diagnostics pass from any service. The active source's heartbeat is what keeps the flight controller's link fresh, so when it goes quiet (QGC closed, for the bridge) the flight controller's link failsafe flies.

The bridge, `gcs`, is the default source. The mission service, `mission`, takes control while a mission flies (active or paused, or holding at the end of a plan that doesn't land) and the vehicle is armed, or while an agent's start arms it, and hands it back to `gcs` once the mission stops, lands, or the vehicle disarms. The arm service, `arm`, takes control while it arms, holds, or disarms the vehicle for an agent ([below](#arming-for-an-agent)), below the mission: a mission that claims control outranks it. The hub asks after each service steps, so the ground station taking over gets its own command through in that same pass. A service that stops being the active source is told (`Service::control_lost`): the arm service ends its hold there, so its idle command never reaches a vehicle another source flies.

### Arming for an agent

`POST /arm` arms the vehicle with no ground station, for a bench run or a check that needs it armed on the ground. The arm service asks the flight controller's health first: arm blockers standing (`EstimatorTilt` right after boot, `Leaning` for a copter on its side or back) refuse it at once, with nothing sent. Otherwise it takes control and sends a link heartbeat, an arm, and a neutral command (level, zero throttle, as QGC's centered virtual joystick) every 100 ms until the heartbeat shows the vehicle armed, usually within 1.5 s: the flight controller hands its commander from its link failsafe to the link only after 1 s of heartbeats, dropping an arm sent before. Not armed within 5 s, it sends one disarm, so a late arm can't land, and answers refused, with the blockers a second health report names (none: the re-arm quiet after a touchdown, `FS_REARM_QUIET`, or after a crash, a tipped liftoff, or an arm refused for its lean, `FS_CRASH_QUIET`).

Armed, it holds: the heartbeat and the neutral command every 100 ms keep the flight controller's link fresh and the vehicle armed at idle, for `hold_s` seconds (120 by default, 1 to 3600), then it disarms the vehicle. No hold is unlimited: an agent that dies leaves the vehicle armed for at most its hold. An arm while it holds restarts the hold. The hold ends sooner, with nothing more sent, when the flight controller disarms or goes quiet for 3 s, the ground station takes over (a deliberate act, as for a mission), or a mission starts. Stopping the pilot ends it too, leaving the vehicle in the flight controller's link failsafe: a copter on the ground disarms 5 s after the pilot's last message, even if the pilot is back by then; any other vehicle stays armed until the failsafe lands it (a winged one already on the ground stays armed), and a restarted pilot's `POST /disarm` disarms it.

`POST /disarm` sends a heartbeat and a disarm every 100 ms until the heartbeat shows the vehicle disarmed, whoever armed it. It is refused while guidance reads the vehicle in the air (`landed` false), as ArduCopter's `AP_Arming_Copter::disarm` and PX4's `Commander::disarm` refuse a ground station's disarm in flight unless forced; `landed` is unknown (`null`) in attitude and rate flight, where a disarm goes through as QGC's does. Both routes are refused while a mission commands the vehicle: pause or clear it, or let it land.

`POST /disarm?force=drop` disarms it anyway, stopping the mission: **a vehicle in the air falls.** It is for one you can see standing on the ground that stays armed because guidance can't tell it is down: a quadplane landed in a wind above half its `TRAN_ASPD_MIN`, or whose airspeed sensor froze at cruise airspeed ([landing in wind](https://github.com/wboayue/lapwing/blob/main/docs/tuning/quadplane.md#landing-in-wind)). Any other query is refused (`400`), so nothing but the word `drop` does it. QGC's disarm does the same through the bridge; with the vehicle read in the air QGC shows it as Emergency Stop.

## Missions

QGC uploads a plan to the bridge, which keeps it in the mission service (in memory: a restart clears it). The bridge's README lists the items it takes and how the upload goes. An agent with no ground station posts a QGC plan file instead (`POST /mission`, [below](#an-agents-mission)). QGC's own "Start Mission" starts nothing on a generic autopilot, so start, pause, and continue are MAVLink Actions: load the bridge's [`qgc/MissionActions.json`](https://github.com/wboayue/lapwing/blob/main/crates/lapwing-bridge/qgc/MissionActions.json) (Application Settings, Fly View, MAVLink Actions, Fly View Actions), arm, then pick "Mission start" from the Fly view's action menu.

QGC's start needs the vehicle armed (QGC arms it), an agent's arms it; either needs a position, home, and the origin (not `--no-origin`): the plan's latitudes and longitudes are placed in the flight controller's local frame around `--origin`, and altitudes above home from the home on its heartbeat. A takeoff at or below home is refused, as is a waypoint in copter flight from 1 m under home to less than 0.5 m over it (the flight controller hovers over the ground there: end with a land), and a start past the plan's end; QGC shows why. Each item flies as PX4's `Mission` and ArduPilot's `ModeAuto` step a plan:

| Item | Flies |
|---|---|
| `NAV_TAKEOFF` | climbs over its point (or where the vehicle is) until within 0.8 m of its altitude |
| `NAV_WAYPOINT` | flies to it, stopping on it, until within its acceptance radius (3 m when 0) or past it along the leg, and within 0.8 m of its altitude (10 m in plane flight); then holds its hold time. A copter waypoint at most 2.5 m over home also counts once the vehicle has hovered over it for 5 s, the `reached_high` event saying so: after touching ground higher than known there, or in rising air, the flight controller hovers up to 2.5 m over home ([only a land goes down to the ground](https://github.com/wboayue/lapwing/blob/main/docs/architecture/flight-loop.md#flight-stabilization-loop)), and the mission would otherwise never reach its land. These bounds are the flight controller's defaults: a raised `GUID_GND_CLR` or `GUID_GND_RAISE` can hover past them. In plane flight, a waypoint with no hold time is flown to along the line from the one before, whatever follows it; one with a hold time is circled. When the next item with a place is a waypoint too, it is flown through: the flight controller gets both ([target horizon](https://github.com/wboayue/lapwing/blob/main/docs/architecture/link.md#target-horizon)), turns onto the next leg before reaching it, and the mission moves on where the turn crosses the corner's bisector. A plane that arrives outside the altitude acceptance loiters over the waypoint until within it |
| `NAV_LAND` | flies to its point at the height flown, then lands there (where the vehicle is without one); the flight controller disarms on touchdown, or a copter already on the ground after 1 s there, which completes the mission |
| `NAV_RETURN_TO_LAUNCH` | climbs where it is to `--rtl-alt` above home, or stays higher (ArduCopter's `ModeRTL::compute_return_target`), flies home, and lands |
| `DO_CHANGE_SPEED` | ground or air speed: the horizontal speed from now (`--mission-speed` until one does); climb and descent speeds, and "no change", do nothing |
| `DO_VTOL_TRANSITION` | asks for the regime, holding the last target until guidance flies it |
| `NAV_VTOL_TAKEOFF`, `NAV_VTOL_LAND` | a takeoff or land, in copter flight |
| `DO_LAND_START` | nothing: a marker |

After the last item, a plan that doesn't land holds over its last target, keeping control until the ground station takes over. A pause holds where the vehicle was until continued. The ground station takes control back with a deliberate act: a stick moved fast (past 1 normalized travel per second for 3 samples in a row, as PX4's `MAN_OVERRIDE_SPD` reads stick speed in `ManualControl`), an offboard setpoint, or an arm, land, or transition command; a stick held still, centered or not, never does, so QGC's virtual joystick can stay on. A taken-over mission stops where it was; a start (from the item it stopped at, `MAV_CMD_MISSION_START` param1) flies it again. While a mission commands the vehicle (flying, paused, or holding at the end), the plan can't be uploaded or cleared. QGC's plan view follows the item flown (`MISSION_CURRENT`).

The mission sends the flight controller its target and a link heartbeat every 100 ms, so stopping the pilot mid-mission leaves the vehicle to its link failsafe like any other stop. A flight controller silent for 3 s (the link lost, the pilot still up) stops the mission there; when the link comes back, the flight controller flies from the ground station, and the mission flies again only on a new start.

### An agent's mission

An agent flies a plan over HTTP, with no ground station: it reads where the vehicle is (`GET /status`'s `position`), posts a plan around it as a QGC plan file (`POST /mission`), starts it (`POST /mission/start`), and follows it on `GET /events` or `--json` until the `mission` event says `complete` and `landed` says `true`. Pause, continue, and clear as QGC does.

A plan file is QGC's `.plan` JSON (QGC's `PlanMasterController::saveToJson`): `fileType` `"Plan"` and a `mission` of version 2, whose `items` are `SimpleItem`s, each read as QGC would upload it (`command`, `frame`, and 7 `params`: param1 to param4, latitude, longitude, altitude; `null` for NaN), so the items and frames above are the ones it takes, with the same checks. The planned home, speeds, and vehicle type are ignored. A complex item (a survey, a corridor scan, a landing pattern) is refused, since only QGC expands those, and so are geofence polygons and circles and rally points, which no mission here flies ([#657](https://github.com/wboayue/lapwing/issues/657)).

A start over HTTP arms a disarmed vehicle first, as ArduCopter's `AUTO_OPTIONS` "Allow Arming" lets a start in Auto arm (`ModeAuto::allows_arming`): the mission takes control at once and sends a link heartbeat, an arm, and a hold where the vehicle sits every 100 ms until the flight controller reports it armed, then flies the plan. Not armed within 5 s (the flight controller refused it), or taken over by the ground station, the mission stops; `GET /status`'s `fc` and the `armed` event show which. After a land touches down, the flight controller refuses arming until no arm request has come for `FS_REARM_QUIET` (1 s, [Landing](https://github.com/wboayue/lapwing/blob/main/docs/architecture/link.md#link-failsafe)), and the start's repeated arm restarts that quiet: a start within 1 s of a touchdown stops unarmed; start again after it. QGC's `MAV_CMD_MISSION_START` still needs the vehicle armed: QGC arms it.

## Status, events, the mission, and arming

The bridge's HTTP server (`--http-bind`, `127.0.0.1:14580` by default) answers the pilot's routes beside the param metadata and [diagnostics](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-bridge#diagnostics) and [params](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-bridge#params-over-http) (`GET /params`, `POST /params`), and the [autotune's start and stop](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-bridge#autotune-from-qgc) (`POST /autotune/start`, `POST /autotune/stop`). Every body is JSON, every error `{"error": "<why>"}`, and another method on a route's path is `405`. A `POST` carrying an `Origin` header is `403`, so a web page open in a browser on the companion can't start a mission or arm the vehicle; curl and scripts send none.

| Route | Answers |
|---|---|
| `GET /status` | `{"fc": {...} or null, "position": {...} or null, "attitude": {...} or null, "active_source": "gcs", "mission", "arm", or null, "services": [{"name": "gcs", "alive": true}, ...], "mission": {...} or null}`. `fc` is the flight controller's latest heartbeat (`armed`, `mode`, `flight_mode`, `link_ok`, `landed`, `crashed`, `home`), `null` while none has come within 3 s; `position` is where its latest state puts the vehicle (`north_m`, `east_m`, `up_m` from its origin, and `latitude_deg`, `longitude_deg`, `altitude_m` above sea level through `--origin`, `null` with `--no-origin`), `null` while the flight controller is gone or has no position; `attitude` is how its latest state turns the vehicle (`roll_deg` right side down positive, `pitch_deg` nose up, `heading_deg` clockwise from north in [0, 360)), `null` while the flight controller is gone; a service is `alive` while what drives it is (for `gcs`, a ground station heard within 3 s; for `mission`, a mission flying; for `arm`, arming, holding, or disarming); `mission` is where the mission is (`item`, `total`, `state`, as the `mission` event), `null` before one starts or after a new plan |
| `GET /events?since=<seq>` | `{"events": [...], "next": <seq>, "missed": <n>}`: the events numbered after `since` (0 or absent: every event kept), oldest first; poll again with `next`. The pilot keeps the latest 1024, and `missed` counts those after `since` already dropped. `400` for a `since` that isn't a whole number |
| `POST /mission` | the body, a QGC plan file, replaces the plan: `{"items": <count>}`. `400` for a plan it can't fly (the item, numbered from 0, and why), `409` while a mission commands the vehicle. Bodies need a `Content-Length` (curl's `--data-binary` sends one), up to 1 MiB |
| `POST /mission/start?item=<n>` | flies the plan from item `n` (0 when absent), arming a disarmed vehicle first: the mission's `{"item", "total", "state"}`. `400` for an `item` that isn't a whole number; `409` refused, with why (no plan, no home yet, no position, no origin, past the plan's end, a takeoff at or below home, a copter waypoint at the ground) |
| `POST /mission/pause`, `POST /mission/continue` | pauses (holding where the vehicle is) or continues the mission: its `{"item", "total", "state"}`. `409` with no mission flying |
| `POST /mission/clear` | empties the plan: `{"items": 0}`. `409` while a mission commands the vehicle |
| `POST /arm?hold_s=<n>` | arms the vehicle and holds the arm for `n` s (120 when absent), then disarms it ([Arming for an agent](#arming-for-an-agent)): `{"result": "armed", "armed": true, "hold_s": 120}`, or `"already_armed"` (`hold_s` the restarted hold, `null` when another source armed it, which keeps it). `400` for an `n` outside 1 to 3600; `409` `{"result": "refused", "armed": false, "blockers": ["EstimatorTilt"], "error"}` (no blockers: the re-arm quiet, or the link not handed over), or `"busy"` (a mission commands the vehicle, another arm or disarm is pending, or the ground station or a mission took control meanwhile); `503` `"no_flight_controller"`; `504` `"no_answer"` (no health report within 2 s, or the pilot not answering within 10 s). Waits for the flight controller: about 1.5 s, 9 s at most, while the server answers nothing else |
| `POST /disarm` | disarms the vehicle: `{"result": "disarmed", "armed": false}`, or `"already_disarmed"`. `409` `{"result": "flying", "armed": true, "error"}` while guidance reads it in the air, or `"busy"`; `503` `"no_flight_controller"`; `504` `"no_answer"` (the heartbeat didn't show it disarmed within 5 s) |
| `POST /disarm?force=drop` | the same, even while guidance reads it in the air or a mission commands it (which it stops): a vehicle in the air falls. Never `"flying"`; `"busy"` only while another arm or disarm is pending. `400` for any other query |

An event is one JSON object, `{"seq": 1, "time_s": 0.4, "event": "<name>", ...}`, numbered from 1 without gaps, with `time_s` in seconds since the pilot started:

| `event` | Fields | When |
|---|---|---|
| `connected` | `fc`: the heartbeat | the flight controller's first heartbeat, or its first after `lost` |
| `lost` | | no heartbeat within 3 s |
| `armed` | `armed` | the motors armed or disarmed |
| `mode` | `mode`, `flight_mode` | the control mode or the flight mode changed |
| `landed` | `landed` | guidance reads the vehicle on the ground, or in the air |
| `link_failsafe` | `active` | the flight controller stopped hearing the companion and its failsafe flies, or hears it again |
| `reached_high` | `item`, `over_m` | the mission counted a low copter waypoint as reached while the vehicle hovered `over_m` over it ([missions](#missions)) |
| `crashed` | | the flight controller's crash check disarmed the vehicle: it stayed far off its attitude setpoint, leaning and still, for 2 s ([crash check](https://github.com/wboayue/lapwing/blob/main/docs/glossary.md#crash-check)), or tipped over while lifting off ([liftoff guard](https://github.com/wboayue/lapwing/blob/main/docs/glossary.md#liftoff-guard)) |
| `mission` | `item`, `total`, `state` | a mission started, moved to another item, or changed state: `active`, `paused`, `complete` (flew to the plan's end, holding or landed), or `stopped` (the ground station took over, the vehicle disarmed, or a start didn't arm it); `item` counts from 0, as QGC numbers them |
| `source` | `from`, `to` | the active source changed |

`--json` prints the same events to stdout as they happen, one a line; the log stays on stderr.

## Stopping and exit codes

SIGTERM or SIGINT (Ctrl-C) stops the pilot after its current pass: it flushes the flight log and sends the flight controller nothing more, never a disarm. The flight controller stops hearing heartbeats, and its link failsafe holds or lands ([Link Failsafe](https://github.com/wboayue/lapwing/blob/main/docs/architecture/link.md#link-failsafe)).

| Exit | Means |
|---|---|
| 0 | stopped by SIGTERM or SIGINT |
| 1 | couldn't start: the link, the ground station connection, the HTTP server, the flight log, or the signal handlers (stderr says which) |
| 2 | a malformed command line |
| 3 | a second SIGTERM or SIGINT before the first one's stop finished: stopped at once, the flight log not flushed |

## Running against SITL

On one machine (a laptop), flight controller and pilot over UDP on localhost (the defaults on both sides, the same as `--link udp:127.0.0.1:14561,127.0.0.1:14560`):

```bash
just fly-manual    # flight controller in RealFlight: link on 127.0.0.1:14560 (fly-auto, capture too)
just pilot         # link on 127.0.0.1:14561, MAVLink to QGC on 127.0.0.1:14550
```

Open QGroundControl; it listens on UDP 14550 and connects on the first heartbeat. Params appear on the vehicle setup Parameters page; the vehicle shows on the map at `--origin`.

For an autotune from QGC, follow the [guide](https://github.com/wboayue/lapwing/blob/main/docs/tuning/copter-autotune-qgc.md); `just link-pilot --autotune` flies the same run without QGC, starting it after the hover and landing when it ends.

For a VTOL, name it: `just fly-tailsitter-companion` with `just pilot --vehicle-type tailsitter` flies the eXplora from QGC, transitions included (`--vehicle-type quadplane` for the Titan Cobra or the Alia 250).

## Running against a board over USB

The [ARK FPV firmware](https://github.com/wboayue/lapwing/tree/main/firmware/ark-fpv) speaks the link over its USB port, a CDC-ACM serial device (`1209:0001`). Name the port with `--link serial:<path>:<baud>`; USB-CDC ignores the baud rate, so any value works:

```bash
just pilot --link serial:/dev/ttyACM0:921600            # Linux
ls /dev/cu.usbmodem*                                      # macOS: find the port
just pilot --link serial:/dev/cu.usbmodem14101:921600   # macOS
```

The board starts in its failsafe hold and takes commands once the bridge's heartbeats reach it through the pilot. If the port goes away (the board unplugged or reset), the pilot logs a link receive error and reopens the same path every 0.5 s; one that isn't there at startup stops the pilot (exit 1).

### On a Raspberry Pi

A udev rule gives the board a stable name and lets the pilot's user open it without root (Linux numbers `ttyACM*` in plug order):

```text
# /etc/udev/rules.d/99-lapwing.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="1209", ATTRS{idProduct}=="0001", SYMLINK+="lapwing", MODE="0660", GROUP="dialout"
```

`sudo udevadm control --reload && sudo udevadm trigger`, replug, and the board is `/dev/lapwing`. Build the pilot on the Pi (`cargo build --release -p lapwing-pilot`, copied to `/usr/local/bin`) and run it as a service that restarts until the board is there:

```ini
# /etc/systemd/system/lapwing-pilot.service
[Unit]
Description=Lapwing pilot
Wants=network-online.target
After=network-online.target

[Service]
User=pi
ExecStart=/usr/local/bin/lapwing-pilot --link serial:/dev/lapwing:921600 --gcs udpout:192.168.1.20:14550 --http-bind 0.0.0.0:14580 --http-url http://192.168.1.30:14580
Restart=always
RestartSec=1

[Install]
WantedBy=multi-user.target
```

`sudo systemctl enable --now lapwing-pilot`; `journalctl -u lapwing-pilot -f` shows its log. Here QGC runs at 192.168.1.20 and the Pi is 192.168.1.30 (see the bridge's [param metadata](https://github.com/wboayue/lapwing/tree/main/crates/lapwing-bridge#param-metadata) for the HTTP addresses). systemd stops it with SIGTERM, which leaves the vehicle to its link failsafe ([Stopping](#stopping-and-exit-codes)).

## Options

```text
--link <ADDR>        the flight controller's link: serial:<path>:<baud>
                     (a serial port, e.g. the board's USB) or
                     udp:<bind>,<peer>; not with --link-bind or --link-peer
                                                  [default: udp:LINK_BIND,LINK_PEER]
--link-bind <ADDR>   local UDP link address       [default: 127.0.0.1:14561]
--link-peer <ADDR>   flight controller's UDP address [default: 127.0.0.1:14560]
--gcs <ADDR>         ground station, as a mavlink::connect address
                     (udpout:host:port, udpin:host:port, tcpout:host:port, ...)
                                                  [default: udpout:127.0.0.1:14550]
--origin <LAT,LON,ALT>
                     where the flight controller's local origin is on
                     the earth (degrees, degrees, meters above sea level)
                                                  [default: 34.884389,-120.4035,0]
--no-origin          send no global position or home (altitude above home still goes out)
--http-bind <ADDR>   HTTP server: param metadata, diagnostics, /params, /autotune, /status,
                     /events, /mission, /arm, /disarm
                                                  [default: 127.0.0.1:14580]
--http-url <URL>     base URL QGC fetches the metadata from
                                                  [default: http://HTTP_BIND]
--no-metadata        serve no param metadata (diagnostics and params still served)
--offboard-speed <MPS>
                     speed cap for position targets  [default: 5]
--vehicle-type <TYPE>
                     copter, tailsitter, or quadplane: the MAV_TYPE,
                     VTOL state and transitions, hover attitude
                                                  [default: copter]
--throttle <MODE>    the joystick throttle: climb (a climb rate, centered
                     holds the height) or thrust  [default: climb]
--log <PATH>         save everything the flight controller sends as a
                     flight log (lapwing_link::flight_log), for
                     log_to_csv
--json               print each event to stdout, one JSON object a line
--mission-speed <MPS>
                     a mission's horizontal speed until a speed item
                     changes it (PX4's MPC_XY_CRUISE)  [default: 5]
--rtl-alt <M>        the least height above home a mission's return
                     flies home at (ArduCopter's RTL_ALT_M)  [default: 15]
```

Logging goes through `env_logger` at `info` by default (`RUST_LOG=debug` shows dropped frames).
