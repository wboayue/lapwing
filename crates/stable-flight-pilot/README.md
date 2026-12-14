# stable-flight-pilot

[![Build](https://github.com/wboayue/stable-flight/actions/workflows/test.yaml/badge.svg?branch=main)](https://github.com/wboayue/stable-flight/actions/workflows/test.yaml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](https://opensource.org/licenses/MIT)
[![crates.io](https://img.shields.io/crates/v/stable-flight-pilot.svg)](https://crates.io/crates/stable-flight-pilot)
[![Documentation](https://docs.rs/stable-flight-pilot/badge.svg)](https://docs.rs/stable-flight-pilot)
[![Coverage Status](https://coveralls.io/repos/github/wboayue/stable-flight/badge.svg?branch=main)](https://coveralls.io/github/wboayue/stable-flight?branch=main)

The companion computer's one program for a [Stable Flight](https://github.com/wboayue/stable-flight) flight controller. It owns the flight controller's native link ([`stable-flight-link`](https://github.com/wboayue/stable-flight/tree/main/crates/stable-flight-link)), which has one peer, and shares it among the services it hosts: today the MAVLink ground-station bridge ([`stable-flight-bridge`](https://github.com/wboayue/stable-flight/tree/main/crates/stable-flight-bridge)); the mission service ([#350](https://github.com/wboayue/stable-flight/issues/350)) and planners ([#772](https://github.com/wboayue/stable-flight/issues/772)) are planned. An agent starts it from one command, follows it over HTTP or stdout, and stops it with SIGTERM. Design: [`docs/architecture/pilot.md`](https://github.com/wboayue/stable-flight/blob/main/docs/architecture/pilot.md).

```bash
just pilot                                  # SITL over UDP, QGC on 127.0.0.1:14550
just pilot --json --log flight.log          # events on stdout, the downlink saved
curl -s http://127.0.0.1:14580/status
```

`just bridge` runs the same program.

## Services and the active source

Each pass, the pilot reads the link, hands every message from the flight controller to its flight log and to every service, steps each service, and sends what they queued. One service at a time is the *active source*: only its `Uplink::Control` (the link heartbeat, commands, arm, and regime) reaches the flight controller; params, autotune, and diagnostics pass from any service. The active source's heartbeat is what keeps the flight controller's link fresh, so when it goes quiet (QGC closed, for the bridge) the flight controller's link failsafe flies. Today the only service is the bridge, `gcs`, active from the start.

## Status and events

The bridge's HTTP server (`--http-bind`, `127.0.0.1:14580` by default) answers the pilot's routes beside the param metadata and [diagnostics](https://github.com/wboayue/stable-flight/tree/main/crates/stable-flight-bridge#diagnostics). Every body is JSON.

| Route | Answers |
|---|---|
| `GET /status` | `{"fc": {...} or null, "active_source": "gcs" or null, "services": [{"name": "gcs", "alive": true}]}`. `fc` is the flight controller's latest heartbeat (`armed`, `mode`, `flight_mode`, `link_ok`, `landed`, `home`), `null` while none has come within 3 s; a service is `alive` while what drives it is (for `gcs`, a ground station heard within 3 s) |
| `GET /events?since=<seq>` | `{"events": [...], "next": <seq>, "missed": <n>}`: the events numbered after `since` (0 or absent: every event kept), oldest first; poll again with `next`. The pilot keeps the latest 1024, and `missed` counts those after `since` already dropped. `400` for a `since` that isn't a whole number |

An event is one JSON object, `{"seq": 1, "time_s": 0.4, "event": "<name>", ...}`, numbered from 1 without gaps, with `time_s` in seconds since the pilot started:

| `event` | Fields | When |
|---|---|---|
| `connected` | `fc`: the heartbeat | the flight controller's first heartbeat, or its first after `lost` |
| `lost` | | no heartbeat within 3 s |
| `armed` | `armed` | the motors armed or disarmed |
| `mode` | `mode`, `flight_mode` | the control mode or the flight mode changed |
| `landed` | `landed` | guidance reads the vehicle on the ground, or in the air |
| `link_failsafe` | `active` | the flight controller stopped hearing the companion and its failsafe flies, or hears it again |
| `source` | `from`, `to` | the active source changed |

`--json` prints the same events to stdout as they happen, one a line; the log stays on stderr.

## Stopping and exit codes

SIGTERM or SIGINT (Ctrl-C) stops the pilot after its current pass: it flushes the flight log and sends the flight controller nothing more, never a disarm. The flight controller stops hearing heartbeats, and its link failsafe holds or lands ([Link Failsafe](https://github.com/wboayue/stable-flight/blob/main/docs/architecture/link.md#link-failsafe)).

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

For an autotune from QGC, follow the [guide](https://github.com/wboayue/stable-flight/blob/main/docs/tuning/copter-autotune-qgc.md); `just link-pilot --autotune` flies the same run without QGC, starting it after the hover and landing when it ends.

For a VTOL, name it: `just fly-tailsitter-companion` with `just pilot --vehicle-type tailsitter` flies the eXplora from QGC, transitions included (`--vehicle-type quadplane` for the Titan Cobra or the Alia 250).

## Running against a board over USB

The [ARK FPV firmware](https://github.com/wboayue/stable-flight/tree/main/firmware/ark-fpv) speaks the link over its USB port, a CDC-ACM serial device (`1209:0001`). Name the port with `--link serial:<path>:<baud>`; USB-CDC ignores the baud rate, so any value works:

```bash
just pilot --link serial:/dev/ttyACM0:921600            # Linux
ls /dev/cu.usbmodem*                                      # macOS: find the port
just pilot --link serial:/dev/cu.usbmodem14101:921600   # macOS
```

The board starts in its failsafe hold and takes commands once the bridge's heartbeats reach it through the pilot. If the port goes away (the board unplugged or reset), the pilot logs a link receive error and reopens the same path every 0.5 s; one that isn't there at startup stops the pilot (exit 1).

### On a Raspberry Pi

A udev rule gives the board a stable name and lets the pilot's user open it without root (Linux numbers `ttyACM*` in plug order):

```text
# /etc/udev/rules.d/99-stable-flight.rules
SUBSYSTEM=="tty", ATTRS{idVendor}=="1209", ATTRS{idProduct}=="0001", SYMLINK+="stable-flight", MODE="0660", GROUP="dialout"
```

`sudo udevadm control --reload && sudo udevadm trigger`, replug, and the board is `/dev/stable-flight`. Build the pilot on the Pi (`cargo build --release -p stable-flight-pilot`, copied to `/usr/local/bin`) and run it as a service that restarts until the board is there:

```ini
# /etc/systemd/system/stable-flight-pilot.service
[Unit]
Description=Stable Flight pilot
Wants=network-online.target
After=network-online.target

[Service]
User=pi
ExecStart=/usr/local/bin/stable-flight-pilot --link serial:/dev/stable-flight:921600 --gcs udpout:192.168.1.20:14550 --http-bind 0.0.0.0:14580 --http-url http://192.168.1.30:14580
Restart=always
RestartSec=1

[Install]
WantedBy=multi-user.target
```

`sudo systemctl enable --now stable-flight-pilot`; `journalctl -u stable-flight-pilot -f` shows its log. Here QGC runs at 192.168.1.20 and the Pi is 192.168.1.30 (see the bridge's [param metadata](https://github.com/wboayue/stable-flight/tree/main/crates/stable-flight-bridge#param-metadata) for the HTTP addresses). systemd stops it with SIGTERM, which leaves the vehicle to its link failsafe ([Stopping](#stopping-and-exit-codes)).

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
--http-bind <ADDR>   HTTP server: param metadata, diagnostics, /status, /events
                                                  [default: 127.0.0.1:14580]
--http-url <URL>     base URL QGC fetches the metadata from
                                                  [default: http://HTTP_BIND]
--no-metadata        serve no param metadata (diagnostics still served)
--offboard-speed <MPS>
                     speed cap for position targets  [default: 5]
--vehicle-type <TYPE>
                     copter, tailsitter, or quadplane: the MAV_TYPE,
                     VTOL state and transitions, hover attitude
                                                  [default: copter]
--throttle <MODE>    the joystick throttle: climb (a climb rate, centered
                     holds the height) or thrust  [default: climb]
--log <PATH>         save everything the flight controller sends as a
                     flight log (stable_flight_link::flight_log), for
                     log_to_csv
--json               print each event to stdout, one JSON object a line
```

Logging goes through `env_logger` at `info` by default (`RUST_LOG=debug` shows dropped frames).
