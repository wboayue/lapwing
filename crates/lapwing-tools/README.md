# lapwing-tools

Developer binaries for Lapwing: generating and plotting waypoint scripts, flying and diagnosing a
flight controller over the link, and judging simulator runs. Unpublished. The binaries live here
so the published crates never compile `clap` or `plotters`.

Run them from the repository root (`flights/*.csv` paths are root-relative). The source file of
each binary opens with its full reference: every column, field, and exit status. `--help` lists
the flags.

## Waypoint scripts

| Binary | What it does |
|---|---|
| [`generate_figure_eight`](src/bin/generate_figure_eight.rs) | Writes a figure-eight waypoint script centered on the start, by default `flights/figure_eight.csv`; every dimension is a flag, and the file's header records the command that made it |
| [`plot_flight`](src/bin/plot_flight/main.rs) | Renders a waypoint script as a 3D path (altitude up, segments colored by cruise speed), or with `--record` a recorder CSV as time series and a ground track; the output's extension picks SVG or PNG |

```bash
cargo run --bin generate_figure_eight -- --half-width 40 -o flights/wide.csv
cargo run --bin plot_flight -- flights/figure_eight.csv figure_eight.svg
cargo run --bin plot_flight -- flights/figure_eight.csv top.png --pitch 80 --yaw 0  # near top-down
cargo run --bin plot_flight -- --record lap.csv lap.png --from 30 --to 120
```

## Flight controller

| Binary | What it does |
|---|---|
| [`link_pilot`](src/bin/link_pilot/main.rs) | Plays the companion over the native link instead of the pilot: heartbeats, arm, climb, hover, a leg north (or `--autotune`, or `--flip-degps`: a body-rate flip, then the stream cut so the rate-stream failsafe takes over), relative to where the vehicle starts; Ctrl-C goes quiet like a dead companion, so the flight controller's failsafe holds, then lands after `FS_LAND_AFTER` (10 s), or disarms a copter on the ground after `FS_GND_DISARM` (4 s); `--log` saves a flight log |
| [`fc_diag`](src/bin/fc_diag/main.rs) | Asks the flight controller, through a running pilot (or `--serial <port>`: the board directly), for `health`, `crash`, `raw` readings, a `mag-cal` fit (`--apply`: set as the `MAG_` params and saved), `reboot`, `dfu`, the param store (`params`, `params-save`, `params-erase`), the on-board flight `log`, where the flight loop's tick spends its time (`stages`: by stage and by the estimator's parts; `--reset`: zeroed after the read), or runs the board suite (`board-check`: each check against its cited band, guided tilts and a turn; `--auto`: none; `--pose`: one guided step alone); `--json` prints one object |

`fc_diag` exits 0 on an answer, 1 on an answer of no (unhealthy, refused, no fit, a fit `--apply` refuses or rolls back, a flight log
not ready, one that dropped frames, a failed card write, stages not timed, or a board check failed), 2 on a usage error, and 3 on no answer. `link_pilot` flies
until stopped; it exits 1 on a failure (the link, the log, a flip's full-scale rate refused), 2 on
a usage error, and 3 when the flip's full-scale rate gets no answer.

```bash
cargo run -p lapwing-sitl-realflight --example copter-companion-realflight
cargo run --bin link_pilot -- --altitude 8 --distance 20 --log flight.log
cargo run --bin link_pilot -- --altitude 70 --hover-s 45 --flip-degps 360 --flip-s 0.42

just pilot                                   # in another terminal, with a flight controller on its link
cargo run --bin fc_diag -- --json health
cargo run --bin fc_diag -- --serial /dev/cu.usbmodem2101 dfu   # no pilot running
```

## Simulator runs

| Binary | What it does |
|---|---|
| [`watch_run`](src/bin/watch_run/main.rs) | Tails an example's recorder CSV and SIGTERMs it on a plane-flight floor, a radius from the start, or a timeout; a landing always ends the run |
| [`lap_stats`](src/bin/lap_stats/main.rs) | Plane lap metrics per recording: plane time, peak sink, handoff dip, roll and pitch tracking RMS, peak bank, touchdown distance, and which clock timed them |
| [`flip_stats`](src/bin/flip_stats/main.rs) | A copter's recovery from a body-rate stream cut mid-flip (`link_pilot --flip-degps`) per recording: the rate, stream to hold, tilt at the hold, height lost, time to level within 10°, peak roll and pitch rate after the hold, and the slowest second's row count |
| [`estimator_stats`](src/bin/estimator_stats/main.rs) | An estimator's error against the truth per recording: tilt, heading, height, climb, horizontal, each flag's health, and the worst airborne second's tick count; a recording without truth (a flight log) gives the health alone |
| [`thrust_curve`](src/bin/thrust_curve/main.rs) | A RealFlight model's thrust against motor command from open-loop liftoff captures (`channel-sweep-realflight --script`): per run the step's command, its liftoff window, the spin-up time constant, the static thrust-to-weight and the inflow loss; then the fit of thrust-to-weight = (command / hover command)^n, free, linear and quadratic, with the `thrust_curve_exponent` 1/n that linearizes it |
| [`log_to_csv`](src/bin/log_to_csv.rs) | Turns a flight log (`link_pilot --log`, the pilot's `--log`) into a recorder CSV, the estimation columns included (the estimate and its health, the truth NaN), and reports records, interval, losses, bad frames, and each message kind's count and rate |
| [`check_frames`](src/bin/check_frames.rs) | Checks a simulator capture against the `VehicleState` frame contract: body rates, gravity at rest, velocity, vertical drift |

`lap_stats`, `flip_stats`, `estimator_stats`, and `thrust_curve` print a markdown table to paste on an issue or
PR, or data with `--format csv|json`. `watch_run` exits with a status per ending, so a script
can tell a landing from a limit:

| Status | Ending |
|---|---|
| 0 | landed (armed, then disarmed) |
| 1 | couldn't watch |
| 2 | usage error |
| 3 | plane flight under `--floor-m` |
| 4 | past `--radius-m` |
| 5 | past `--timeout-s` |
| 6 | the example exited on its own |

`log_to_csv` exits 1 when the log holds no record it can read. `thrust_curve` exits 1 when a
capture has no liftoff window or the runs can't be fitted.

```bash
RUST_LOG=info ./target/release/examples/<example> ... --record run.csv > run.log 2>&1 &
cargo run --release --bin watch_run -- --pid $! --csv run.csv --floor-m 100 --radius-m 9000 --timeout-s 1800 --json
cargo run --release --bin lap_stats -- lap-branch.csv lap-main.csv
cargo run --release --bin estimator_stats -- --format json run-*.csv
cargo run --release --bin log_to_csv -- flight.log flight.csv --json
cargo run --release --bin thrust_curve -- --motors 4,5 explora-*.capture.csv
cargo run --bin check_frames -- --pitch-deg 90 explora.csv   # eXplora: hover-level is nose up
cargo run --bin check_frames -- --sim xplane xplane-capture.csv
```

How to fly, screen, and compare runs with these tools is in the
[flight-check skill](../../.claude/skills/flight-check/SKILL.md).

## Tuning

| Binary | What it does |
|---|---|
| [`initial_gains`](src/bin/initial_gains/main.rs) | An X quad's first stabilizer gains and hover thrust from its bench measurements and weighed parts (core's `tuning::initial::estimate`), from flags or an airframe file (`airframes/*.json`, a flag over the file): an `airframes.rs` snippet, a `POST /params` body (`--format params`), or the estimate and its steps as JSON (`--format json`); `--explain` gives each gain's steps on stderr |

`initial_gains` exits 1 when there's no estimate (an input out of range, no hover headroom, a
loop with no design) and 2 on a usage error (a missing input, an unknown file key). It works the
inertia out from weighed parts and the yaw torque from the prop diameter, a measured inertia or
yaw torque replacing either. The guide:
[`docs/tuning/copter-initial-gains.md`](../../docs/tuning/copter-initial-gains.md).

```bash
cargo run --bin initial_gains -- --airframe airframes/test/sim-quail-x4.json --explain
cargo run --bin initial_gains -- --mass-kg 1.0 --diagonal-m 0.25 --thrust-to-weight 2.4 \
    --motor-time-constant-s 0.03 --prop-diameter-m 0.127 --arm-end-mass-kg 0.045 \
    --battery-mass-kg 0.2 --battery-size-m 0.075,0.035,0.035 --battery-offset-m 0.02 --format params
```

## Library

The binaries share `lapwing_tools`: `recording` (reads a recorder CSV), `flight_log` (replays a
flight log), `report` (the markdown, CSV, and JSON output behind `--format`), `stats`, and
`mag_fit` (the magnetometer calibration fit).
