---
name: flight-check
description: Fly, screen, and compare RealFlight or X-Plane runs in lapwing. Use before any simulator flight (a PR's flight check, a tuning or test flight, a capture) and when analyzing a recorder CSV or run log from one.
---

# Flight check

How to fly simulator runs that compare row against row, and how to read them. Simulator setup
is in each backend's README (`crates/lapwing-sitl-realflight`, `crates/lapwing-sitl-xplane`);
measured facts behind these rules are in [`docs/findings/`](../../../docs/findings/README.md).

Read the file for the simulator before a run:

- [realflight.md](realflight.md): setup (model, field, wind), tick rate, stopping, disconnects.
- [xplane.md](xplane.md): reset, Oceano, plane legs, watchdog.
- [comparable-runs.md](comparable-runs.md): one knob per run, tick-rate screening, explaining a trace.
- [link-setups.md](link-setups.md): flights through the link (bridge + QGC, `link_pilot`, offboard MAVLink).

## Rules

- **Which flights:** a PR's are the RealFlight suite's that cover the change
  ([#819](https://github.com/wboayue/lapwing/issues/819), planned); a failure is
  reproduced on `lapwing-sim` before it's fixed
  ([verification](../../../docs/architecture/verification.md)).
- **Scripted RealFlight runs need no go** while RealFlight and its bridge proxy are up
  ([Setting up RealFlight](realflight.md#setting-up-realflight)); one agent flies at a time.
- **Launch anything else only on the go** of whoever is at the simulator: X-Plane runs, and
  joystick flights on either. A batch go covers back-to-back runs. When asking, say whether the
  run needs them at the sticks: a joystick example launched as if scripted sits unarmed until
  someone flies it.
- **Confirm the loaded model before every run.** On RealFlight, set it with
  the `realflight-control` skill
  ([Setting up RealFlight](realflight.md#setting-up-realflight)), whose exit 0 confirms it.
  Otherwise name it when asking for the go ("Titan Cobra loaded?") and wait for the answer, every
  run and always when the next run's airframe differs from the last one's. A go, or the last run's
  model, doesn't say what's loaded: a QuadCopterX run on a loaded Titan Cobra sits on the ground
  with its yaw moment winding up until the watchdog stops it. Keep a watchdog on the run starting as a backstop.
- **Scripted over manual.** Fly from a waypoint script with `--record` (the `*-auto-*`
  examples on `flights/*.csv`, `plane-probe-xplane`), started and stopped from the command line.
  [`flights/README.md`](../../../flights/README.md) says which script checks which kind of
  change. When no script covers the check, add one to `flights/` first; each script's header
  comment says what it flies (`head -5 flights/*.csv`). A script flies the same route every run
  and needs no pilot at the sticks.
- **Scripts are start-relative:** (0,0) at height 0 is the spawn, so they fly at any field
  (#494).
- **A hold starts only once its waypoint is reached (within 3 m).** A waypoint the vehicle
  can't reach (pinned at the tilt cap, belly into the wind) stalls the script: in wind, climb
  and hold at headings that hold (eXplora: a wingtip into the wind,
  [finding](../../../docs/findings/realflight-wind.md)), and stop runs from a watchdog.
- **Joystick only for what needs one:** stick modes (FBWA, acro), the commanders themselves,
  and handling. Sticks confound VTOL flights: a stick's throttle flies a quadplane's pusher in
  plane and its lift rotors in copter, so a back transition hands full throttle to the lift
  (#392), and the D-pad doesn't hold a plane request under X-Plane (#446).
- **A flight that needs sticks to finish is a finding.** Autonomy comes first
  ([design principles](../../../architecture.md#design-principles)): a mission or scripted run
  that a person must land, recover, or move into its next phase by hand has found a gap in the
  autonomous path. Report it and file it; don't finish the flight from the sticks and call it
  passed.
- **Sim model gaps:** a setting that depends on a gap in the `lapwing-sim` README's
  **Limits** needs a RealFlight flight; the sim passing it isn't enough.

## A run

1. **Build release once** in the worktree under test:
   `cargo build --release -p lapwing-sitl-<sim> --example <example>` and
   `cargo build --release --bin watch_run --bin lap_stats --bin estimator_stats` (link flights:
   add `--bin link_pilot`; flips, `--bin flip_stats`).
2. **Check the machine is quiet** ([comparable-runs.md](comparable-runs.md#tick-rate)), then
   **launch the binary itself in the background**, one run per command, logging from the
   environment (without `RUST_LOG` the examples print nothing: no mode changes, no exit
   summary):
   `RUST_LOG=info ./target/release/examples/<example> <script> --end land --record <scratch>/run-N.csv > <scratch>/run-N.log 2>&1 &`.
   Background only the binary: a chain or group before the `&` (`cd … &&`, `mkdir … &&`, `( … )`)
   makes `$!` a subshell, and SIGTERM misses the example. Run setup as its own command first.
3. **Watchdog** in the same command as the launch, so `$!` is the example:
   `./target/release/watch_run --pid $! --csv <scratch>/run-N.csv --floor-m … --radius-m … --timeout-s … --json > <scratch>/run-N.watch 2>&1`.
   It SIGTERMs the example on landing (disarmed after arming), drift past the radius, plane
   flight under the floor (height above the first row), or the timeout, then waits up to 5 s for
   the example to exit (`--exit-wait-s`); each limit is off unless given. Per-simulator values
   are in [realflight.md](realflight.md) and [xplane.md](xplane.md). It ends last and in the
   foreground, with the whole command run as a background task, so the task's exit status is
   `watch_run`'s: 0 landed, 3 floor, 4 radius, 5 timeout, 6 the example exited on its own (read
   its log), 1 couldn't watch. The `.watch` file holds the same ending as JSON (`outcome`,
   `signaled`, `after_s`, `max_height_m`, the limit's numbers; `watch_run`'s rustdoc has the
   table).
   If it ends `signaled: true` but no `run-N.summary.json` appears and the example still runs
   (`pgrep -fl <example>`), `$!` was most likely a subshell (its pid differs from pgrep's):
   SIGTERM the example's own pid, and its summary then appears. Background only the binary
   next time (step 2).
4. **Stop with SIGTERM** (or Ctrl-C), never a kill: `ShutdownSignal` lets the vehicle hand
   control back. `--record` columns are in `lapwing_sitl::recorder` (e.g.
   `TailsitterColumns`). On stopping, the example writes the run summary beside the CSV,
   `<scratch>/run-N.summary.json` (`ticks`, `elapsed_s`, `nominal_hz`, `average_hz`,
   `overruns`, `skipped_ticks`, `slow_stretches`, `slow_s`; sitl's `RunSummary`). What flew is
   in `<scratch>/run-N.meta.json`, written at start (`build`, `example`, `args`, `airframe`,
   and the params `--param` changed; sitl's `RunMeta`): quote its `build` with the run.
5. **Screen the tick rate** from the summary before reading anything else
   ([comparable-runs.md](comparable-runs.md#tick-rate)).
6. **Report** each run as a row against the earlier ones (plane laps:
   `./target/release/lap_stats <scratch>/run-*.csv` prints the table; an estimator recorded
   beside the truth: `./target/release/estimator_stats <scratch>/run-*.csv`; take horizontal
   position errors from it, not from `est_north_m`/`est_east_m` minus `true_*`: the estimate's
   origin is its first fix, not the simulator's (`lapwing_sitl::estimation`)). Both take
   `--format json` (one object per run, unit-suffixed keys, `null` for none) to compare runs as
   data; the markdown default is for the PR. Ask the person at the simulator to confirm what
   only they can see (the sim view, QGC).

`--end land` keeps the example running on the ground: stop it before the next run.

