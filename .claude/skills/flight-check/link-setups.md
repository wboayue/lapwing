# Link setups

For flights through the companion link (QGC, `link_pilot`, offboard MAVLink).

- `just fly-companion` + `just bridge` + QGC, or `just fly-companion` + `just link-pilot`
  (instead of the bridge). Offboard MAVLink scripts use the bridge's UDP 14550 (close QGC
  first) and run with `uv run --no-project --with pymavlink python script.py`.
- **Start order:** pilot and example first, then QGC. A QGC opened first can fly a mission
  without drawing its route or active item (#1134). If the vehicle disappears and returns under
  an open QGC, its virtual joystick can go silent while Arm still works. Either way, restart QGC.
- **Signals:** the companion example logs each failsafe handover (failsafe timeout 1 s). QGC's
  throttle and `SAT_*` displays: the bridge README's `VFR_HUD` and `NAMED_VALUE_INT` rows.
  QGC → bridge traffic: `nettop -p <bridge pid> -J bytes_in` (heartbeat only ≈ 21 B/s, joystick
  ≈ 600 B/s).
- **Hardware in the loop:** `just fw-flash hil`, then `just fly-hil --board <port> --record
  <scratch>/hil-N.csv` + `just link-pilot` (or `just pilot` + QGC), launched and watched like a
  SITL run (`watch_run --pid` on the host). Check the log says "board restarted", and read the
  round trips in `hil-N.summary.json`; compare against `fly-companion --estimator fusion-nav`
  on the same script with `estimator_stats`. The board is one agent's at a time: reflash the
  default build after, and say so.
  For the board's timings after a run (`fc-diag stages`, `health`), keep the host up past the
  landing: give its `watch_run` a `--disarm-grace-s` longer than the read (900). Once
  `link_pilot` prints "autotune ended", SIGTERM it (it keeps running and holds the companion
  port), start `lapwing-pilot` (UDP default, to the host), read `just fc-diag stages --json`,
  then stop the pilot and SIGTERM the host. `watch_run` sleeps the whole grace and doesn't
  see the host exit, so stop it too.
- **Rate-stream cut (flip):** a body-rate flip cut mid-maneuver, the hold righting it (#892,
  `docs/findings/quadcopterx-fall-rights.md`). QuadCopterX, no one at the sticks or QGC. Build
  release first (`--example copter-companion-realflight`, `--bin link_pilot --bin watch_run
  --bin flip_stats`), then from the repo root, one run per command:
  `RUST_LOG=info ./target/release/examples/copter-companion-realflight --record <scratch>/flip-N.csv > <scratch>/flip-N.log 2>&1 & EX=$!; sleep 3; ./target/release/link_pilot --altitude 70 --hover-s 45 --flip-degps 360 --flip-s 0.42 --log <scratch>/flip-N.flog > <scratch>/flip-N.pilot 2>&1 & PI=$!; ./target/release/watch_run --pid $EX --csv <scratch>/flip-N.csv --radius-m 300 --timeout-s 85 --json > <scratch>/flip-N.watch; kill -TERM $PI`.
  `--flip-s 0.42` is #892's p360 (0.62 s from the stream to the hold). The pilot exits 1 if the
  full-scale rate is refused, 3 on no answer: no flip flew. It never restores
  `STAB_FS_RATE_X`, so restart the example per run. `watch_run` ends on the timeout (exit 5),
  holding at 70 m. Then `./target/release/flip_stats <scratch>/flip-*.csv`; drop a run whose
  slowest second is under 245 ([comparable-runs.md](comparable-runs.md#tick-rate)). Rights it:
  a level time, not "—".
- **Flight logs:** start the companion example with `--record-interval-ms 100` (records at
  10 Hz) and `link_pilot` or the bridge with `--log <scratch>/run-N.log`, then
  `./target/release/log_to_csv <scratch>/run-N.log <scratch>/run-N-log.csv --json`. The summary
  gives the records, the record interval in s, and the records lost (from time gaps); with
  `--record` on the example too, the log's rows match the recording's at the same ticks (`wall_s`
  aside).
