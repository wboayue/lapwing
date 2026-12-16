# Link setups

For flights through the companion link (QGC, `link_pilot`, offboard MAVLink).

- `just fly-companion` + `just bridge` + QGC, or `just fly-companion` + `just link-pilot`
  (instead of the bridge). Offboard MAVLink scripts use the bridge's UDP 14550 (close QGC
  first) and run with `uv run --no-project --with pymavlink python script.py`.
- **Start order:** bridge and example first, then QGC. If the vehicle disappears and returns
  under an open QGC, its virtual joystick can go silent while Arm still works: restart QGC.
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
- **Flight logs:** start the companion example with `--record-interval-ms 100` (records at
  10 Hz) and `link_pilot` or the bridge with `--log <scratch>/run-N.log`, then
  `./target/release/log_to_csv <scratch>/run-N.log <scratch>/run-N-log.csv --json`. The summary
  gives the records, the record interval in s, and the records lost (from time gaps); with
  `--record` on the example too, the log's rows match the recording's at the same ticks (`wall_s`
  aside).
