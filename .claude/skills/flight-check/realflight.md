# RealFlight runs

- **Model, field, wind, turbulence:** set and confirm them from the command line, and minimize the
  window, with [realflight-control](../realflight-control/SKILL.md).
- **Field:** Eli Field for checks: near sea level, and its tick rate holds (an eXplora lap held
  245 Hz for 101 of 137 s there, 48 of 153 s at Flight School). Flight School switches camera
  views, for watching a flight.
- **Minimize RealFlight** for scripted runs (restore it only to watch), alternate the builds
  being compared, and screen every run before blaming one: visible, it locks to the display's
  refresh rate on its own (sitl-realflight README
  [**Timing**](../../../crates/lapwing-sitl-realflight/README.md#timing)).
- **Wind:** reset to the setting the script assumes (the wind scripts expect 5 km/h from about
  37°; [finding](../../../docs/findings/realflight-wind.md)).
- **Not connected:** "Failed to create bridge: connection timed out" means RealFlight isn't
  running or its link isn't enabled: ask the person at the simulator. So does "no response from
  simulator within 150ms" on the first reset of a run; the same message mid-run is a dropped
  exchange, and a rerun usually flies clean (both on 2026-12-07's #360 captures).
- **Watchdog limits** (`watch_run`): eXplora and Titan Cobra plane autotune, `--floor-m 12
  --radius-m 1500 --timeout-s 720`. Copter hover autotune (`copter-autotune-realflight`),
  `--radius-m 100`, no floor, with `--timeout-s 300` for `--stages none --step-test` and 900 for
  the full autotune with `--step-test`: the Titan Cobra took 126–149 s and 414 s,
  within 1.5 m of its start (#569, #781).
- **Stopping:** a kill instead of SIGTERM leaves RC with the example, so the next run fails on
  "Preexisting controller reference", and truncates capture CSVs.
- **Disconnects:** flight examples reconnect on their own and log "Reconnected to RealFlight"
  (`capture-state-realflight` doesn't). Heavy `skipped_ticks` in the run summary makes a run
  incomparable ([tick rate](comparable-runs.md#tick-rate)).
- **Runtime:** a 10-minute background limit stops a loop of several long runs mid-run; run one
  per background command, or a few short (~2 min) runs in one foreground call with a long
  timeout.
