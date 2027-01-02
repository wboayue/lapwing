# RealFlight runs

## Setting up RealFlight

The `realflight-control` skill sets the model, field, wind, and turbulence. It comes from the
[realflight-skills](https://github.com/wboayue/realflight-skills) plugin, enabled in
`.claude/settings.json`. The setting doesn't install it: if the skill isn't listed, run this once
per clone (it covers the clone's worktrees), then start a new session:

```bash
claude plugin marketplace add wboayue/realflight-skills
claude plugin install realflight-skills@realflight-skills --scope project
```

In lapwing:

- **No need to ask while RealFlight and its bridge proxy are up:** its `status` exits 0 with
  `bridge_up` and `link_up` true. That covers switching models, fields, and wind, and scripted
  flights, but not a model someone else loaded (below). With either down, ask the maintainer to
  start it.
- **Check no example is running or building before anything but `status`:** the command below
  prints nothing. The skill refuses only once a client is connected, so it misses an example still
  building, starting, or reconnecting. The pattern starts at the program: another agent's shell can
  name an example.

  ```bash
  pgrep -fl -- '^([^ ]*/)?([a-z0-9-]+-realflight( |$)|cargo (\+[^ ]+ )?(run|build) .*-realflight( |$))'
  ```

- **One agent at a time:** tell the other agents before taking RealFlight, and when done.
- **Someone may be flying by hand:** `status` shows clients, not a person at the sticks. If it names
  a model that neither you nor another agent loaded, ask the maintainer before changing anything,
  and load that model again when done.
- **Wind:** the run's `true_wind_*` columns confirm what the skill's picture shows.
- **`--vehicle` names**, exact:

| Model | `--vehicle` |
|---|---|
| QuadCopterX | `Quadcopter X - flightaxis` |
| Quail X4 | `Quail X4` |
| eXplora | `eXplora VTOL` |
| Titan Cobra | `Titan Cobra VTOL` |

## Runs

- **Model, field, wind, turbulence:** set and confirm them from the command line, and minimize the
  window, with `realflight-control` ([above](#setting-up-realflight)).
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
