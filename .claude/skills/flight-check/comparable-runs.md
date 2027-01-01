# Comparable runs

## One knob per run

- Change one knob per run, fly the same script with `--record` (transitions:
  `flights/explora_transition_lap.csv --end land`), and report each run as a row against the
  earlier ones. Confirm the one knob from the runs' metadata:
  `jq -c '{build, args, params}' run-*.meta.json`.
- To tell whether a behavior predates a change, fly the parent commit in a throwaway worktree.
- Before crediting a fix with a flight behavior, fly main on the same route too, with the
  heading relative to the wind held and reported
  ([finding](../../../docs/findings/heading-decides-roll-cycle.md)).
- The same settings can hand a back transition over climbing or sinking
  ([finding](../../../docs/findings/back-transition-handover-varies.md)): fly several runs and
  compare runs with a matched handover, 3 or more per arm.
- A rare failure (a liftoff upset) needs the builds alternated run by run, not flown as separate
  batches: batches differ by chance and drift (#985: `main` read 0 of 20 alone and 2 of 10
  alternated, another build 1 of 10 alone and 0 of 10 alternated). Size the batch from the
  baseline rate before flying: at 5 in 50, a clean streak of 10 happens by chance about 35% of
  the time, 20 about 12%, 40 about 1.5%. A check of the first seconds only cuts each run with
  `watch_run --timeout-s 12`.
- `--end land` starts the landing inside the follower's 0.8 m altitude acceptance, so a dip
  below the last waypoint shows only with `--end hold` (#403).
- To choose how a run is measured (a step's window, a settle band, a threshold), replay earlier
  recordings at each candidate before flying any. First reproduce every logged result at the
  setting that flew: #781's replay matched steps on peak and final alone and paired one with the
  wrong kick, until rise time had to match too. Include a run known to be bad, to show the new
  setting still fails it.

## Sim against flight

Compare a sim number with a flight's at the same case, and name what sets the case beside each
number (#892: roll rate, stream length, the tilt where the hold took over). A sweep's worst case
against single flights overstates the gap: #892 set the sim's 25–30 m worst case against a 6 m
flight (360°/s, handed over at 114°). At the flights' own cases the sim without the fall's
torque lost 6–8 m against 5–6 m at 360°/s handed over past 110°, and 18–20 m against 10–12 m
at 170°/s: the gap was at 170°/s
([finding](../../../docs/findings/quadcopterx-fall-rights.md)).

Pick the flights from the sweep's worst cells, not its middle: #1104's first wind flights missed
the heights where the sim slid most, and the six flown there later slid in none, where the sim did
in 36 of 48.

## Tick rate

- Before launching, confirm the machine is quiet: SIGINT to `just cover`'s parent process alone
  left its tests running, and they held a flight at 195 Hz.
  `ps -axo pid=,args= | grep -E "/target/|mutants|cargo|rustc" | grep -v grep` should list no
  build or test; stop leftovers of your own by pid. Then wait for the 1-minute load
  (`sysctl -n vm.loadavg`) to fall under 3.5: Titan Cobra runs launched at 5.9 held 140 to 188 Hz
  with the window minimized, and those launched under 3.5 held 236 Hz or more (the cause isn't
  known).
- Screen each run from its summary, `run-N.summary.json` beside the CSV:
  `jq '{average_hz, nominal_hz, skipped_ticks, slow_stretches, slow_s}' run-*.summary.json`.
  `slow_stretches` counts the stretches under 225 Hz (over 0.5 s, until back over 240 Hz), and
  `slow_s` their total. A run with none, few skipped ticks, and `average_hz` near `nominal_hz`
  kept time. When it had some, the `RUST_LOG=info` log's `host slow at` lines give each
  stretch's start, rate, and length in seconds since priming (about the recorder's `wall_s`),
  to tell whether one overlapped the event the run measures.
- Around the event a run measures, count the `wall_s` rows per wall-clock second too, and drop
  a run below about 245 Hz there ([finding](../../../docs/findings/low-tick-rate-slows-clocks.md)).
  The recorder's `elapsed_s` is each tick's measured time since the previous one (4 ms at
  250 Hz): rows well over it place a stall to the tick.
- In `run-N.autotune.jsonl`, a `{"event":"stalled","target":…}` line, or a step or fit logged
  `stalled: true`, means the loop's next step or fit is a rerun, though the rerun itself logs
  `stalled: false`. A rerun step can start from a tilt and read high (0.067 against at most 0.021
  for the run's other roll steps, a #569 run replayed at 1 s in #781). Count both forms per stage
  and report them for every stage judged:
  `jq -r 'select(.event=="stalled" or .stalled==true).target' <file> | sort | uniq -c`.
- A release build skips less but doesn't stop it; RealFlight's own pacing is the larger cause
  ([realflight.md](realflight.md)).
- The RealFlight and X-Plane examples run on the simulator's clock (`run_on_sim_clock`): each
  tick's `dt` follows it over the last second, through slow stretches and resyncs, so the
  summary's `loop_s` should match the recording's `sim_time_s` span (its last row less its
  first) within a percent. A run where it doesn't had pauses, jumps, or stalls: read its log.
  A slow tick is still longer (the loop's delay grows), and a stall's gap still skews an
  estimator (below), so the screens above still apply.
- For a run that records an estimator beside the truth, count the `wall_s` rows per wall-clock
  second over the airborne rows too (`estimator_stats`' worst second): seconds near 200 ticks
  or below, in a turn, skewed the estimate and can leave its learned gyro bias wrong, though
  the flight shrugged them off
  ([finding](../../../docs/findings/stalls-skew-synthesized-imu.md)). Fly such a run again
  rather than compare its figures. fusion-nav runs whose worst second was 242 ticks or more
  showed no skew.
- Don't build or test on the host while a simulator flies: a `cargo` build during an X-Plane
  plane-autotune run dropped it under 225 Hz (#537). Build before the batch, and analyze logs
  without compiling. That holds for a verifier's or another session's builds too: a verifier
  building during a RealFlight run skipped 2,176 ticks (#725). Hold its work until the batch
  ends, and tell it so in the brief.

## Explaining a trace

Before suspecting a bug, replay the recorder CSV through the real component (state rebuilt
from the view angles, each tick's `dt_s`, scaled to the simulator's clock) and compare its output with the recorded
setpoint; the hover guidance reproduces it exactly (#405). Plot a run with
`just plot --record <csv> <out.png>` (time series and a ground track; `--from`/`--to` in
seconds).
