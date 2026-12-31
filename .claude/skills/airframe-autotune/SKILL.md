---
name: airframe-autotune
description: Tune an airframe's loops with autotune in RealFlight or X-Plane and commit the gains in lapwing. Use for a hover or plane-side autotune issue on an airframe (baseline, design runs, median gains, confirm, laps against main, docs), and when a design run fails on a simulator but passes on the sim.
---

# Airframe autotune

Getting from an airframe's hand tune to committed autotuned gains. How each flight is flown
and screened is [flight-check](../flight-check/SKILL.md); confirm the loaded model before every
run, and fly X-Plane only on the go. The plane design and copter searches are in
[`docs/architecture/autotune.md`](../../../docs/architecture/autotune.md#autotune); past runs: #535 (eXplora), #536 (Titan
Cobra), #537 (X-Plane Alia), #540 (Alia hover).

## Wiring

- The example per simulator and side: `copter-autotune-<sim>`, `plane-autotune-<sim>`
  (`--airframe`, `--stages`, `--step-test`, `--param`, `--record`). A new airframe or
  simulator gets its arm there, following the existing ones.
- A plane tune script, `flights/<airframe>_plane_tune.csv`: a level leg at the trim airspeed
  into the hold, every plane leg over a safe area (water at Oceano), and room for the hold's
  return radius. Fly the hold at least 25% above the wing's slowest airspeed.
- The airframe's overrides (step size, overshoot, clip allowance) come from its
  `lapwing-sim` autotune test, each constant citing it. Tune on the sim first
  (AGENTS.md **Workflow**); the simulator confirms.
- A new copter's hover thrust and the sim model's thrust-to-weight come from a steady hover's
  mean motor command (rates under 0.1 rad/s, tilt under 2.5°, climb under 0.05 m/s), not from
  `thrust_curve`'s liftoff fit, which reads thrust high: Quail X4's T/W 3.39 against its
  hover's 2.96, the QuadCopterX's 2.79 against its in-flight fit's 2.57
  (`docs/findings/quail-x4-thrust.md`). Keep the fit's exponent. Take the hover from a
  step-test run on gains that hold still, over tens of seconds of steady windows: Quail X4's
  5 s of steady hover read 0.476 against 0.485 over 56 s (#956).

## Runs

1. **Baseline:** `--stages none --step-test --record` on the hand tune. Its step tests are the
   table's left column.
2. **Design runs:** three runs with `--step-test --record run-N.csv`, reset before each. Screen
   each for tick rate before reading its gains. Each run writes its results beside the CSV as
   `run-N.autotune.jsonl` (sitl README **Sidecars**); a run without a `complete` line failed or
   was stopped, so it gives no gains. Note each run's fits (damping, stiffness) beside its gains:
   the spread says how far one run is from repeatable.
   ```bash
   # Each run's tuned gains, then its fits and step tests
   jq -c 'select(.event == "complete") | [.tuned[] | {(.target): .gains}] | add' run-N.autotune.jsonl
   jq -c 'select(.event == "fit") | {target} + .fit' run-N.autotune.jsonl
   jq -c 'select(.event == "stage_done" and .outcome == "Measured") | {target} + (.steps
     | {n: .count, overshoot: .overshoot.mean, rise_s: .rise_time_s.mean,
        settle_s: .settling_time_s.mean, final: .final_value.mean, not_settled})' run-N.autotune.jsonl
   ```
3. **Pick:** each gain's median over the runs that completed (the middle two averaged when
   an even number completed, rounded to 6 decimals so the binary noise of the sum doesn't
   reach `airframes`):
   ```bash
   jq -s -c '[.[] | select(.event == "complete") | .tuned[]] | group_by(.target)[]
     | . as $runs | {target: $runs[0].target, runs: length,
       median: ($runs[0].gains | keys_unsorted
         | map(. as $f | {($f): ($runs | map(.gains[$f]) | sort
             | if length % 2 == 1 then .[length / 2 | floor]
               else (.[length / 2 - 1] + .[length / 2]) / 2 * 1e6 | round / 1e6 end)})
         | add)}' \
     run-*.autotune.jsonl
   ```
   Say which run each axis's set comes from; when the medians mix runs within an axis, flag it.
   Decline a set with a bad step test (a rate loop overshooting past a third, never settling)
   even if it's the median.
4. **Commit** the gains to `airframes` with a comment: the fit that sets them, the step tests,
   the issue. Pin them in the airframe test (the X-Plane `alia250` test lists what's its own
   against the sim's).
5. **Confirm:** `--stages none --step-test` on the committed gains. Runs vary: report this
   run, not only the design run's own step tests.
6. **Laps:** the airframe's waypoint laps (`flights/<airframe>_*lap*.csv`) on the branch and
   on `main` (build `main` in a throwaway worktree with its own `CARGO_TARGET_DIR`).
   `lap_stats` on their CSVs prints the lap table (`--format json`: the same as data). Compare
   laps only on the same `clock`: an X-Plane recording made before its examples wrote
   `sim_time_s` is timed by `wall_s`, about 1.1× apart in plane time. Compare
   peak sink in plane against `PGUID_SINK_MAX` + 0.25 (it reads `climb_mps`; on X-Plane,
   altitude over `wall_s` sinks faster, as X-Plane's clock runs ahead,
   [finding](../../../docs/findings/xplane-sim-clock-runs-fast.md), and `climb_mps` carries
   the curvature under its flat local frame,
   [finding](../../../docs/findings/xplane-local-frame-is-flat.md)), the dip after the handoff
   into plane, tracking error, and touchdown distance. A lap limit an earlier issue set (#547's descent)
   must still hold.

On X-Plane, a batch go covers the batch: baseline, three design runs, or the confirm run plus laps.

## Judging

- The issue's bar is usually "at least as good as the hand tune". Report each loop's
  overshoot / rise / settle / final, hand against tuned, and name each number that got worse;
  the maintainer decides whether it's accepted. Accepted costs go in the PR body and the
  tuning guide.
- When the trade is climbing against sinking, bias toward climbing (#343).

## When a design run fails

An `unsettled` line names a design whose hold never met the envelope's settle (`Envelope`
rustdoc: the designed axis under 0.3 rad/s and within 6° of its target, ground speed under
0.2 m/s, held 1 s) within the settle timeout. Only the designed axis counts: the other may
ring on its start gains. Match the log's "didn't settle" times to the recorder: a hold with
the designed axis's moment pinned at ±1 rang on its design (#959). To tell the design from the
start gains, rerun with `--rate-p-scale` below 1 so the other axes hold still: Quail X4's
roll design still rang on 0.4 (#959). The recorder's `sp_p`/`sp_q`/`sp_r` read NaN for the
whole run: they're written only for a body-rate setpoint.

A failed stage ends the run: its `stage_failed` line gives the reason, and the judge's pairs
are its `tried` lines (`jq -c 'select(.event == "tried" or .event == "stage_failed")'
run-N.autotune.jsonl`). Each step's response is a `step` line; the log
(`RUST_LOG=info,lapwing_sitl::autotune=debug`) adds the probes' status between them.

1. Find what the simulator's airframe does that the sim's doesn't, from a measured quantity in
   the recorder CSV. For example, the X-Plane Alia held 0.13–0.27 opposite aileron in a 20° bank
   (#537), and the Cobra rolled into its 30° banks (#635).
2. In a scratch worktree, scale the matching sim model coefficient until the sim shows the
   same quantity, and check that the sim design then fails the same way (`c_roll_r` ×2 for the Alia).
3. Sweep the fix on that sim in a throwaway `#[ignore]` test, and table the options for the
   plan. Land the scaled variant as the regression test, mutation-checked.
4. Rerun the design runs on the fix.

## Docs and close

- `docs/tuning/<type>.md`: a worked example with the script, the fits' spread, the gains,
  the hand-against-tuned step-test table, and the laps.
- The crate CHANGELOG: **Breaking (behavior):** for the gains; core's for any design fix.
- Post the design, step-test, and lap tables on the issue; the PR body links the comment.
- The PR closes the issue; tick it on its umbrella after merge.
