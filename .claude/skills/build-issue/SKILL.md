---
name: build-issue
description: Build one lapwing issue as a spawned builder agent, alone or beside other builders, from plan to an open PR. Use when told to build an issue as an agent. Covers the worktree, sharing the machine (load, holds for flights), what a builder may not do, and the report back.
---

# Build an issue

The builder's job is in AGENTS.md (**Builder and verifier**, **Workflow**, **Pre-PR checklist**);
follow it. This adds what holds when the maintainer's agent spawns you to build one issue, often
beside other agents on the same machine; its paths and commit identity are the maintainer's.
Whoever spawned you is "main": it runs simulator flights, spawns the verifier, and merges.

**Models** (AGENTS.md, **Builder and verifier**): the plan and its review run on Fable, the build
on Opus. Main spawns you with `model: opus`, and hands you the plan when it has one.

## Steps

1. `gh issue view <n>` and the code it names. Without a plan from main, spawn a planner with
   `model: fable` (not a fork: a fork keeps your model), briefed with the issue and this step:
   it plans, reviews the plan against the Workflow lenses, and returns both. Keep them in a
   scratch dir. A flight-behavior fix measures its candidates with a throwaway `#[ignore]` sweep
   first; the planner puts the table in the plan. Being told to build the issue is the go past
   the plan.
2. **Worktree:** `git worktree add /Users/wboayue/projects/worktrees/lapwing/<n>-<slug>
   -b <n>-<slug> origin/main`, with `CARGO_TARGET_DIR=<worktree>/target`. Never work in the
   main checkout.
3. Implement with tests; show each guarding test fails with the fix reverted (AGENTS.md,
   **Testing**). Mutants per the file's criticality level: `CARGO_TARGET_DIR` unset, and
   `--test-package <crate>` for any crate but core and sim (AGENTS.md, **Commands**); in a High
   file, also delete each changed assignment, reset, or clear by hand and confirm a test fails.
4. Run the **Pre-PR checklist**. Commit with the maintainer's identity
   (`-c user.email=wil@wsblabs.com -c user.name="Wil Boayue"`), no Claude attribution.
5. Push and open the PR with `gh pr create --body-file`: summary, scenario and repro, numbers
   with their source, a **Validation** placeholder, and `Closes #n` only if every Done-when box
   is ticked.
6. Report to main and stop. Fix what main relays from the verifier as follow-up commits (not
   amends), push, and report each new head. In a High file, run the mutants on the follow-up's
   own diff before pushing (`git diff <last-verified-sha> > <scratch>/fix.diff`, before any
   rebase, then `--in-diff <scratch>/fix.diff`): deleting the fix by hand doesn't show a flipped
   sign or comparison, and a survivor costs another recheck. A PR with follow-up commits is
   rebase-merged, so each commit must pass format and lint alone: before pushing, run
   `git rebase -x 'cargo fmt --all --check && just lint' "$(git merge-base origin/main HEAD)"`
   (keeps the base) and squash a failing unpushed commit into the one that fixes it. A failing
   commit already pushed: report it, and main settles the squash at merge (a commit that
   failed lint alone cost a squash and force-push at merge, #903). If `main` moved and the PR
   conflicts, rebase and say so: the verifier rechecks with a range-diff.

## Sharing the machine

- **Load:** before each heavy build, test, sweep, or mutants run, wait until the 1-minute load
  (`sysctl -n vm.loadavg`) is under 12, with an until-loop run in the background (a foreground
  `sleep` is blocked). Set `CARGO_BUILD_JOBS=4`, which covers cargo, `just`, and the builds
  inside `cargo mutants`, and give `cargo mutants` `-j 2` at most (each job builds and tests on
  its own): three builders at full parallelism held the load at 40–78.
- **HOLD:** main sends HOLD before a simulator flight. Stop running cargo with SIGINT, check
  that none of its children are left
  ([tick rate](../flight-check/comparable-runs.md#tick-rate)), start nothing, and wait for RESUME.
  Git and reading are fine.
- **No simulator:** never launch RealFlight or X-Plane. When the issue needs a flight, finish
  everything else, then report the exact commands: built binaries, script, `watch_run` limits,
  what to read from the recording, and whether someone must be at a ground station or the
  sticks.
- **Board:** one agent uses the ARK FPV at a time. Ask main before `just fw-flash`, `fc_diag
  --serial`, or anything else on its USB port, and report what firmware it runs after.
- **No verifier, no merge:** main spawns the verifier (verify-pr) and merges (merge-pr).

## Report

Your last message, concise: the PR number and head SHA; each Done-when box and the evidence that
ticks it; mutants and coverage; the evidence paths a verifier needs (sweep patches, CSVs,
captures); what isn't done and why; the flight commands if one is needed.
