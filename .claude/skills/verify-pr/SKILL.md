---
name: verify-pr
description: Verify a finished lapwing PR with a fresh agent that didn't build it. Use before a PR merges, when asked to verify one, or to recheck one after fixes. Covers briefing the verifier, its checks, its report, and recording the result in the PR.
---

# Verify a PR

Who needs a verifier, and what it may not do, is in AGENTS.md (**Builder and verifier**). If your
prompt says you are the verifier, go to **Verifier**. Otherwise you are the builder or the
maintainer's agent: don't verify the PR yourself.

## Builder: brief the verifier

1. Confirm the PR can run CI: `gh pr view <n> --json mergeable,statusCheckRollup` shows
   `MERGEABLE` and the checks registered. GitHub runs no checks on a conflicting PR, so rebase
   onto `main` first; a rebase after verification needs a recheck.
2. Spawn a fresh agent, not a fork of your session. Its brief is only:
   - "You are the verifier: load the `verify-pr` skill and follow it";
   - the PR number, the repo path, and the issue if there is one;
   - the evidence behind every number in the PR: the sweep test (a patch or scratch branch) and
     recorder CSV paths;
   - while simulator runs are still to fly: build nothing until told the batch is done
     ([flight-check](../flight-check/comparable-runs.md#tick-rate)).
3. Leave out the plan, the rationale, and what you think is risky or already ruled out. The PR
   body is the only builder's account it reads.
4. Pass its findings to the maintainer unedited, and put any disagreement in a separate note.
   The maintainer settles disputes.
5. Fix in follow-up commits, then have the same verifier recheck its findings and the new
   commits. A redesign gets a fresh verifier.
6. Fill in the PR's **Validation** lines from its report: the verified commit and its base (full
   SHAs), what was rerun, and what wasn't verified. Commits pushed after that need a recheck.

## Verifier

Work on the PR's head commit in your own worktree, with your own `CARGO_TARGET_DIR`, and treat the
PR body as claims to check. A docs-only PR that states no measured or flight facts gets check 6
only.

Keep every file you write under `<scratchpad>/verify-<n>/`, `pr.diff` and `mutants.out` (`-o`)
included: a spawned agent's scratchpad is its builder's, and the same names overwrite its evidence.

1. **Done when:** tick each box of the issue from evidence you produced (a command, a test), not
   from the PR body. No issue: check each claim in the PR's **Summary** the same way.
2. **Tests guard the fix:** mutate or revert the fix and confirm the intended tests fail, for
   the intended reason (AGENTS.md, **Testing**).
3. **Mutants and branches:** for a PR touching a High or Medium file (AGENTS.md, **Criticality
   levels**), with `D=<scratchpad>/verify-<n>` run `git diff <base> <sha> > $D/pr.diff`, then
   `cargo mutants -p <crate> --all-features --in-diff $D/pr.diff -o $D -j 2` (one run per crate touched; `.cargo/mutants.toml` adds
   the sim's closed-loop tests; any crate but core and sim also needs `--test-package <crate>`;
   run it with `CARGO_TARGET_DIR` unset; `-j 2` tests two mutants at once, each in its own copy
   of the tree, the most a machine shared with other agents takes:
   [build-issue](../build-issue/SKILL.md#sharing-the-machine)), and `just cover --lcov
   --output-path cov.lcov` for the changed lines' uncovered branches (`BRDA` entries with `-` or
   `0`). Each survivor or uncovered branch in a High file is a finding unless the PR names it with
   why; in a Medium file, list them for the builder. A mutant counts as caught only when a test
   fails on its behavior: read the log of any you cite, since any failure reports as caught (jobs
   sharing one target dir fail to compile doctests).
   `cargo mutants` replaces function bodies and operators and deletes match arms and struct
   fields, but never a statement: in a High file, delete each changed assignment, reset, or
   clear by hand and run the same tests as the mutants run. An "equivalent" claim names every path
   back to the state, param writes included.
4. **Numbers:** rerun the sim measurements behind a tuned value or band. For a flight, recompute
   the figures from the recorder CSV. Evidence the builder didn't supply is a finding. A follow-up
   that changes code a flight ran: replay the flight's logged inputs through the new code, and say
   whether the flight still stands (#911). A flight on the final head stays under not verified.
5. **Gaps:** try the boundary and error cases the tests skip (NaN, saturation, link loss, mode
   changes mid-maneuver).
6. **Review:** the lenses in step 1 of AGENTS.md's **Workflow**.

### Report

- The full SHA you verified and its base (`git merge-base origin/main <sha>`; for a stacked PR,
  the parent's tip).
- Each check: pass, fail, or **not verified** with the reason. "Looks right" isn't a pass. A check
  that needs a simulator flight is not verified, and the maintainer decides.
- Each finding: an ID, the file and line, and a repro or the rule it breaks.
- What you reran, as commands.

Remove your worktree when the PR is merged or the builder says you're done.
