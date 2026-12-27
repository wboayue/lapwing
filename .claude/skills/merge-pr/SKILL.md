---
name: merge-pr
description: Merge a lapwing PR once the maintainer says to merge. Covers confirming CI and verification on the head commit, squash or rebase, and merging the bottom of a PR stack without closing the PRs above it.
---

# Merge a PR

Merge only when told to. Squash vs rebase, and the `main` ruleset, are in AGENTS.md
(**Commits, PRs, and releases**).

## One PR

1. **Confirm a completed CI run on the PR's head commit:**
   `gh run list --commit $(gh pr view <n> --json headRefOid -q .headRefOid)`.
   `gh pr checks --watch` returns at once if GitHub hasn't registered the checks yet, so don't
   rely on it right after a push. CI takes longer than a foreground tool call may block: wait
   in the background (`run_in_background`), looping until `gh pr checks <n>` lists no pending
   check.
   - No run at all minutes after a push: look for a GitHub Actions incident
     (`curl -s https://www.githubstatus.com/api/v2/incidents/unresolved.json`). Events dropped
     during one aren't replayed: once it clears, close and reopen the PR to start a run.
2. **Confirm the verified commit** in the PR body's **Validation** section covers the head
   (AGENTS.md, **Builder and verifier**). If it is the head, it does. Otherwise
   `git fetch origin main <verified-sha> <head-sha>`, then
   `git range-diff <verified-base>..<verified-sha> $(git merge-base origin/main <head-sha>)..<head-sha>`:
   every commit must show `=`. If `main` was merged into the branch,
   `git show --remerge-diff --format= <merge-sha>` must also print nothing.
   - `gh pr view <n> --json closingIssuesReferences -q '[.closingIssuesReferences[].number]'`
     lists exactly the issues the PR finishes: "closes #n" anywhere in the body links it,
     prose included (#983 closed #306 early). Reword the body before merging if it lists more.
   - Dependabot PR: skip this step if both hold.
     - `gh pr view <n> --json author,files -q '.author.login, .files[].path'` prints only
       `app/dependabot` and `Cargo.lock` paths.
     - `gh api 'repos/{owner}/{repo}/pulls/<n>/commits' -q '.[] | (.author, .committer) | .login // "unknown"'`
       prints only `dependabot[bot]` and `web-flow` (GitHub). An amended commit keeps Dependabot
       as its author, so the committer counts too.
   - Line missing, or a commit that isn't `=`: stop and tell the maintainer.
   - Anything listed as not verified: report it and wait for the maintainer's go, unless they
     already accepted it.
3. **Firmware or driver PR:** the **Validation** section records the board check on the head
   (AGENTS.md, **Simulators and flight checks**): the board boots, green toggles, and the
   change's own check passes. Missing: stop and tell the maintainer; merging without the board
   check is the maintainer's explicit call.
4. Remove any local worktree that has the PR branch checked out (`git worktree list`):
   otherwise `--delete-branch` can't delete the local branch. Then merge:
   `gh pr merge <n> --squash --delete-branch` (subject `<PR title> (#id)`) or `--rebase`, as
   AGENTS.md's rule picks (follow-up commits rebase, unless one doesn't build and pass on its own
   or carries a design the PR later drops). GitHub deletes the remote
   branch on merge.
5. Pull `main` and report the merge commit.

## A PR stack

CI runs only on PRs based on `main`, so only the bottom of a stack gets checks. To merge the
bottom PR (the parent):

1. Record the parent's tip SHA.
2. **Retarget the child to `main` first:** `gh pr edit <child> --base main`. Merging with
   `--delete-branch` closes PRs still based on the parent, for good once their head is
   force-pushed.
3. Merge the parent (**One PR** above).
4. From the top of the stack: `git rebase --update-refs --onto main <old-parent-sha>`, then
   `git push --force-with-lease` each branch.
