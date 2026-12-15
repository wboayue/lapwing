---
name: release
description: Release lapwing's published crates (changelogs, release PR, tags, GitHub releases, crates.io). Use only when the maintainer asks for a release.
disable-model-invocation: true
---

# Release

Changelog and new-crate rules are in AGENTS.md (**Commits, PRs, and releases**); this is the
release itself.

1. The RealFlight suite passes on `main` for each airframe
   ([verification](../../../docs/architecture/verification.md);
   [#819](https://github.com/wboayue/lapwing/issues/819), planned: until then, a
   flight-check of `hover.csv` and `figure_eight.csv` on the QuadCopterX,
   `explora_transition_lap.csv` on the eXplora, and `cobra_transition_lap.csv` on the Titan
   Cobra), on the maintainer's go. A release with firmware changes also passes the board suite
   ([#820](https://github.com/wboayue/lapwing/issues/820), planned).
2. `cargo publish --workspace --dry-run --locked`.
3. A `Release x.y.z` PR: each changelog's `[Unreleased]` becomes `## [x.y.z] - YYYY-MM-DD`
   under a fresh `[Unreleased]`, with links (`compare/<crate>-vx.y.z...HEAD`,
   `releases/tag/<crate>-vx.y.z`). Before that, tidy each section: one heading of each kind,
   in Keep a Changelog order, and every **Breaking** checked for the right mark (**Breaking
   (behavior):** when unchanged code flies differently).
4. After it merges, annotated `<crate>-vx.y.z` tags on the merge commit, pushed
   (`just tag <crate> <version>`; `just versions` lists them).
5. GitHub releases in the [release notes format](release-notes.md): the `lapwing` tag
   gets the umbrella notes, built from every changelog, and is latest; each other tag gets
   thin notes linking to it (`--latest=false`). Draft the umbrella first (`--draft`) and show
   it to the maintainer before publishing. Pass notes with `--notes-file`.
6. `cargo publish --workspace --locked` (dependency order, waits for indexing). On a 429 for
   a new crate name, publish the rest with `-p <crate>` after the given wait.
