---
name: reflect
description: Look back over a lapwing session for lessons that should change AGENTS.md, docs, skills, or memory, and propose each edit in its one home. Use when the maintainer asks to reflect, or to update AGENTS.md, context, skills, or memory from a session; never on your own.
---

# Reflect on a session

Finds what a session taught that a future agent would act on differently, and proposes where
each lesson goes. It writes nothing until the maintainer approves the proposal.

## Rules

- **Propose, then edit.** The first output is the table (step 4); edits wait for the
  maintainer's go, on the rows they pick.
- **One home per lesson.** Each lesson lands in one place (the map under **Docs follow the
  code** in AGENTS.md); others link to it.
- **AGENTS.md stays lean.** A new rule there names the failure behind it (`#n` when there is one); a lesson that
  belongs to one procedure goes in that procedure's skill instead. Flag any row that grows
  AGENTS.md.
- **Edit before adding.** Prefer sharpening an existing sentence over a new one; a lesson an
  existing rule already covers but didn't prevent may mean that rule is unclear: reword it.
- **Recalled memory is a claim.** Before building on a memory, check that the file, flag, or
  issue it names still exists; a memory found wrong is corrected or deleted in the proposal.
- **Nothing found is an answer.** Say "no changes" when no lesson passes the filter.

## Steps

1. **Gather evidence.** Read the live conversation. When it was compacted, also read the
   transcript, which the compaction summary names
   (`~/.claude/projects/<cwd, / and . as ->/<session id>.jsonl`): a summary drops corrections. Look for:
   - **Corrections:** the maintainer redirected the work ("stick to green and blue LEDs").
   - **Rework:** a step done twice, a check that passed but was wrong (#825 passed every host
     check and the board stayed dark, #829), a fix that needed a follow-up commit.
   - **Time sinks:** debugging that took many rounds, and the technique that ended it.
   - **Facts learned** about hardware, a simulator, or a tool (the ROM DFU bootloader won't
     upload RAM).
   - **Rule friction:** a rule that was unclear, missing, contradictory, or followed and still
     not enough.
   - **Confirmed choices:** a non-obvious approach the maintainer approved.
2. **Filter.** Keep a lesson only if it would change what a future agent does. Drop it when it
   is already recorded (grep `AGENTS.md`, `architecture.md`, `docs/`, `.claude/skills/`, and the
   memory directory beside the transcripts, `~/.claude/projects/<cwd>/memory/`, first), one-off, readable from the code or git history, or tracked by an
   open issue.
3. **Route** each lesson to its home:

   | Lesson | Home |
   |---|---|
   | A rule every change follows | `AGENTS.md` (with its failure, `(#n)`) |
   | A procedure run on demand | the skill that runs it, or a new skill |
   | A measured simulator or flight fact | `docs/findings/` |
   | How to configure a part | `docs/hardware/<part>.md` |
   | A subsystem's design or rationale | `docs/architecture/` (summary in `architecture.md`) |
   | How to tune an airframe type | `docs/tuning/` |
   | A crate's usage or features | its `README.md` |
   | A term | `docs/glossary.md` |
   | How the maintainer works | memory, `feedback` |
   | Ongoing state not in the repo | memory, `project` |
   | Who the maintainer is; a pointer to an outside source | memory, `user`; `reference` |
   | Work still to do | a GitHub issue (task template), never memory |
   | Anything else | its home in the map under **Docs follow the code** |

4. **Propose** one table, a row per lesson: the lesson, its evidence (what happened, with
   `#n`), its home, and the edit in a line or two. Mark rows that grow AGENTS.md.
5. **Apply on the go:**
   - Repo edits: one worktree, one docs PR; its review or verifier per **Builder and verifier**
     in AGENTS.md.
   - Memory: write or update the file, then its one-line pointer in `MEMORY.md`.
   - Issues: file with the task template; link them from the table.
