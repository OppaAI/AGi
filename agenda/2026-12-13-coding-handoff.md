# Coding handoff test — 2026-12-13

_Status: done_
_Date: 2026-12-13_

_Task: Add a `## Research notes` section to `scripts/agi-review` by reading
`agenda/research/*.md` and listing filename, status, date, and title; verify
with `py_compile` and `--stdout`._

_Tool:_ opencode/Muse (`meta/muse-spark-1.3`) and a Hermes delegate, each in an
isolated worktree.
_Worktree: `~/.hermes/cache/scratch/agi-opencode-test` and
`agi-hermes-test`_

_Acceptance:_

- [x] Bounded task and acceptance criteria written before starting.
- [x] One writer; isolated worktrees, no edits to the main checkout.
- [x] Exact tests or verification commands run and recorded.

_Result:_

- opencode/Muse: ~37-line diff; added a `RESEARCH` constant, a
  `research_notes()` helper, and the section; `py_compile` passes; output lists
  both notes; no other sections changed.
- Hermes delegate: ~50-line diff; added a `field()` helper that strips comments
  and trailing underscores, skips notes without headings, and handles a missing
  research directory; `py_compile` passes; output is the same. Applied to
  `/home/oppa-ai/AGi/scripts/agi-review`.
- Comparison: both pass. The Hermes version is more robust for comments,
  missing headings, and a missing directory; the opencode version is smaller.
  Chose the Hermes version for the real repo.

_Decision / next step: Keep the Hermes version. For future handoffs, use a
worktree, fixed acceptance criteria, and exact tests; record the winner. This
note is a test log, not a research question, so it is moved to the agenda root
and no longer appears in the weekly review's research section._