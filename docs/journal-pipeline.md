# AGi journal pipeline contract

Live reference for the AGi repo (`~/AGi`); site root = repo root (GitHub Pages
via CNAME + `.nojekyll`).

## Pages

- `index.html` (AIVA landing), `roadmap.html` + `roadmap-data.json`,
  `journal.html` + `journal-index.json`.
- Shared look: dark/teal/mono (Courier Prime / Share Tech Mono),
  `assets/aiva-bg.jpg` background, topnav carrying Roadmap and Journal links
  (topnav + footer on index).

## Journal files

- Location: `docs/journal/<Mon>-<YYYY>/MM-DD-YYYY.md` (e.g.
  `Nov-2026/11-05-2026.md`).
- Format: `# Coding Journal — <Mon D, YYYY>`; a `## Source commits` block
  containing the repo-loop `sh` command (loop: `.` `console` `capability/*`
  `augmented-reality` `AIVA/*` `diagnostic/scorecard`); time-boxed
  `## <title> — HH:MM[–HH:MM]` narrative sections; legacy files end with a
  `## Midnight–6am (continued from …)` section — legacy window text is stale
  and never trusted.
- Canonical window: calendar day 00:00 → next midnight at FIXED UTC-7 (the
  authoring box's actual clock; the zone file disagrees with it — see the
  `JOURNAL_TZ` comment in the builder). The builder ignores window strings in
  file text.

## Builder

- `python3 scripts/build_journal_index.py [--root R] [--output P]` →
  `journal-index.json` at repo root.
- Payload: `windowRule`, `days[]` = {date, label, title, file, window,
  repos[{path, commits, insertions, deletions}], totals, tags, drafting,
  sections}.
- Stdout: exactly one of `unchanged:` / `wrote:`, then
  `days: N (first .. last)` and `commits total: X; days with tags: Y` — the
  printed range/count is the machine-checkable stage assertion (32 after the
  source-file window rewrite, 39 after the seven-day backfill, +1 per nightly
  landing).
- Tags: only letter-start `#tokens` literally in file text (code fences
  excluded, so `PR #NN` never matches). Frozen vocabulary: scorecard,
  harness, refactor, docs, eval, git, automation, plus module tags (console,
  aiva, augmented-reality). Nothing else without a team decision.
- Drafting header line, one per file, written by the generator:
  `Drafting: devopsbot (agent) — backfill pass — <utc>` /
  `Drafting: ministral @ <endpoint> — <utc>` /
  `Drafting: template-only (no LLM)`. The index carries it verbatim as
  `drafting`; the page shows the amber Template-only badge only for
  template-only, otherwise a provenance line after the window line. The stamp
  is generation time — never re-stamped on prose-only fixes.

## journal.html

- Fetches `journal-index.json` plus the per-day `.md`; hash deep links
  `#YYYY-MM-DD` and `#tag=<name>`; prev/next; day-index table; hashtag table;
  header reads `Index through <last day> · N days` (no timestamp).
- Must be served over HTTP (Pages or any static server) — `file://` cannot
  fetch the JSON.

## Fixtures and manifests

- Golden fixture (generator format reference): `scripts/fixtures/` — outside
  the scanned tree, so no exclude rule is needed. Fixture diff normalizes the
  trailing run-time token on the `Drafting:` line; everything else is strict
  byte equality.
- Merge manifests: stage the draft files into the main tree temporarily, run
  the builder with `--output` to scratch, capture, remove, re-verify the
  frozen state. Never generated from a worktree (nested repos are bare
  gitlinks there → silent undercount) and never hand-typed.

## Review / gate state

- Frontend review set (5 paths): `index.html`, `roadmap.html`,
  `journal.html`, `scripts/build_journal_index.py`, `journal-index.json`.
- Merge gates: the data merge expects `wrote:` plus a fresh pin; the
  frontend-only merge expects `unchanged:` at the same pin (a `wrote:` there
  blocks until explained). The pinned sha256 chain is re-announced at every
  merge; byte drift reopens sign-off.
- Per-day QA: each journal day re-derived from git by an independent party;
  every prose claim must trace to a commit hash in the Source block;
  hashtags must be in the frozen set; header/provenance honesty checked per
  file.

---
With this doc in the frontend PR the review set is six paths (adds `docs/journal-pipeline.md`); the builder scans only `docs/journal/`, so the doc is index-neutral by construction, not by claim.
