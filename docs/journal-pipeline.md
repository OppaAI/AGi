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
- Format: `# Dev Journal — <Mon D, YYYY>`; a `## Source commits` block
  containing the repo-loop `sh` command (loop: `.` `console` `capability/*`
  `augmented-reality` `AIVA/*` `diagnostic/scorecard`); time-boxed
  `## <title> — HH:MM[–HH:MM]` narrative sections; after-midnight work opens
  the entry as a `## Midnight–6am (continued from …)` section.
- Canonical window: calendar day 00:00:00 → 23:59:59 at FIXED UTC-7 (the
  authoring box's actual clock; the zone file disagrees with it — see the
  `JOURNAL_TZ` comment in the builder). Work from 00:00–06:00 stays on its
  own date, labelled continued from the previous day. The builder ignores
  window strings in file text.

## Builder

- `python3 scripts/build_journal_index.py [--root R] [--output P]` →
  `journal-index.json` at repo root.
- Payload: `windowRule`, `days[]` = {date, label, title, file, window,
  repos[{path, commits, insertions, deletions}], totals, tags, drafting,
  sections, words}. When a nested checkout is absent on the machine running
  the builder, that day's previously indexed repo stats are preserved rather
  than zeroed — but only if they were indexed under the same window; stats
  from a superseded window convention are never carried over. Rerun on the
  box with the checkouts to re-derive them.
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

- All-text dev-blog layout: latest entry featured by default, article column
  with readable typography, sidebar with recent posts and an archive-by-month
  table (click a day number to jump), tag chips, per-entry info table (date,
  window, tags, commits, +/-, repos, sections/words, file), prev/next day
  arrows at top and bottom, day-index table, hashtag table.
- Fetches `journal-index.json` plus the per-day `.md`; hash deep links
  `#YYYY-MM-DD` and `#tag=<name>`; header reads
  `Index through <last day> · N days` (no timestamp).

## Adding a new entry

1. Write `docs/journal/<Mon>-<YYYY>/MM-DD-YYYY.md` in the established format
   (title, tags line, Source commits block with the calendar-day window,
   time-boxed sections, midnight–6am continued section when applicable).
2. Run `python3 scripts/build_journal_index.py` — it auto-discovers the new
   file and refreshes `journal-index.json`; `journal.html` picks it up as the
   latest post, archive and recent-posts lists included.
3. Commit the entry and the refreshed index together.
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
