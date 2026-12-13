# AGi Project OS

This folder is the deliberate agenda for AGi. It sits next to the code and the
existing daily journal; it is not a replacement for either.

## The loop

1. **Capture** — anything that pops up goes to `inbox/` immediately. Do not switch
   tasks to chase it.
2. **Plan** — at the start of a session, read `OVERVIEW.md`, `ROADMAP.md`,
   `STATUS.md`, and `BACKLOG.md`. Pick one outcome or next action.
3. **Work** — do the one thing. If a new idea appears, put it in the inbox.
4. **Record** — at the end, update `STATUS.md`, move the relevant GitHub Project
   #7 item, and add a decision only if the choice mattered. Link the journal.
5. **Review** — once a week, clear the inbox, resurface stopped/forgotten work,
   prune the backlog, and draft the next week. Drafts first; you approve writes.

## Agent integration

- One main Hermes agent owns the repo. Use `delegate_task` for bounded
  coding/research subtasks; give it a worktree and a fixed output.
- Coding handoff to opencode/Muse: repo, branch/worktree, files, acceptance
  criteria, exact tests; one writer per repo/file; bring the diff/test result
  back.
- Research: one note per active question in `research/`; raw captures stay in
  `inbox/`; the weekly review distills notes and updates decisions/backlog/resources.
- No permanent coding/research agents until a repeated task needs isolation;
  the Inspiration page is a capture/view surface, not an agent trigger.

## Quick start

- `agi-capture "a thought"` — save a brain pop-up from the PC.
- `agi-journal-draft` — draft today's coding journal from git history.
- `agi-review` — draft the weekly review from inbox, backlog, journals, and git.
- Hermes: sidebar → Inspiration (capture + full agenda views). First use: choose `~/AGi/agenda`. The `:8765` dashboard remains a fallback until the plugin is verified.
- Phone: run `agi-telegram-setup` once with a bot token, then send `/start` to
  the bot. Any other text is appended to the inbox. See `PHONE_CAPTURE.md`.

## File map

| File | Use |
|---|---|
| `OVERVIEW.md` | Vision, long-term goals, current phase, non-goals |
| `ROADMAP.md` | Now/Next/Later, milestones, short-term goals |
| `STATUS.md` | Current snapshot: active goals, blocked, next three actions |
| `BACKLOG.md` | Ideas, features, paused/stopped work, priorities |
| `DECISIONS.md` | Short decision records (ADRs) |
| `RESOURCES.md` | Compute, services, accounts, costs, free tiers |
| `RESUME.md` | How to find work you stopped or forgot |
| `inbox/` | Capture queue; append-only until triaged |
| `research/` | Distilled notes, one per active question; raw captures stay in `inbox/` |
| `PHONE_CAPTURE.md` | One-time Telegram bot setup and troubleshooting |

## Rules

- GitHub Issues and Project #7 are the task tracker. These files are the agenda
  and context. Do not duplicate the full task list in both.
- One writer per file at a time. If Hermes and you edit simultaneously, check
  the diff before committing.
- Keep `STATUS.md` short. It is a snapshot, not a journal.
- Capture first, triage later. A messy inbox is fine; a missing capture is not.
- Research notes are distilled; raw captures stay in `inbox/`.
- Before pushing anything to `dev`, review the diff. Prefer a branch/PR unless
  you explicitly say otherwise.
