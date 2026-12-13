# Status

_Last updated: 2026-12-13_

## Current focus

Stand up the project OS and capture habit so the next work session starts from a
clear agenda instead of a pop-up.

## Active goals

1. Make capture faster than remembering: PC command + phone bot.
2. Give the project a navigable interface: dashboard sidebar in Hermes.
3. Establish a weekly review that resurfaces stalled and forgotten work.

## In progress

- `agenda/` templates and `AGENTS.md` link.
- Desktop capture script.
- Dashboard server/page.
- Phone capture bot (prepared; needs a messenger/bot token).
- Shared-memory digest for Aiko (`agenda/SHARED_MEMORY.md` + sync script).

## Blocked / waiting

- Phone capture: choose Telegram (default) or another messenger, then provide a
  bot token through the local setup prompt.
- If the PC is off, a local bot cannot poll; Telegram stores updates for up to
  24 hours and they are processed when it is back. Longer outages mean misses.

## Next three actions

1. Finish the dashboard and open it in the Hermes preview pane.
2. Run the first capture from the PC and add one phone capture once the bot is
   configured.
3. Run a short first review: triage the inbox, pick one backlog item, update
   `STATUS.md`.

## Local interface

- Dashboard: http://127.0.0.1:8765/ (systemd user service `agi-dashboard`).
- Desktop capture: `agi-capture "note"`; journal draft: `agi-journal-draft`;
  weekly review draft: `agi-review`.
- Phone capture: Telegram bot (setup pending token; first `/start` registers the
  chat). If the PC is off, Telegram queues updates for up to 24 hours.
- Shared memory: `agi-sync-aiko` rebuilds `SHARED_MEMORY.md` and syncs `agenda/`
  to the Jetson Aiko host.

## Tracking

- GitHub: `OppaAI/AGi`, branch `dev`; Project #7 has 46 items with
  Todo/In Progress/Done and milestones.
- Journal: `docs/journal/<YYYY-MM>/<DD-MM-YYYY>.md`; archived AuRoRA
  milestone docs in `docs/journal/Archive-AuRoRA-P1M1/`.
- `AGENTS.md` is the agent entry point; keep it under 100 lines if possible.

## Update rule

Update this file at the end of a meaningful work session or weekly review, not
after every small edit. If it is more than a week old, treat it as stale.
