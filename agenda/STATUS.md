# Status

_Last updated: 2026-12-13_

## Current focus

Stand up the project OS and capture habit so the next work session starts from a
clear agenda. Add the Hermes Inspiration page and a bounded coding/research
handoff test.

## Active goals

1. Make capture faster than remembering: PC command + phone bot.
2. Give the project a navigable interface: Hermes Inspiration sidebar
   (dashboard fallback).
3. Use the coding handoff protocol for future tasks; one note per active question.
4. Establish a weekly review that resurfaces stalled and forgotten work.

## In progress

- `agenda/` templates, `AGENTS.md` link, research template/source map; the
  model-election note is distilled.
- Coding handoff test complete; the Hermes version is applied to
  `scripts/agi-review` and includes research notes.
- Hermes Inspiration plugin installed under `~/.hermes/desktop-plugins`; verify
  in Desktop. Dashboard remains fallback.
- Desktop capture script.
- Phone capture bot (prepared; needs a messenger/bot token).

## Blocked / waiting

- Phone capture: choose Telegram (default) or another messenger, then provide a
  bot token through the local setup prompt.
- If the PC is off, a local bot cannot poll; Telegram stores updates for up to
  24 hours and they are processed when it is back. Longer outages mean misses.

## Next three actions

1. Open the Inspiration plugin in Hermes Desktop, connect `~/AGi/agenda`, and
   capture one test note; verify the full agenda views.
2. Run the first weekly review with the updated research-notes section; triage
   the inbox, pick one backlog item, and update `STATUS.md`.
3. Test the phone capture loop end-to-end once the bot token is available.

## Local interface

- Hermes: sidebar → Inspiration (capture + agenda views). Dashboard fallback:
  http://127.0.0.1:8765/ (systemd user service `agi-dashboard`).
- Desktop capture: `agi-capture "note"`; journal draft: `agi-journal-draft`;
    weekly review draft: `agi-review`.
- Phone capture: Telegram bot (setup pending token; first `/start` registers the
  chat). If the PC is off, Telegram queues updates for up to 24 hours.

## Tracking

- GitHub: `OppaAI/AGi`, branch `dev`; Project #7 has 46 items with
  Todo/In Progress/Done and milestones.
- Journal: `AIVA/journal/<YYYY-MM>/<DD-MM-YYYY>.md`; design docs in
  `docs/journal/`.
- `AGENTS.md` is the agent entry point; keep it under 100 lines if possible.

## Update rule

Update this file at the end of a meaningful work session or weekly review, not
after every small edit. If it is more than a week old, treat it as stale.
