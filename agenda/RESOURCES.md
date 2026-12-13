# Resources, Costs, and Boundaries

_Last updated: 2026-12-13_

## Compute

- **PC** — Hermes gateway/desktop, agenda files, dashboard, Telegram capture bot,
  git/GitHub access.
- **Jetson AuRoRA** — Aiko/companion stack; not Hermes (as requested). Do not add
  heavy services without checking RAM.
- **Phone** — capture device only; does not run the project.

## Software

- Hermes Agent v1.0.3 (local).
- Hermes Desktop plugin: Inspiration (sidebar capture + agenda views) under `~/.hermes/desktop-plugins/`.
- GitHub (`OppaAI/AGi`, branch `dev`, Project #7).
- Python 3.12 venv for AGi (`AIVA/.venv`); Hermes uses its own runtime.
- `rg`/`ripgrep`, SQLite FTS5 if local search is needed.

## Source map

| Layer | Canonical copy | Notes |
|---|---|---|
| Code | Each repo (AGi, Project-AGi modules, AuRoRA) | AGi tracks launchers/spec/docs; components are external repos |
| Tasks | GitHub OppaAI/AGi Project #7 + Issues | Do not duplicate the full task list in markdown |
| Capture | `agenda/inbox/YYYY-MM-DD.md` | Hermes Inspiration page, `agi-capture`, Telegram |
| Research/notes | `agenda/research/` | Distilled notes; raw outputs stay in inbox/tool chats |
| Narrative/decisions | `agenda/OVERVIEW.md`, `ROADMAP.md`, `STATUS.md`, `DECISIONS.md` | Drafts first; user approves |
| Daily evidence | `AIVA/journal/...`, `docs/journal` | Journal entries; design docs |

## Active threads

- AIVA/Grace Phase 0 — parts, architectures/frameworks, model election (brain/mind); note distilled, A/B screen next.
- Project OS — capture, weekly review, Hermes Inspiration page.
- Agent integration — opencode/Muse vs Hermes delegate coding handoff; research note template.
- AuRoRA — separate robot workspace, later.

## Services and accounts

- **GitHub** — OppaAI/AGi; Project #7 (46 items). Repo/project visibility:
  Project #7 is public; verify repo visibility before sensitive notes.
- **Telegram** — phone capture bot ready (free); needs bot token and first
  `/start` to register your chat.
- **LLM APIs** — free tiers to evaluate (Groq/Gemini/OpenRouter etc.); rates and
  free tiers change. Do not assume a free tier will last.
- **External memory** — not enabled. Honcho/Hindsight are optional/self-hostable
  later; they add a service and usually an LLM cost.

## Cost notes

- GitHub, markdown, local Hermes, and Telegram bot polling are free at the basic
  level.
- LLM API usage, hosted memory services, and tunnels/VPNs may cost; check before
  enabling.
- Keep secrets out of the repo: `~/.hermes/.env`, `~/.agi/`, and similar. The
  dashboard/capture scripts should not log tokens.

## Data/privacy

- The repo is the durable copy; the inbox is a working queue.
- Research notes in `agenda/research/` are distilled; raw outputs stay in the inbox/tool chats. Keep sensitive notes out of the public repo.
- Project #7 is public — do not put private personal notes there unless that is intended.
- Phone captures may include sensitive ideas; the inbox is on the PC and, if you
  push the repo, potentially on GitHub. Decide what belongs in git.
