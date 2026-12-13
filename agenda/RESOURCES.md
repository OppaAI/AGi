# Resources, Costs, and Boundaries

_Last updated: 2026-12-13_

## Compute

- **PC** — Hermes gateway/desktop, agenda files, dashboard, Telegram capture bot,
  git/GitHub access.
- **Jetson AuRoRA** — Aiko/companion stack; not Hermes (as requested). It also
  has `~/AGi` for shared context/Aiko tools; do not add heavy services without
  checking RAM.
- **Phone** — capture device only; does not run the project.

## Software

- Hermes Agent v1.0.3 (local).
- GitHub (`OppaAI/AGi`, branch `dev`, Project #7).
- Python 3.12 venv for AGi (`AIVA/.venv`); Hermes uses its own runtime.
- `rg`/`ripgrep`, SQLite FTS5 if local search is needed.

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
- Project #7 is public — do not put private personal notes there unless that is
  intended.
- Phone captures may include sensitive ideas; the inbox is on the PC and, if you
  push the repo, potentially on GitHub. Decide what belongs in git.
- `SHARED_MEMORY.md` is a curated digest synced to the Jetson; it excludes
  transcripts, code, secrets, and Aiko's personal memory.
