# Shared Memory — Hermes ↔ Aiko

_Generated 2026-12-13T16:18:23 by `scripts/build_shared_memory.py`._
_This is a curated digest, not a full copy. Edit the sources on the PC, then run
`agi-sync-aiko` to refresh this file and the agenda on the Jetson._

## How Aiko should use this

- Read this at the start of an AGi project conversation when the answer depends
  on project state, goals, decisions, or resources.
- Treat `STATUS.md`/this digest as a snapshot. If freshness matters, read the
  source file (`agenda/STATUS.md`, etc.) or ask the user for the latest.
- Aiko's own memory and persona are hers. This file adds project context; it
  does not replace her memory or tell her to stop being Aiko.
- Do not treat this file as a secret store. It contains environment/process
  notes, not credentials. Do not repeat private tokens or personal data unless
  the user asks.
- If the user asks you to change plans or files, say what you would change and
  let them/the PC side apply it unless they explicitly ask you to act.

## Hermes memory — MEMORY.md

User runs opencode v2.5.1 (background service) for model eval reruns; an interactive TUI session may be active (e.g. in ~/AGi), so avoid parallel opencode runs. opencode's own memory at ~/.local/share/opencode/memory/ holds project notes: Jetson has ~7.5GB unified RAM shared by llama-server/mio-tts/Aiko/laya, and OOM surfaces as a generic internal_error.
§
AGi project: model benchmark scorecard lives in ~/AGi/diagnostic/scorecard (benchmarks/ suite guides, per-suite results/, endpoints.yaml pointing at Modal endpoints for ministral/swift/inkling; regenerate with benchmarks/scorecard_all.py). Project journal in docs/journal/.
§
AGi opencode history: 37 sessions (2026-11-06 to 12-05, ~35k messages) covering the AIVA/AuRoRA split, uv sync, llama.cpp model storage and a ROS2 node-list fix, IFEval on 5 models (models in /opt/agi/models, 2x RTX 3060 12GB), a BFCL harness, Swift/Modal scorecard token limits, dockerizing llama.cpp+rustingstrata, and read-only audit subagents. AGi sessions live in opencode's session_v2 table, not session.
§
Jetson 'AuRoRA' is an Orin Nano Super 8GB (Ubuntu 24.04.5, Python 3.12.3, JetPack 7.2.2, 6 cores, 7.3Gi RAM + 15Gi swap, ~661G free on NVMe). It runs Aiko's stack (llama-server Ministral-3B, mio-tts, laya, harrier, Aiko main.py) and was near RAM exhaustion (~95Mi free), so check headroom before adding services and ask before killing Aiko or stopping those servers.
§
Jetson 'AuRoRA' (SSH, 192.168.55.1 USB, user oppa-ai) is an Orin Nano Super 8GB: Ubuntu 24.04, JetPack 7.2.2, Python 3.12, 6 cores. LLM router runs as systemd llm-router.service on :8080 with Restart=always; no passwordless sudo, so unit edits need the user's sudo. Ministral uses q4_0 KV at ctx 8192 (batch 32/ubatch 16); harrier embeddings use f16 KV at 512 ctx.
§
AuRoRA: Hermes v1.0.2 at ~/.hermes/hermes-agent (launcher ~/.local/bin/hermes; not on non-interactive PATH — source ~/.bashrc). Gateway not running; no Nous/API key yet — `hermes gateway install` (user service) + auth next. llm-router disabled/stopped, mio-tts stopped, main.py running: Aiko's LLM offline, ~4.9GB RAM free.
§
AIVA Xorg: monitors on Intel; GNOME Shell still NVIDIA-GLX composites.

## Hermes memory — USER.md

User wants Hermes running 24/7 on the Jetson Orin Nano Super 8GB instead of the PC, to use less power.
§
User does not want Aiko's main.py or its helper processes killed to free RAM without asking.
§
User wants the PC off overnight and the agent on the Jetson for lower power; don't kill Aiko's main.py/helpers to free RAM without asking.
§
User wants no Hermes on Jetson/AuRoRA; Hermes was removed from Jetson.
§
User wants Aiko available directly in Hermes as a chat/agent using Aiko's real harness and memory — not a model-call stub or a separate WebUI-only panel; they want to talk to the same Aiko they know from WebUI.
§
User wants Aiko available as a direct Hermes chat/profile using Aiko's real WebUI harness and memory, not a model stub or the WebUI UI; Aiko's tone/persona should match her WebUI.
§
User prefers Aiko's Hermes chat to be text-only; TTS/audio generation should not delay or block text replies.
§
AGi roadmap work: don't commit until the user reviews; wants public read-only GitHub Pages pages in index.html's dark/teal/mono style, cyber courier/mono typography.

## AGi — Overview

# AGi — Overview

_Last updated: 2026-12-13_

## What AGi is

AGi is the companion infrastructure for two related runtimes:

- **AIVA** — the PC-side companion: llama.cpp router, ROS 2 Shell workspace,
  Telepathy receptor, Console WebUI, and the eval/scorecard harness.
- **AuRoRA** — the separate ROS 2 robot workspace (SCS/HRM/TMS/GMS/NES/PRs).

Aiko/GRACE is the companion mind. Most application code lives in sibling
Project-AGi repos cloned as gitignored checkouts and symlinked into
`AIVA/shell/src`; AGi tracks the launchers, `AIVA/spec.yaml`, docs, journals,
AuRoRA packages/tests, and the external component repos.

## Long-term goals

1. A reliable companion experience that remembers context without becoming a
   memory system that contradicts the code.
2. Practical robot capability, built incrementally and verifiable.
3. Systematic development: every goal has a next action, every stopped item has
   a status, and every decision has a reason.

_These are a starting skeleton. Confirm or replace them with your own priorities._

## Current focus

Stand up the project OS: agenda files, desktop + phone capture, a small dashboard,
and a weekly review. The first job is making the habit easy, not automating
everything.

## Non-goals (for now)

- No separate second brain or external memory provider until the repo + GitHub +
  journal loop is proven.
- No duplicate task lists across markdown and GitHub.
- No direct pushes to `dev` without review.
- No always-on agent swarm; one project agent with focused skills is enough.

## Definition of done for this phase

- `agenda/` exists and is referenced by `AGENTS.md`.
- Capture works from the PC and from the phone.
- A dashboard with a sidebar is open in Hermes.
- One weekly review has been run and `STATUS.md`/`ROADMAP.md` were updated.

## AGi — Roadmap

# Roadmap

_Last updated: 2026-12-13_

## Now — this week

- Project OS: `agenda/` files and `AGENTS.md` link.
- Capture from desktop (`agi-capture`) and phone (Telegram bot, once configured).
- Dashboard with sidebar, capture box, and read-only agenda views.
- First weekly review; update `STATUS.md`, `BACKLOG.md`, and GitHub Project #7.

## Next

- Draft the daily coding journal from git history + notes; you edit/confirm.
- Resume/stopped-work scan (`git branches`, TODO/FIXME, open issues, journal).
- Add labels/fields to Project #7 for area/priority/phase if the board gets busy.
- Test the phone capture loop end-to-end, including a PC restart.

## Later / only if needed

- External memory or LLM wiki if retrieval becomes a real bottleneck.
- Semantic search over journals/backlog (start with SQLite FTS5/ripgrep).
- More automation after the weekly habit is stable.
- Additional agents only for isolated, repeated jobs.

## Milestones

| Milestone | Target | Status | Notes |
|---|---|---|---|
| M0 — Project OS | this week | In progress | Files, dashboard, AGENTS.md |
| M1 — Both capture channels | this week | Pending | Phone bot needs token/platform |
| M2 — Weekly review habit | next week | Pending | Draft, review, approve |
| M3 — Journal drafting | after M1/M2 | Pending | Use existing journal format |

## AGi — Current status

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

## AGi — Backlog / parking lot

# Backlog and Parking Lot

_Last updated: 2026-12-13_

Capture here first. During a review, each item becomes one of: active, planned,
paused, someday, or delete. Do not start a new item unless it is the current
focus.

| ID | Item | Type | Status | Priority | Effort | Source | Notes |
|---|---|---|---|---|---|---|---|
| A-001 | Phone capture bot (Telegram default) | infrastructure | Active | P0 | M | this setup | Needs bot token; queues while PC off |
| A-002 | Dashboard sidebar + capture box | interface | Active | P0 | S | this setup | Open in Hermes preview |
| A-003 | Daily journal drafting from git/notes | automation | Next | P1 | M | journal | Draft only; user edits |
| A-004 | Resume/stopped-work scan | automation | Next | P1 | S | resume | Branches, TODOs, issues, journal |
| A-005 | External memory / LLM wiki evaluation | research | Someday | P3 | M | second brain | Only if retrieval hurts |
| A-006 | Shared memory digest for Aiko | integration | Active | P1 | S | this setup | `agi-sync-aiko`; test read |

## Parking lot

Anything that pops up goes here with a date and one line. Do not organize it
while you are in the middle of a task.

## Stopped / forgotten

Not inventoried yet. Use the resume scan or `gh`/git searches; add findings here
with status `Paused` and a revisit date.

## Review rules

- P0: current focus; do not let more than one item claim this.
- P1: next reasonable sprint.
- P2: scheduled/blocked.
- P3: someday; revisit only if capacity appears.
- If an item has been parked for a month, either give it a next action or delete
  it. A stale backlog is a second source of guilt, not memory.

## AGi — Decisions

# Decision Records

Short ADRs: context, decision, alternatives, consequences. Add one when a choice
is expensive to reverse or changes how you work.

## ADR-001 — Repo + GitHub as the source of truth

- **Context:** AGi is large and multi-repo; the code and docs already hold most
  project truth. A separate memory service would duplicate and drift.
- **Decision:** Use `~/AGi/agenda/` for narrative/agenda and GitHub Issues/Project
  #7 for tasks. Built-in Hermes memory for stable preferences only.
- **Alternatives:** A vector/knowledge-graph memory service; a separate wiki.
- **Consequences:** One less moving part; context must be curated in markdown.
  Add external memory later if recall across sessions becomes a real bottleneck.

## ADR-002 — One inbox, multiple capture channels

- **Context:** Brain pop-ups arrive on the PC and phone.
- **Decision:** All captures go to `agenda/inbox/`, regardless of channel. A phone
  bot (Telegram default) appends with `source: phone`; desktop appends
  `source: cli`.
- **Alternatives:** Separate notebooks per device; an always-on assistant for
  every note.
- **Consequences:** One triage surface; bot needs the PC on to poll (Telegram
  queues short outages).

## ADR-003 — Drafts before writes and pushes

- **Context:** Goals/plans change as the project evolves; automatic writes can
  create noise or bad merges.
- **Decision:** Scheduled reviews draft updates; you approve file edits and
  commits. Pushes to `dev` require explicit approval; prefer branches/PRs.
- **Alternatives:** Fully automated status/push.
- **Consequences:** Slightly slower cadence; safer history and fewer surprises.

## ADR-004 — Shared memory is a curated digest, not a copy

- **Context:** The user asked to share memory with Aiko. A full copy of sessions,
  code, and Aiko's memory would be noisy and could conflict.
- **Decision:** Generate `agenda/SHARED_MEMORY.md` from Hermes `MEMORY.md`/`USER.md`
  plus the core agenda files, and sync it to `~/AGi/agenda/` on the Jetson. Aiko
  reads it with her file tools; her own memory/persona stays hers.
- **Alternatives:** Copy all sessions; inject everything into every prompt; edit
  Aiko's memory store directly.
- **Consequences:** Aiko gets stable context without duplicate memory. Refresh
  with `agi-sync-aiko` when goals/status change. Full journals remain on the PC
  and are indexed, not copied.

## AGi — Resources / costs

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

## AGi — Resume / forgotten work

# Resume / Forgotten Work

_Last updated: 2026-12-13_

## Purpose

Find work you stopped, abandoned, or forgot — not just what is in the backlog.

## How to scan

Run the resume scan (or do it manually):

```sh
# local uncommitted/branch work
cd ~/AGi
git status --short
git branch --all --no-merged
git stash list

# TODO/FIXME markers in code/docs
rg -n --glob '!**/.venv/**' --glob '!**/node_modules/**' 'TODO|FIXME|XXX|HACK' ~/AGi | head -200

# GitHub work
gh issue list --repo OppaAI/AGi --state open --limit 100
gh pr list  --repo OppaAI/AGi --state open --limit 100

# recent journal / inbox
ls -lt docs/journal/*/*.md | head -20
ls -lt agenda/inbox/*.md | head -20
```

Then triage each item: resume with a next action, schedule it, delete it, or
leave it paused with a revisit date. Add results to `BACKLOG.md` with status
`Paused` and a source/date.

## Current state

Not scanned yet. This file is the index; `BACKLOG.md` is where findings land.

## Current inbox captures

_No captures yet._

## Journal index (recent files)

Full daily journals are in `docs/journal/`. This list is only an index.

- `docs/journal/Nov-2026/11-30-2026.md`
- `docs/journal/Nov-2026/11-29-2026.md`
- `docs/journal/Nov-2026/11-28-2026.md`
- `docs/journal/Nov-2026/11-27-2026.md`
- `docs/journal/Nov-2026/11-26-2026.md`
- `docs/journal/Nov-2026/11-25-2026.md`
- `docs/journal/Nov-2026/11-24-2026.md`
- `docs/journal/Nov-2026/11-23-2026.md`
- `docs/journal/Nov-2026/11-22-2026.md`
- `docs/journal/Nov-2026/11-21-2026.md`

## What is deliberately not here

- Full Hermes/Aiko session transcripts.
- The whole repository or model weights.
- Aiko's personal memory/persona; that stays in her own store.
- Secrets/tokens. If a token is needed, it belongs in the local environment,
  not in this shared file.
