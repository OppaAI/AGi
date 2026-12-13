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
