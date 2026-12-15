# AGi — repository instructions

AGi is a monorepo for two runtimes: **AIVA**, the PC-side companion (llama.cpp
router, ROS 2 Shell workspace, Telepathy receptor, Console WebUI), and
**AuRoRA**, the separate ROS 2 robot workspace (SCS/HRM/TMS/GMS/NES/PRs).
Launchers live in `AIVA/`; `AuRoRA/` is the tracked ROS 2 workspace
(`src/{scs,hrs,tms,gms,nes,prs}`); root `index.html`/`assets/` is the Pages front
door and `.github/workflows/` holds CI. Project-AGi is the GitHub org holding
the module repos; that set is open-ended and grows without bound.
`docs/ARCHITECTURE.md` is the authoritative runtime map.

## Project agenda

For deliberate work, read `agenda/OVERVIEW.md`, `ROADMAP.md`, `STATUS.md`, and
`BACKLOG.md` before starting. Capture new ideas with
`agi-capture "..."` into `agenda/inbox/`, then return to the task. Update
`agenda/STATUS.md` and the relevant GitHub Project #7 item at the end; do not
duplicate the full task list in both. For agent handoffs and the research note
convention, see `agenda/README.md`.

## Modules

Project-AGi is the org; each repo is a module candidate, and the set grows to
hundreds or thousands. AGi must discover modules instead of carrying a hardcoded
list in `setup.sh`: clone each at `dev`, then wire by type — ROS packages into
the Shell workspace (colcon), Python packages editable pip. Adding a module
should need no AGi launcher edit. `setup.sh` still hardcodes the core clones/links,
and the workspace has 15 checkouts/submodules; that bootstrap baseline is not
the model. New modules go through discovery, and a new AGi code path for one is
a bug. `rnd_lab`/`testzone` are sandboxes and `.github` is the org profile, not
modules.

## Dev environment

- Ubuntu 24.04 + ROS 2 Jazzy (`/opt/ros/jazzy/setup.bash`), `colcon`, `rosdep`;
  Python 3.12 venv at `AIVA/.venv` (`--system-site-packages` so it imports
  `rclpy`/`httpx`); Node 22+ for console JS tests.
- Bootstrap: `AIVA/setup.sh`. First run copies `.env.example` to `AIVA/.env`
  and exits — review it, rerun. It wires the core modules, installs editable
  Python packages, runs `rosdep install`, builds the Shell workspace.
  `AIVA_SKIP_LLM=1` skips Docker LLM backends (no GPU).
- Run: `AIVA/launch.sh` — builds the Shell workspace, starts the llama.cpp
  router on :9931 (systemd `aiva-brain.service` if present), rosbridge on
  :9090, `telepathy_receptor`, WebUI on :13520, then waits and opens a browser.
  Ctrl+C stops what it started; `AIVA_START_CHAT=0` skips chat. This is the
  AIVA/Telepathy path, not AuRoRA's `ras/ras.launch.py`.
- AuRoRA is separate: build it and run `ros2 launch ras/ras.launch.py` from the
  built workspace (it reads `~/.agi/ras/aurora.yaml`). AIVA doesn't start it.

## Build & test

Verified from the repo root. Use `AIVA/.venv/bin/python` (3.12) — it has pytest
and the editable packages; don't substitute another interpreter.

```bash
# syntax checks CI runs
bash -n AIVA/launch.sh
bash -n AuRoRA/launch.sh

# pytest for AuRoRA + console (needs shared components importable)
PYTHONPATH=AIVA/telepathy:AuRoRA/src/telepathic_management:AuRoRA/src/cryptic_signal_core:AuRoRA/src/tms \
  AIVA/.venv/bin/python -m pytest -q AuRoRA/tests console/test

# memory library tests (editable install in the venv)
AIVA/.venv/bin/python -m pytest -q AIVA/mind/memory/tests

# console canvas/chat JS (node:test, no browser or GPU)
node --test console/test/test_canvas.cjs
node --test console/test/test_chat_history.cjs
```

The PYTHONPATH is required: plain `pytest` from the repo root fails collection
with `ModuleNotFoundError: cryptic_signal_core` / `telepathic_management`.
After a `colcon build` you can instead `source AIVA/shell/install/setup.bash`.

## Conventions

- Commit subjects are `scope: imperative` (`launch.sh:`, `fix:`, `chore:`,
  `config:`, `feat:`, `refactor:`); merges are `Merge pull request #N from ...`.
- Launchers are bash with `set -Eeuo pipefail` and resolve paths through
  `AIVA/spec.yaml` via `AIVA/wakeup.py`; don't hardcode absolute component paths.
- `AIVA/spec.yaml` owns core routes; `AIVA/.env` holds non-secret overrides
  (sourced as Bash, trusted only). Never commit `.env`; weights are gitignored.
- Daily journals live in `docs/journal/<Mon-YYYY>/<MM-DD-YYYY>.md` with a
  "Source commits" block for the calendar-day fixed UTC-7 window (00:00-06:00
  stays on its date, labelled continued from the previous day); archived AuRoRA
  milestone docs are in `docs/journal/Archive-AuRoRA-P1M1/`.
- Update `docs/ARCHITECTURE.md` when a component boundary, process, topic, or
  data path changes; keep proposed robot integration separate from implemented code.
- AuRoRA ROS packages ship ament linter tests (`test_flake8.py`,
  `test_pep257.py`, `test_copyright.py`).

## Pitfalls

- AIVA/launch.sh starts the Telepathy receptor and Console, not AuRoRA; AIVA
  chat uses `/telepathic/response`, not AuRoRA's TMS topics.
- Ports are fixed: 9931 llama router, 8080 RustingStrata (optional, off),
  9090 rosbridge, 13520 WebUI gateway. launch.sh refuses to start if 9090 or
  13520 is bound; find the stale listener with
  `sudo ss -ltnp 'sport = :9090'` (or `:13520`) and stop only that process.
- If `AIVA/.venv` can't import `rclpy`/`httpx`, launch.sh exits with
  instructions to recreate it with `--system-site-packages`; recreating the venv
  means rerunning setup. The first setup run exits after creating `.env`.
- The repo symlinks into gitignored checkouts (`AuRoRA/src/telepathic_management`
  → `console`, `AuRoRA/src/cryptic_signal_core` → `AIVA/cypher`), created by
  setup. Don't archive the whole tree for Pages; the front-door workflow stages
  only `index.html`, `AIVA/install.sh`, and `assets/`.
- Changes in gitignored component directories don't show in `git status` here
  and won't be committed by AGi — commit in the component repo (or submodule).
  Don't add a module by growing a hardcoded setup.sh list; that is the trap at scale.