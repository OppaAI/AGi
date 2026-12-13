#!/usr/bin/env python3
"""Build a curated shared-memory digest for Aiko from Hermes memory + AGi agenda.

This is deliberately not "everything": full session transcripts, code, and
Aiko's own memory are not copied. The digest gives Aiko stable project context
without replacing her memory or her persona.
"""
from __future__ import annotations

from datetime import datetime
from pathlib import Path

ROOT = Path.home() / "AGi"
AGENDA = ROOT / "agenda"
MEMORY = Path.home() / ".hermes" / "memories"
OUT = AGENDA / "SHARED_MEMORY.md"


def read(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8").strip()
    except FileNotFoundError:
        return "_Missing: " + str(path) + "_"


def section(title: str, body: str) -> str:
    return f"## {title}\n\n{body.strip()}\n"


def main() -> int:
    memory_md = read(MEMORY / "MEMORY.md")
    user_md = read(MEMORY / "USER.md")
    overview = read(AGENDA / "OVERVIEW.md")
    roadmap = read(AGENDA / "ROADMAP.md")
    status = read(AGENDA / "STATUS.md")
    backlog = read(AGENDA / "BACKLOG.md")
    decisions = read(AGENDA / "DECISIONS.md")
    resources = read(AGENDA / "RESOURCES.md")
    resume = read(AGENDA / "RESUME.md")

    inbox_bits = []
    inbox = AGENDA / "inbox"
    if inbox.exists():
        for f in sorted(inbox.glob("[0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9].md"), reverse=True)[:3]:
            lines = [ln for ln in f.read_text(encoding="utf-8", errors="replace").splitlines() if ln.startswith("- ")]
            if lines:
                inbox_bits.append(f"### {f.stem}\n\n" + "\n".join(lines[:30]))
    inbox_text = "\n\n".join(inbox_bits) if inbox_bits else "_No captures yet._"

    journal = ROOT / "docs" / "journal"
    journal_files = sorted(
        (p for p in journal.glob("*/*.md")
         if p.parent.name != "Archive-AuRoRA-P1M1"),
        reverse=True)[:10] if journal.exists() else []
    journal_index = "\n".join(f"- `{j.relative_to(ROOT)}`" for j in journal_files) if journal_files else "_No journal files found._"

    text = f"""# Shared Memory — Hermes ↔ Aiko

_Generated {datetime.now().isoformat(timespec='seconds')} by `scripts/build_shared_memory.py`._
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

{memory_md}

## Hermes memory — USER.md

{user_md}

## AGi — Overview

{overview}

## AGi — Roadmap

{roadmap}

## AGi — Current status

{status}

## AGi — Backlog / parking lot

{backlog}

## AGi — Decisions

{decisions}

## AGi — Resources / costs

{resources}

## AGi — Resume / forgotten work

{resume}

## Current inbox captures

{inbox_text}

## Journal index (recent files)

Full daily journals are in `docs/journal/`. This list is only an index.

{journal_index}

## What is deliberately not here

- Full Hermes/Aiko session transcripts.
- The whole repository or model weights.
- Aiko's personal memory/persona; that stays in her own store.
- Secrets/tokens. If a token is needed, it belongs in the local environment,
  not in this shared file.
"""
    OUT.write_text(text, encoding="utf-8")
    print(f"Wrote {OUT} ({len(text)} chars)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
