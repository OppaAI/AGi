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
ls -lt AIVA/journal/*/*.md | head -20
ls -lt agenda/inbox/*.md | head -20
```

Then triage each item: resume with a next action, schedule it, delete it, or
leave it paused with a revisit date. Add results to `BACKLOG.md` with status
`Paused` and a source/date.

## Current state

Not scanned yet. This file is the index; `BACKLOG.md` is where findings land.
