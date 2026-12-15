#!/usr/bin/env python3
"""Build journal-index.json for journal.html.

Scans docs/journal/**/*.md (files named MM-DD-YYYY.md), parses each file's
Source commits repo loop, and re-runs git against the CANONICAL window --
calendar day 00:00:00-23:59:59 at the box's fixed UTC-7 wall clock (see
JOURNAL_TZ), so 00:00-06:00 work stays on its own date (labelled continued
from the previous day in the entry text), never taken from the file text --
to get per-repo commit counts and +/- line totals. When a nested
checkout is absent on this machine, previously indexed stats for that day are
preserved instead of being zeroed.
Hashtags are only the #tokens actually present in the journal text (code
fences excluded), so the index never invents tags.

Draft contract: unfinalized journal drafts live OUTSIDE docs/journal/. As
belt-and-braces, any file under a dot-prefixed or underscore-prefixed
directory is ignored even if it lands there, so a stray draft can never
leak into the index and inflate the day count.

The nightly generator should write the new journal file, then run this script
to refresh journal-index.json; journal.html fetches both the index and the
per-day .md files.
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
from datetime import datetime, time, timedelta, timezone
from pathlib import Path

REPO_LIST_RE = re.compile(r"for\s+d\s+in\s+(.+?);", re.DOTALL)
TITLE_RE = re.compile(r"^#\s+(.+)$", re.MULTILINE)
# Generator provenance line: "Drafting: ministral @ <endpoint> — <utc>" or
# "Drafting: template-only (no LLM)". Drives the UI's template-only badge.
DRAFTING_RE = re.compile(r"^Drafting:\s*(.+)$", re.MULTILINE)
SECTION_RE = re.compile(r"^##\s+", re.MULTILINE)
FENCE_RE = re.compile(r"```.*?```", re.DOTALL)
# Letter-start only so PR references like "PR #54" never become tags.
TAG_RE = re.compile(r"(?<![\w/#&-])#([A-Za-z][A-Za-z0-9_-]*)")
FILE_DATE_RE = re.compile(r"^(\d{2})-(\d{2})-(\d{4})\.md$")

# The one window constant: calendar day on the box's wall clock, fixed UTC-7.
# Evidence (verified 2026-12-14): /etc/timezone says America/Vancouver, but
# `date` reports MST -0700 in December and every journal-period commit stamp
# in AGi and diagnostic/scorecard is -0700 -- the clock runs fixed -07, so a
# DST-aware Pacific zone would misassign the midnight hour. Keep this a
# FIXED offset; if the box clock is ever truly corrected to Vancouver,
# re-derive the window convention and re-pin the index rather than switching
# the constant silently.
JOURNAL_TZ = timezone(timedelta(hours=-7))


def journal_window(iso_date: str):
    """Git --since/--until strings covering the calendar day 00:00-23:59."""
    day = datetime.strptime(iso_date, "%Y-%m-%d").date()
    start = datetime.combine(day, time(0, 0), tzinfo=JOURNAL_TZ)
    end = datetime.combine(day, time(23, 59, 59), tzinfo=JOURNAL_TZ)
    return f"{start:%Y-%m-%d %H:%M:%S} {start:%z}", f"{end:%Y-%m-%d %H:%M:%S} {end:%z}"


def git_window_stats(root: Path, repo: str, since: str, until: str):
    """Return (commits, insertions, deletions) for one repo in one window."""
    path = root if repo == "." else root / repo
    if not (path / ".git").exists():
        return None
    # No --since/--until: git prunes traversal by commit date, so an
    # older-dated ancestor can hide an in-window commit behind it.
    # Walk full history and filter by committer date here instead.
    cmd = [
        "git", "-C", str(path), "log",
        "--numstat", "--no-color", "--pretty=format:%x1e%H %cI",
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        return None
    since_dt = datetime.strptime(since, "%Y-%m-%d %H:%M:%S %z")
    until_dt = datetime.strptime(until, "%Y-%m-%d %H:%M:%S %z")
    commits = insertions = deletions = 0
    for record in proc.stdout.split("\x1e"):
        lines = record.splitlines()
        if not lines or not lines[0].strip():
            continue
        parts = lines[0].split()
        if len(parts) < 2:
            continue
        when = datetime.fromisoformat(parts[1])
        if not (since_dt <= when <= until_dt):
            continue
        commits += 1
        for line in lines[1:]:
            parts = line.split("\t")
            if len(parts) >= 2:
                if parts[0].isdigit():
                    insertions += int(parts[0])
                if parts[1].isdigit():
                    deletions += int(parts[1])
    return commits, insertions, deletions


def discover_days(journal_root: Path):
    """All dated journal files as (iso_date, path), oldest first.

    Ignores anything under a dot- or underscore-prefixed directory so draft
    folders can never leak into the index (drafts belong outside docs/journal/).
    """
    days = []
    for md in journal_root.rglob("*.md"):
        parts = md.relative_to(journal_root).parts[:-1]
        if any(part.startswith(".") or part.startswith("_") for part in parts):
            continue
        match = FILE_DATE_RE.match(md.name)
        if match:
            month, day, year = match.groups()
            days.append((f"{year}-{month}-{day}", md))
    days.sort(key=lambda item: item[0])
    return days


def label_for(iso_date: str) -> str:
    dt = datetime.strptime(iso_date, "%Y-%m-%d")
    return f"{dt.strftime('%b')} {dt.day}, {dt.year}"


def build_entry(root: Path, iso_date: str, md: Path, prior: dict | None = None) -> dict:
    text = md.read_text(encoding="utf-8")
    repo_list_match = REPO_LIST_RE.search(text)
    since, until = journal_window(iso_date)

    repos = []
    # Only preserve prior stats indexed under the same window; stats from a
    # superseded window convention would silently keep wrong numbers.
    prior_window = (prior or {}).get("window", {})
    if prior_window.get("since") != since or prior_window.get("until") != until:
        prior = None
    prior_repos = {r["path"]: r for r in (prior or {}).get("repos", [])}
    if repo_list_match:
        for repo in repo_list_match.group(1).split():
            name = repo.strip()
            stats = git_window_stats(root, name, since, until)
            if stats is None and name in prior_repos:
                # Nested checkout absent here: keep the stats indexed where
                # the checkout existed rather than zeroing the day.
                repos.append(prior_repos[name])
            elif stats and stats[0] > 0:
                repos.append({
                    "path": name,
                    "commits": stats[0],
                    "insertions": stats[1],
                    "deletions": stats[2],
                })
    title_match = TITLE_RE.search(text)
    draft_match = DRAFTING_RE.search(text)
    tags = sorted({tag.lower() for tag in TAG_RE.findall(FENCE_RE.sub("", text))})
    total_commits = total_insertions = total_deletions = 0
    for repo in repos:
        total_commits += int(repo["commits"])
        total_insertions += int(repo["insertions"])
        total_deletions += int(repo["deletions"])
    return {
        "date": iso_date,
        "label": label_for(iso_date),
        "title": title_match.group(1).strip() if title_match else md.stem,
        "file": md.relative_to(root).as_posix(),
        "window": {
            "since": since,
            "until": until,
        },
        "repos": repos,
        "totals": {
            "commits": total_commits,
            "insertions": total_insertions,
            "deletions": total_deletions,
        },
        "tags": tags,
        "drafting": draft_match.group(1).strip() if draft_match else None,
        "sections": len(SECTION_RE.findall(text)),
        "words": len(FENCE_RE.sub("", text).split()),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--root", type=Path, default=Path(__file__).resolve().parent.parent,
                        help="AGi repo root (default: two levels up from this script)")
    parser.add_argument("--output", type=Path, default=None,
                        help="Output JSON path (default: <root>/journal-index.json)")
    args = parser.parse_args()
    root = args.root.resolve()
    output = args.output or (root / "journal-index.json")

    prior_days = {}
    if output.exists():
        try:
            prior_days = {d["date"]: d for d in json.loads(output.read_text(encoding="utf-8")).get("days", [])}
        except (ValueError, KeyError, TypeError):
            prior_days = {}
    days = [build_entry(root, iso, md, prior_days.get(iso))
            for iso, md in discover_days(root / "docs" / "journal")]
    payload = {
        "windowRule": "calendar day 00:00:00-23:59:59 at fixed UTC-7 (box wall clock; 00:00-06:00 stays on the same date, labelled continued from the previous day)",
        "days": days,
    }
    rendered = json.dumps(payload, indent=2) + "\n"
    # Deterministic freeze: no timestamp in the payload, and no write unless
    # content changed, so an idempotent re-run is a byte-level no-op and QA
    # diffs only ever see real day-data changes.
    if output.exists() and output.read_text(encoding="utf-8") == rendered:
        print(f"unchanged: {output}")
    else:
        output.write_text(rendered, encoding="utf-8")
        print(f"wrote {output}")

    total_commits = 0
    tagged = 0
    for day in days:
        total_commits += int(day["totals"]["commits"])
        if day["tags"]:
            tagged += 1
    print(f"days: {len(days)} ({days[0]['date']} .. {days[-1]['date']})")
    print(f"commits total: {total_commits}; days with tags: {tagged}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
