#!/usr/bin/env python3
"""Sync ~/AGi/roadmap-data.json with GitHub Project #1 (org Project-AGi).

Default mode is a dry run: it prints a diff summary and writes nothing.
Use --commit to write the JSON, stage only roadmap-data.json, and commit.
Add --push to push the current branch after a commit.
Use --write to only write the JSON (CI deploy artifact, no commit).

The script uses the existing gh auth. It never prints or embeds a token.

Parent-link convention: goals live in OppaAI/AGi; sub-goals live where the
work lives (any org repo). Native GitHub sub-issues cannot cross owners, so
a sub-goal issue declares its goal with a body line:

    Parent: OppaAI/AGi#60

The sync resolves that to parentNumber/parentTitle and lists the sub-goal
under the goal's subIssues, same as a native sub-issue.
"""

from __future__ import annotations

import argparse
import os
import json
import re
import subprocess
import sys
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
DATA_PATH = ROOT / "roadmap-data.json"
OWNER_TYPE = "organization"
OWNER = "Project-AGi"
PROJECT_NUMBER = 1
COMMIT_MESSAGE = f"docs: sync roadmap data from Project #{PROJECT_NUMBER}"

TOKEN_RE = re.compile(r"(?:gh[pousr]_[A-Za-z0-9_]+|github_pat_[A-Za-z0-9_]+)")
PARENT_RE = re.compile(r"^Parent:\s*([\w.-]+/[\w.-]+)#(\d+)\s*$", re.MULTILINE)


class SyncError(Exception):
    pass


def redact(text: str) -> str:
    return TOKEN_RE.sub("<redacted>", text)


def run(cmd: list[str]) -> subprocess.CompletedProcess[str]:
    try:
        return subprocess.run(cmd, capture_output=True, text=True)
    except FileNotFoundError as exc:
        raise SyncError(f"command not found: {cmd[0]}") from exc


def gh(*args: str) -> subprocess.CompletedProcess[str]:
    return run(["gh", *args])


def check_gh_auth() -> None:
    proc = gh("auth", "status")
    if proc.returncode != 0:
        detail = redact((proc.stderr or proc.stdout or "gh auth status failed").strip())
        raise SyncError(f"gh auth failed: {detail}")
    combined = (proc.stdout + proc.stderr).lower()
    if "project" not in combined and not os.environ.get("GH_TOKEN"):
        # CI passes a PAT via GH_TOKEN; gh auth status may not list its
        # scopes, so let the GraphQL call itself prove access.
        raise SyncError("gh auth is missing the required 'project' scope; refusing to continue")


def gh_graphql(query: str, variables: dict[str, Any]) -> dict[str, Any]:
    cmd = ["gh", "api", "graphql", "-f", f"query={query}"]
    for key, value in variables.items():
        if value is None:
            cmd.extend(["-F", f"{key}=null"])
        else:
            cmd.extend(["-F", f"{key}={value}"])
    proc = run(cmd)
    if proc.returncode != 0:
        detail = redact((proc.stderr or proc.stdout or "gh api graphql failed").strip())
        raise SyncError(f"gh api graphql failed: {detail}")
    try:
        payload = json.loads(proc.stdout)
    except json.JSONDecodeError as exc:
        raise SyncError(f"gh api graphql returned invalid JSON: {exc}") from exc
    if payload.get("errors"):
        raise SyncError("GraphQL errors: " + json.dumps(payload["errors"], ensure_ascii=False))
    return payload


PROJECT_QUERY = """
query($owner:String!, $number:Int!, $endCursor:String) {
  organization(login:$owner) {
    projectV2(number:$number) {
      title
      items(first:100, after:$endCursor) {
        nodes {
          id
          type
          content {
            ... on Issue {
              id
              number
              title
              body
              url
              repository { nameWithOwner }
              parent { id number title repository { nameWithOwner } }
              subIssues(first:100) {
                nodes { id number title url repository { nameWithOwner } }
                pageInfo { hasNextPage endCursor }
              }
            }
            ... on PullRequest {
              id
              number
              title
              body
              url
              repository { nameWithOwner }
            }
            ... on DraftIssue {
              id
              title
              body
            }
          }
          fieldValues(first:100) {
            nodes {
              ... on ProjectV2ItemFieldSingleSelectValue {
                field { ... on ProjectV2SingleSelectField { id name } }
                name
              }
              ... on ProjectV2ItemFieldDateValue {
                field { ... on ProjectV2Field { id name } }
                date
              }
              ... on ProjectV2ItemFieldTextValue {
                field { ... on ProjectV2Field { id name } }
                text
              }
            }
          }
        }
        pageInfo { hasNextPage endCursor }
      }
    }
  }
}
"""

SUBISSUE_QUERY = """
query($issueId:ID!, $endCursor:String) {
  node(id:$issueId) {
    ... on Issue {
      subIssues(first:100, after:$endCursor) {
        nodes { id number title url repository { nameWithOwner } }
        pageInfo { hasNextPage endCursor }
      }
    }
  }
}
"""


def fetch_project_items() -> tuple[str, list[dict[str, Any]]]:
    check_gh_auth()
    items: list[dict[str, Any]] = []
    title = ""
    cursor: str | None = None
    seen_pages = 0

    while True:
        payload = gh_graphql(
            PROJECT_QUERY,
            {"owner": OWNER, "number": PROJECT_NUMBER, "endCursor": cursor},
        )
        project = (payload.get("data") or {}).get(OWNER_TYPE, {}).get("projectV2")
        if not project:
            raise SyncError(
                f"Project #{PROJECT_NUMBER} was not found under {OWNER_TYPE} {OWNER}"
            )
        title = project.get("title") or title
        page = project.get("items") or {}
        nodes = page.get("nodes") or []
        items.extend(nodes)
        seen_pages += 1
        page_info = page.get("pageInfo") or {}
        if not page_info.get("hasNextPage"):
            break
        cursor = page_info.get("endCursor")
        if not cursor:
            raise SyncError("GraphQL pagination returned hasNextPage=true without an endCursor")
        if seen_pages > 100:
            raise SyncError("GraphQL pagination exceeded 100 pages; refusing to loop")

    if not title:
        raise SyncError("Project #7 has no title")
    return title, items


def fetch_more_subissues(issue_id: str, nodes: list[dict[str, Any]], cursor: str) -> list[dict[str, Any]]:
    merged = list(nodes)
    while cursor:
        payload = gh_graphql(
            SUBISSUE_QUERY,
            {"issueId": issue_id, "endCursor": cursor},
        )
        node = (payload.get("data") or {}).get("node")
        issue = node or {}
        connection = issue.get("subIssues") or {}
        merged.extend(connection.get("nodes") or [])
        page_info = connection.get("pageInfo") or {}
        if not page_info.get("hasNextPage"):
            break
        cursor = page_info.get("endCursor")
        if not cursor:
            raise SyncError("sub-issue pagination returned hasNextPage=true without an endCursor")
    return merged


def field_values(item: dict[str, Any]) -> dict[str, str]:
    values: dict[str, str] = {}
    field_nodes = (item.get("fieldValues") or {}).get("nodes") or []
    for node in field_nodes:
        field = node.get("field") or {}
        name = field.get("name")
        if name == "Status":
            values["status"] = node.get("name") or ""
        elif name == "Start Date":
            values["start"] = node.get("date") or ""
        elif name == "End Date" or name == "Target Date":
            values["target"] = node.get("date") or ""
        elif name == "Phase":
            values["phase"] = node.get("text") or ""
    return values


def build_items(project_items: list[dict[str, Any]]) -> list[dict[str, Any]]:
    # Board lookup for Parent: link resolution, keyed "owner/repo#number".
    board: dict[str, dict[str, Any]] = {}
    for project_item in project_items:
        content = project_item.get("content") or {}
        repo = ((content.get("repository") or {}).get("nameWithOwner") or "")
        if repo and content.get("number"):
            board[f"{repo.lower()}#{content['number']}"] = content

    items: list[dict[str, Any]] = []
    for index, project_item in enumerate(project_items, start=1):
        content = project_item.get("content") or {}
        if not isinstance(content, dict) or not content:
            raise SyncError(f"Project item #{index} has no content; refusing to guess its schema")


        sub_nodes: list[dict[str, Any]] = []
        if project_item.get("type") == "ISSUE":
            connection = content.get("subIssues") or {}
            sub_nodes = connection.get("nodes") or []
            page_info = connection.get("pageInfo") or {}
            if page_info.get("hasNextPage"):
                if not content.get("id"):
                    raise SyncError("Issue has subIssues but no id for pagination")
                next_cursor = page_info.get("endCursor")
                if not isinstance(next_cursor, str):
                    raise SyncError("sub-issue pagination returned a non-string endCursor")
                sub_nodes = fetch_more_subissues(content["id"], sub_nodes, next_cursor)

        repository = content.get("repository") or {}
        repo = repository.get("nameWithOwner") if isinstance(repository, dict) else ""
        fields = field_values(project_item)

        parent_number = None
        parent_title = None
        parent_repo = None
        parent_match = PARENT_RE.search(content.get("body") or "")
        if parent_match:
            parent_key = f"{parent_match.group(1).lower()}#{parent_match.group(2)}"
            if parent_key != f"{repo.lower()}#{content.get('number')}":
                parent_number = int(parent_match.group(2))
                parent_repo = parent_match.group(1)
                parent_content = board.get(parent_key) or {}
                parent_title = parent_content.get("title")
        if parent_number is None:
            native = content.get("parent") or {}
            if native.get("number"):
                parent_number = native["number"]
                parent_title = native.get("title")
                parent_repo = (native.get("repository") or {}).get("nameWithOwner") or repo

        items.append(
            {
                "type": project_item.get("type") or "ISSUE",
                "number": content.get("number"),
                "title": content.get("title") or "",
                "url": content.get("url"),
                "repo": repo,
                "status": fields.get("status", ""),
                "start": fields.get("start", ""),
        "target": fields.get("target", ""),
        "phase": fields.get("phase", ""),
        "parentNumber": parent_number,
                "parentTitle": parent_title,
                "parentRepo": parent_repo,
                "body": content.get("body") or "",
                "subIssues": [
                    {
                        "number": sub.get("number"),
                        "title": sub.get("title"),
                        "url": sub.get("url"),
                        "repo": (sub.get("repository") or {}).get("nameWithOwner") or repo,
                    }
                    for sub in sub_nodes
                ],
            }
        )
    by_key = {f"{item['repo'].lower()}#{item['number']}": item for item in items}
    for item in items:
        match = PARENT_RE.search(item.get("body") or "")
        if not match:
            continue
        goal = by_key.get(f"{match.group(1).lower()}#{match.group(2)}")
        if goal is None or goal is item:
            continue
        if not any(sub.get("number") == item["number"] and sub.get("url") == item["url"]
                   for sub in goal["subIssues"]):
            goal["subIssues"].append(
                {"number": item["number"], "title": item["title"], "url": item["url"], "repo": item["repo"]})
    return items


def build_data() -> dict[str, Any]:
    title, project_items = fetch_project_items()
    items = build_items(project_items)
    return {
        "project": title,
        "projectNumber": PROJECT_NUMBER,
        "generatedAt": datetime.now(timezone.utc)
        .replace(microsecond=0)
        .isoformat()
        .replace("+00:00", "Z"),
        "items": items,
    }


ITEM_KEYS = {
    "type",
    "number",
    "title",
    "url",
    "repo",
    "status",
    "start",
    "target",
    "phase",
    "parentNumber",
    "parentTitle",
    "parentRepo",
    "body",
    "subIssues",
}
SUBISSUE_KEYS = {"number", "title", "url", "repo"}


def validate_schema(data: dict[str, Any], label: str) -> None:
    top_level = {"project", "projectNumber", "generatedAt", "items"}
    if set(data) != top_level:
        raise SyncError(
            f"{label} schema mismatch: top-level keys {sorted(data)} != {sorted(top_level)}"
        )
    if not isinstance(data.get("items"), list):
        raise SyncError(f"{label} schema mismatch: items is not a list")
    for index, item in enumerate(data["items"]):
        if not isinstance(item, dict) or set(item) != ITEM_KEYS:
            actual = sorted(item) if isinstance(item, dict) else type(item).__name__
            raise SyncError(
                f"{label} schema mismatch at items[{index}]: keys {actual} != {sorted(ITEM_KEYS)}"
            )
        for sub_index, sub in enumerate(item["subIssues"]):
            if not isinstance(sub, dict) or set(sub) != SUBISSUE_KEYS:
                raise SyncError(
                    f"{label} schema mismatch at items[{index}].subIssues[{sub_index}]"
                )


def without_generated_at(data: dict[str, Any]) -> dict[str, Any]:
    copy = json.loads(json.dumps(data))
    copy.pop("generatedAt", None)
    return copy


def item_key(item: dict[str, Any]) -> tuple[str, str, int | None]:
    return (item.get("repo") or "", item.get("type") or "", item.get("number"))


def status_counts(items: list[dict[str, Any]]) -> Counter[str]:
    return Counter(item.get("status") or "" for item in items)


def format_item(item: dict[str, Any]) -> str:
    number = item.get("number")
    repo = item.get("repo") or "?"
    title = item.get("title") or "(untitled)"
    status = item.get("status") or "no status"
    start = item.get("start") or "—"
    target = item.get("target") or "—"
    return f"#{number} {repo} — {title} [{status}; {start} → {target}]"


def print_diff(old: dict[str, Any], new: dict[str, Any]) -> tuple[int, int, int]:
    old_items = old.get("items") or []
    new_items = new.get("items") or []
    old_by_key = {item_key(item): item for item in old_items}
    new_by_key = {item_key(item): item for item in new_items}

    added = [new_by_key[key] for key in new_by_key.keys() - old_by_key.keys()]
    removed = [old_by_key[key] for key in old_by_key.keys() - new_by_key.keys()]
    changed: list[tuple[dict[str, Any], dict[str, Any], list[str]]] = []

    for key in old_by_key.keys() & new_by_key.keys():
        old_item = old_by_key[key]
        new_item = new_by_key[key]
        diffs: list[str] = []
        for field in ("title", "status", "start", "target", "phase", "body"):
            if old_item.get(field) != new_item.get(field):
                diffs.append(field)
        if diffs:
            changed.append((old_item, new_item, diffs))

    print(f"Existing: {len(old_items)} items, projectNumber {old.get('projectNumber')}")
    print(f"New:      {len(new_items)} items, projectNumber {new.get('projectNumber')}")
    print(f"Status counts (existing): {dict(status_counts(old_items))}")
    print(f"Status counts (new):      {dict(status_counts(new_items))}")
    print(f"Added: {len(added)}  Removed: {len(removed)}  Changed: {len(changed)}")

    for item in added:
        print(f"  + {format_item(item)}")
    for item in removed:
        print(f"  - {format_item(item)}")
    for old_item, new_item, fields in changed:
        print(f"  ~ {format_item(new_item)} ({', '.join(fields)})")
        for field in ("title", "status", "start", "target"):
            if old_item.get(field) != new_item.get(field):
                print(f"      {field}: {old_item.get(field)!r} -> {new_item.get(field)!r}")
    return len(added), len(removed), len(changed)


def write_data(data: dict[str, Any]) -> None:
    DATA_PATH.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def git(*args: str) -> subprocess.CompletedProcess[str]:
    return run(["git", "-C", str(ROOT), *args])


def require_git_repo() -> str:
    check = git("rev-parse", "--is-inside-work-tree")
    if check.returncode != 0:
        raise SyncError(f"not a git worktree: {redact((check.stderr or check.stdout).strip())}")
    branch = git("branch", "--show-current").stdout.strip()
    if not branch:
        raise SyncError("current HEAD is detached; refusing to commit or push")
    return branch


def commit_and_push(branch: str, do_push: bool) -> None:
    add = git("add", "--", "roadmap-data.json")
    if add.returncode != 0:
        raise SyncError(f"git add failed: {redact((add.stderr or add.stdout).strip())}")

    cached = git("diff", "--cached", "--quiet")
    if cached.returncode == 0:
        print("No staged changes; nothing to commit.")
        return
    if cached.returncode != 1:
        raise SyncError(f"git diff --cached failed: {redact((cached.stderr or cached.stdout).strip())}")

    commit = git("commit", "-m", COMMIT_MESSAGE)
    if commit.returncode != 0:
        raise SyncError(f"git commit failed: {redact((commit.stderr or commit.stdout).strip())}")
    commit_hash = git("rev-parse", "--short", "HEAD").stdout.strip()
    print(f"COMMIT {commit_hash} on {branch}")

    if not do_push:
        print("Commit created; not pushing (--push not set).")
        return

    push = git("push")
    if push.returncode != 0:
        raise SyncError(f"git push failed: {redact((push.stderr or push.stdout).strip())}")
    print(f"PUSH ok on {branch}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--commit",
        action="store_true",
        help="write roadmap-data.json and commit it if content changed",
    )
    parser.add_argument(
        "--write",
        action="store_true",
        help="write roadmap-data.json only, no commit (CI artifact)",
    )
    parser.add_argument(
        "--push",
        action="store_true",
        help="push the current branch after a commit (requires --commit)",
    )
    args = parser.parse_args()

    if args.push and not args.commit:
        print("--push requires --commit", file=sys.stderr)
        return 2

    try:
        new = build_data()
        if not DATA_PATH.exists():
            old: dict[str, Any] = {"project": "", "projectNumber": None, "generatedAt": "", "items": []}
        else:
            old = json.loads(DATA_PATH.read_text(encoding="utf-8"))

        # Migrate pre-parentRepo snapshots instead of refusing to sync.
        for item in old.get("items", []):
            if isinstance(item, dict):
                item.setdefault("parentRepo", None)
                item.setdefault("phase", None)
                for sub in item.get("subIssues", []):
                    if isinstance(sub, dict):
                        sub.setdefault("repo", item.get("repo") or "")

        validate_schema(new, "new data")
        validate_schema(old, "existing roadmap-data.json")

        if without_generated_at(old) == without_generated_at(new):
            if args.write:
                write_data(new)
                print("No content changes; refreshed generatedAt (--write).")
            else:
                print("No content changes ignoring generatedAt; not writing.")
            return 0

        added, removed, changed = print_diff(old, new)
        print(f"Diff summary: +{added} -{removed} ~{changed}")

        if args.write and not args.commit:
            write_data(new)
            print("Wrote roadmap-data.json (--write, no commit).")
            return 0

        if not args.commit:
            print("DRY RUN: no file written, no commit, no push.")
            return 0

        branch = require_git_repo()
        write_data(new)
        commit_and_push(branch, args.push)
        return 0
    except SyncError as exc:
        print(f"ERROR: {redact(str(exc))}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())