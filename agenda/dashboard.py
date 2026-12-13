#!/usr/bin/env python3
"""Tiny local dashboard for the AGi project OS.

Serves dashboard.html and a read-only JSON view of the markdown files, plus a
POST endpoint that appends captures to agenda/inbox/YYYY-MM-DD.md.

Run:  python3 agenda/dashboard.py --port 8765
Default bind: 127.0.0.1 (local only). Do not expose this publicly without auth.
"""
from __future__ import annotations

import argparse
import json
import os
import re
from datetime import date, datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

AGENDA = Path(__file__).resolve().parent
ROOT = AGENDA.parent
HTML = AGENDA / "dashboard.html"
DOCS = [
    "OVERVIEW.md",
    "ROADMAP.md",
    "STATUS.md",
    "BACKLOG.md",
    "DECISIONS.md",
    "RESOURCES.md",
    "RESUME.md",
    "PHONE_CAPTURE.md",
]


def read(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return f"_Missing: {path.name}_\n"


def inbox_files() -> list[Path]:
    d = AGENDA / "inbox"
    if not d.exists():
        return []
    return sorted(
        [f for f in d.glob("*.md") if re.fullmatch(r"\d{4}-\d{2}-\d{2}", f.stem)],
        reverse=True,
    )


def capture(text: str, source: str) -> Path:
    d = AGENDA / "inbox"
    d.mkdir(parents=True, exist_ok=True)
    today = date.today().isoformat()
    f = d / f"{today}.md"
    if not f.exists():
        f.write_text(
            f"# Inbox — {today}\n\n"
            "Captures append below. Do not edit old entries; triage in the weekly review.\n\n"
            "## Captures\n\n",
            encoding="utf-8",
        )
    elif "## Captures" not in f.read_text(encoding="utf-8"):
        with f.open("a", encoding="utf-8") as fh:
            fh.write("\n## Captures\n\n")
    src = (source or "desktop").strip()[:40]
    ts = datetime.now().strftime("%H:%M")
    with f.open("a", encoding="utf-8") as fh:
        fh.write(f"- {ts} [{src}] {text.strip()}\n")
    return f


def stats() -> dict:
    inbox_count = 0
    for f in inbox_files():
        inbox_count += sum(
            1 for line in f.read_text(errors="replace").splitlines()
            if line.startswith("- ") and "_No captures yet._" not in line
        )

    backlog = read(AGENDA / "BACKLOG.md")
    rows = [ln for ln in backlog.splitlines() if re.match(r"^\|\s*A-\d+", ln)]
    active = sum(1 for ln in rows if re.search(r"\|\s*Active\s*\|", ln, re.I))
    parked = sum(1 for ln in rows if re.search(r"\|\s*(Paused|Someday|Parked)\s*\|", ln, re.I))

    return {
        "inbox_items": inbox_count,
        "backlog_rows": len(rows),
        "backlog_active": active,
        "backlog_parked": parked,
        "inbox_files": len(inbox_files()),
    }


class Handler(BaseHTTPRequestHandler):
    server_version = "AGIDashboard/1.0"

    def _send(self, code: int, body: bytes, ctype: str = "text/plain; charset=utf-8") -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code: int, obj: dict) -> None:
        self._send(code, json.dumps(obj, ensure_ascii=False).encode("utf-8"), "application/json; charset=utf-8")

    def do_GET(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        if path in ("/", "/dashboard.html"):
            self._send(200, HTML.read_bytes(), "text/html; charset=utf-8")
            return
        if path == "/api/data":
            files = {name: read(AGENDA / name) for name in DOCS}
            files["inbox/README.md"] = read(AGENDA / "inbox" / "README.md")
            inbox = [
                {"date": f.stem, "content": f.read_text(encoding="utf-8", errors="replace")}
                for f in inbox_files()
            ]
            self._json(200, {"files": files, "inbox": inbox, "stats": stats(), "now": datetime.now().isoformat(timespec="seconds")})
            return
        self._send(404, b"Not found")

    def do_POST(self) -> None:  # noqa: N802
        if urlparse(self.path).path != "/api/capture":
            self._send(404, b"Not found")
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            payload = json.loads(self.rfile.read(length) or b"{}")
            text = str(payload.get("text", "")).strip()
            source = str(payload.get("source", "desktop")).strip() or "desktop"
            if not text:
                self._json(400, {"ok": False, "error": "Empty capture"})
                return
            f = capture(text, source)
            self._json(200, {"ok": True, "file": str(f), "stats": stats()})
        except Exception as exc:
            self._json(500, {"ok": False, "error": str(exc)})

    def log_message(self, fmt: str, *args) -> None:
        print(f"{self.address_string()} {fmt % args}", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default="127.0.0.1", help="bind address (keep local unless needed)")
    ap.add_argument("--port", type=int, default=8765)
    args = ap.parse_args()
    if not HTML.exists():
        raise SystemExit(f"Missing dashboard.html next to {__file__}")
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"AGi dashboard: http://{args.host}:{args.port}/", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
