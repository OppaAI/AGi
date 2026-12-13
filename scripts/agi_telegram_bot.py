#!/usr/bin/env python3
"""Minimal Telegram capture bot for AGi.

Any non-command text message is appended to ~/AGi/agenda/inbox/YYYY-MM-DD.md
with source: phone. /start registers the chat (first chat only), /help shows
commands, /latest shows recent captures.

Token: ~/.agi/telegram.env (TELEGRAM_BOT_TOKEN=...), chmod 600.
Allowlist: ~/.agi/telegram.allow (one chat id per line).
"""
from __future__ import annotations

import json
import os
import sys
import time
import urllib.parse
import urllib.request
from datetime import date, datetime
from pathlib import Path

HOME = Path.home()
AGI = HOME / "AGi"
INBOX = AGI / "agenda" / "inbox"
ENV_FILE = HOME / ".agi" / "telegram.env"
ALLOW_FILE = HOME / ".agi" / "telegram.allow"
API = "https://api.telegram.org/bot"


def log(msg: str) -> None:
    print(f"{datetime.now().isoformat(timespec='seconds')} {msg}", flush=True)


def load_token() -> str:
    env = os.environ.get("TELEGRAM_BOT_TOKEN")
    if env:
        return env.strip()
    if ENV_FILE.exists():
        for line in ENV_FILE.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if line.startswith("TELEGRAM_BOT_TOKEN="):
                return line.split("=", 1)[1].strip().strip('"').strip("'")
    return ""


def api(token: str, method: str, params: dict | None = None) -> dict:
    url = f"{API}{token}/{method}"
    data = None
    if params is not None:
        if method == "getUpdates":
            url += "?" + urllib.parse.urlencode(params)
        else:
            data = urllib.parse.urlencode(params).encode("utf-8")
    req = urllib.request.Request(
        url,
        data=data,
        headers={"Content-Type": "application/x-www-form-urlencoded"} if data else {},
        method="POST" if data else "GET",
    )
    with urllib.request.urlopen(req, timeout=40) as resp:
        payload = json.loads(resp.read().decode("utf-8"))
    if not payload.get("ok"):
        raise RuntimeError(f"Telegram API error: {payload}")
    return payload


def append_capture(text: str) -> Path:
    INBOX.mkdir(parents=True, exist_ok=True)
    today = date.today().isoformat()
    f = INBOX / f"{today}.md"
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
    with f.open("a", encoding="utf-8") as fh:
        fh.write(f"- {datetime.now().strftime('%H:%M')} [phone] {text.strip()}\n")
    return f


def allowed(chat_id: int) -> bool:
    if not ALLOW_FILE.exists():
        return False
    ids = {ln.strip() for ln in ALLOW_FILE.read_text(encoding="utf-8").splitlines() if ln.strip()}
    return str(chat_id) in ids


def register(chat_id: int) -> None:
    ALLOW_FILE.parent.mkdir(parents=True, exist_ok=True)
    old = set()
    if ALLOW_FILE.exists():
        old = {ln.strip() for ln in ALLOW_FILE.read_text(encoding="utf-8").splitlines() if ln.strip()}
    old.add(str(chat_id))
    ALLOW_FILE.write_text("\n".join(sorted(old)) + "\n", encoding="utf-8")


def latest(n: int = 8) -> str:
    lines: list[str] = []
    for f in sorted(INBOX.glob("[0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9].md"), reverse=True):
        for ln in f.read_text(encoding="utf-8", errors="replace").splitlines():
            if ln.startswith("- "):
                lines.append(ln)
        if len(lines) >= n:
            break
    return "\n".join(lines[-n:]) if lines else "_No captures yet._"


def main() -> int:
    token = load_token()
    if not token:
        print("Missing TELEGRAM_BOT_TOKEN. Put it in ~/.agi/telegram.env or run agi-telegram-setup.", file=sys.stderr)
        return 2

    log("bot started")
    offset = 0
    while True:
        try:
            payload = api(token, "getUpdates", {"offset": offset, "timeout": 30})
            for update in payload.get("result", []):
                offset = update["update_id"] + 1
                msg = update.get("message") or update.get("edited_message")
                if not msg:
                    continue
                chat_id = int(msg["chat"]["id"])
                text = (msg.get("text") or "").strip()
                if not text:
                    continue

                if text.startswith("/start"):
                    if not allowed(chat_id):
                        register(chat_id)
                        log(f"registered chat {chat_id}")
                        api(token, "sendMessage", {
                            "chat_id": chat_id,
                            "text": "Registered. Send me anything to save it to the AGi inbox. /help for commands.",
                        })
                    else:
                        api(token, "sendMessage", {"chat_id": chat_id, "text": "Already registered. Send me anything to save it."})
                    continue

                if text.startswith("/help"):
                    api(token, "sendMessage", {
                        "chat_id": chat_id,
                        "text": "Send any text to save it in the AGi inbox. /latest shows recent captures.",
                    })
                    continue

                if text.startswith("/latest"):
                    api(token, "sendMessage", {"chat_id": chat_id, "text": latest()})
                    continue

                if not allowed(chat_id):
                    api(token, "sendMessage", {
                        "chat_id": chat_id,
                        "text": "This chat is not registered. Send /start to register it.",
                    })
                    continue

                f = append_capture(text)
                log(f"captured {len(text)} chars to {f.name}")
                api(token, "sendMessage", {"chat_id": chat_id, "text": f"Saved to {f.name}."})
        except Exception as exc:
            log(f"error: {exc}")
            time.sleep(5)


if __name__ == "__main__":
    raise SystemExit(main())
