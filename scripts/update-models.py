#!/usr/bin/env python3
"""Refresh models-data.json from Project-AGi/scorecard canonical results.

Shortlist lives in models-config.json: edit that to change models.
Scores/breakdowns/elapsed auto-fill from dashboard/result_selection.json
canonical cells + their checks.json files. Latest suite version wins;
earlier canonical is shown labelled with the newer version Not tested.
Manual fields (role/perf/temp/official/extra rows) come from config.
Uses GH_TOKEN/ROADMAP_PAT if set, else unauthenticated raw fetch.
--write writes models-data.json; default prints summary only.
"""
import argparse, json, os, re, sys, urllib.request
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CONFIG = json.loads((ROOT / "models-config.json").read_text())
RAW = f"https://raw.githubusercontent.com/{CONFIG['scorecard_repo']}/{CONFIG['scorecard_branch']}/"
TOOLS_SLICES = [("email",4),("reconcile",5),("vendor",4),("ocr",3),("meeting",3),
                ("active",4),("idle",2),("photo",4),("image",6)]

def fetch(path):
    req = urllib.request.Request(RAW + path, headers={"User-Agent": "agi-models-sync"})
    tok = os.environ.get("GH_TOKEN") or os.environ.get("ROADMAP_PAT")
    if tok:
        req.add_header("Authorization", f"Bearer {tok}")
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.loads(r.read())

def part_label(path):
    p = path.lower()
    m = re.search(r"/m(\d)/", p)
    if m: return f"M{m.group(1)}"
    for k, v in [("hero","Hero"),("pacman","Pac-Man"),("pac-man","Pac-Man"),
                 ("restaurant","Restaurant"),("m4","M4")]:
        if k in p: return v
    m = re.search(r"repeat-(\d)", p)
    if m: return f"repeat {m.group(1)}"
    return None

def breakdown(suite, files, model):
    if len(files) > 1:
        parts = []
        for path, d in files:
            lab = part_label(path)
            parts.append(f"{lab} {d['passed']}/{d['total']}" if lab else f"{d['passed']}/{d['total']}")
        return ", ".join(parts)
    d = files[0][1]
    if suite == "aiva_coding_eval" and d.get("tracks_total"):
        tracks = ", ".join(d.get("fixed") or [])
        skip = f"; {', '.join(d['skipped'])} skipped" if d.get("skipped") else ""
        return f"tracks {d['tracks_passed']}/{d['tracks_total']}: {tracks}{skip}"
    if suite == "aiva_research_eval" and d.get("fields"):
        return ", ".join(f"{f['field']} {f['checks']['score']:g}" for f in d["fields"])
    if suite == "aiva_tools_eval" and sum(n for _, n in TOOLS_SLICES) == d.get("total"):
        checks, i, parts = d["checks"], 0, []
        for name, n in TOOLS_SLICES:
            ok = sum(1 for c in checks[i:i+n] if c["ok"]); i += n
            note = ""
            if name == "photo" and model.get("tools_photo_note"):
                note = " " + model["tools_photo_note"]
            parts.append(f"{name} {ok}/{n}{note}")
        return ", ".join(parts)
    return ""

def row(suite, cell, model):
    files = [(p, fetch(p)) for p in cell["canonical"]]
    passed = sum(d["passed"] for _, d in files)
    total = sum(d["total"] for _, d in files)
    elapsed = sum(d.get("elapsed_s") or 0 for _, d in files)
    score = f"{passed}/{total}"
    if suite["id"] == "aiva_research_eval" and files[0][1].get("score") is not None:
        score += f" · score {files[0][1]['score']:g}"
    bd = breakdown(suite["id"], files, model)
    if bd: score += f" ({bd})"
    ver, latest = cell["version"], suite["latest"]
    if int(ver[1:]) >= int(latest[1:]):
        label = f"{suite['label']} {ver} (latest)"
    else:
        extra = f" {suite['note']}" if suite.get("note") else ""
        label = f"{suite['label']} {ver}{extra}; {latest} Not tested"
    return [label, score, f"{elapsed:.1f}s" if elapsed else "—"]

def build():
    sel = fetch("dashboard/result_selection.json")
    cells = {}
    for c in sel["cells"]:
        cells.setdefault((c["model"], c["suite"]), []).append(c)
    models = {}
    for m in CONFIG["models"]:
        custom = list(m.get("manual_custom") or [])
        if m.get("scorecard_id"):
            for suite in CONFIG["suites"]:
                found = cells.get((m["scorecard_id"], suite["id"]))
                if found:
                    cell = max(found, key=lambda c: int(c["version"][1:]))
                    custom.append(row(suite, cell, m))
                else:
                    custom.append([f"{suite['label']} {suite['latest']}", "Not tested", "—"])
            custom += m.get("extra_custom") or []
        models[m["key"]] = {"name": m["name"], "preset": m["preset"],
                            "role": m["role"], "perf": m["perf"], "temp": m["temp"],
                            "custom": custom, "official": m["official"]}
    return {"generatedAt": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            "source": f"{CONFIG['scorecard_repo']}@{CONFIG['scorecard_branch']} dashboard/result_selection.json",
            "models": models}

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--write", action="store_true")
    args = ap.parse_args()
    try:
        data = build()
    except Exception as e:
        print(f"models sync failed: {e}", file=sys.stderr); sys.exit(1)
    if args.write:
        (ROOT / "models-data.json").write_text(json.dumps(data, indent=1, ensure_ascii=False) + "\n")
    for k, m in data["models"].items():
        print(k, m["name"], len(m["custom"]), "custom rows")
