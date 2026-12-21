#!/usr/bin/env python3
"""Run manifests and the run index (docs/claude/LOG_SCHEMA.md).

  python3 -I tools/logs/run_index.py                 build: a _manifest.json beside every run that
                                                     lacks one, and logs/runs.jsonl (one line per run)
  python3 -I tools/logs/run_index.py --find shooter  runs whose OpMode, name, branch, commit or test_id
                                                     contains the text, newest first
      --since 2026-12-15   only runs on or after that date
      --problems           only runs that ended badly or logged WARN/FAULT/EXCEPTION

Works on the logs FlightRecorder already writes (_loop.csv, _config.txt, _events.log); the
manifest is built on the laptop after the deploy tool pulls the logs. Never read runs.jsonl or a
CSV into the chat; query with --find.
"""
import csv
import datetime
import glob
import json
import math
import os
import re
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
HUB = os.path.join(REPO, "logs", "hub")
INDEX = os.path.join(REPO, "logs", "runs.jsonl")
SCHEMA = 1


def num(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return math.nan


def read_config(stem):
    cfg = {}
    if os.path.exists(stem + "_config.txt"):
        for line in open(stem + "_config.txt", errors="replace"):
            k, sep, v = line.partition("=")
            if sep:
                cfg[k.strip()] = v.strip()
    return cfg


def split_name(stem):
    base = os.path.basename(stem)
    a, _, rest = base.partition("_")
    b, _, name = rest.partition("_")
    if b.isdigit():
        stamp = a + "_" + b
    else:
        stamp, name = a, rest
    try:
        start = datetime.datetime.strptime(stamp, "%Y%m%d_%H%M%S").isoformat()
    except ValueError:
        start = None
    return base, name, start


def manifest(stem):
    run_id, name, start = split_name(stem)
    cfg = read_config(stem)
    with open(stem + "_loop.csv", newline="") as fh:
        r = csv.reader(fh)
        header = next(r, [])
        all_rows = list(r)
    rows = [x for x in all_rows if len(x) == len(header)]
    truncated = len(all_rows) != len(rows)
    t = [num(x[0]) / 1000.0 for x in rows] if rows else []
    dts = sorted((t[i] - t[i - 1]) * 1000 for i in range(1, len(t)))
    pct = lambda p: round(dts[min(len(dts) - 1, int(len(dts) * p))], 1) if dts else None
    batt = None
    bcol = next((i for i, h in enumerate(header) if h.endswith("batt_v")), None)
    if bcol is not None:
        v = [num(x[bcol]) for x in rows if not math.isnan(num(x[bcol]))]
        batt = {"start": round(v[0], 2), "end": round(v[-1], 2), "min": round(min(v), 2)} if v else None
    events = open(stem + "_events.log", errors="replace").read() if os.path.exists(stem + "_events.log") else ""
    counts = {tag: events.count(tag) for tag in ("WARN", "FAULT", "EXCEPTION", "STALL", "LIMIT") if tag in events}
    end = "exception" if "EXCEPTION" in events else ("truncated" if truncated or not rows else "clean")
    versions = {k: v for k, v in cfg.items() if k.endswith(("version", "tune_version", "TUNE_VERSION"))}
    m = re.search(r"tune=(\S+)", events)
    if m:
        versions.setdefault("tune", m.group(1))
    return {
        "schema": SCHEMA, "run_id": run_id, "name": name,
        "opmode": cfg.get("opmode", name), "start": start,
        "duration_s": round(t[-1] - t[0], 1) if len(t) > 1 else 0.0, "rows": len(rows),
        "loop_ms": {"p50": pct(.5), "p95": pct(.95)},
        "build": {"branch": cfg.get("build.branch"), "commit": cfg.get("build.commit"),
                  "dirty": cfg.get("build.dirty") == "true"},
        "versions": versions, "programmer": cfg.get("programmer"), "test_id": cfg.get("test_id"),
        "battery_v": batt, "end": end, "events": counts, "columns": len(header) - 1 if header else 0,
    }


def build():
    runs = []
    for path in sorted(glob.glob(os.path.join(HUB, "**", "*_loop.csv"), recursive=True)):
        stem = path[:-len("_loop.csv")]
        mpath = stem + "_manifest.json"
        if os.path.exists(mpath) and os.path.getmtime(mpath) >= os.path.getmtime(path):
            m = json.load(open(mpath))
        else:
            m = manifest(stem)
            with open(mpath, "w") as fh:
                json.dump(m, fh, indent=1)
        m["path"] = os.path.relpath(stem, REPO)
        runs.append(m)
    os.makedirs(os.path.dirname(INDEX), exist_ok=True)
    with open(INDEX, "w") as fh:
        for m in runs:
            fh.write(json.dumps(m, separators=(",", ":")) + "\n")
    return runs


def show(runs):
    print("%-26s %-22s %6s %6s %-24s %-9s %s" % ("run", "opmode", "secs", "loopP95", "code", "end", "notes"))
    for m in runs[:40]:
        b = m["build"]
        code = "%s@%s%s" % (b.get("branch") or "?", b.get("commit") or "?", "+local" if b.get("dirty") else "")
        notes = ", ".join("%s x%d" % kv for kv in m.get("events", {}).items())
        if m.get("test_id"):
            notes = ("test " + m["test_id"] + ("; " + notes if notes else ""))
        print("%-26s %-22s %6.1f %6s %-24s %-9s %s" % (
            m["run_id"][:26], (m.get("opmode") or "")[:22], m["duration_s"], m["loop_ms"]["p95"],
            code[:24], m["end"], notes))
    if len(runs) > 40:
        print("... %d more (narrow with --find / --since)" % (len(runs) - 40))


def main():
    runs = build()
    if "--find" not in sys.argv and "--since" not in sys.argv and "--problems" not in sys.argv:
        print("indexed %d run(s) -> %s" % (len(runs), os.path.relpath(INDEX, REPO)))
        return 0
    text = sys.argv[sys.argv.index("--find") + 1].lower() if "--find" in sys.argv else ""
    since = sys.argv[sys.argv.index("--since") + 1] if "--since" in sys.argv else ""
    sel = []
    for m in sorted(runs, key=lambda m: m["run_id"], reverse=True):
        hay = " ".join(str(x) for x in (m["run_id"], m.get("opmode"), m["build"].get("branch"),
                                        m["build"].get("commit"), m.get("test_id"))).lower()
        if text and text not in hay:
            continue
        if since and (m.get("start") or "") < since:
            continue
        if "--problems" in sys.argv and m["end"] == "clean" and not set(m.get("events", {})) & {"WARN", "FAULT", "EXCEPTION"}:
            continue
        sel.append(m)
    show(sel)
    return 0


if __name__ == "__main__":
    sys.exit(main())
