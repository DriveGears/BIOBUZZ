#!/usr/bin/env python3
"""Compact summary of a FlightRecorder run, so Claude never has to read a raw CSV.

  python3 -I tools/log_summary.py <loop.csv | run folder | logs/hub>   newest run if a folder
      --cols tur_,shoot_rpm     only columns containing any of these (comma separated)
      --from 2.5 --to 9         time window in seconds from the start of the run
      --rows 30                 also print a downsampled table (max 60 rows) of the chosen columns
      --events [text]           print the run's events (optionally only lines containing text)
      --config                  print the run's _config.txt
  python3 -I tools/log_summary.py --evidence <run stamp or loop.csv> [...]   check a run can count
      as robot-test evidence for this branch: its code version must be a clean commit on this branch.
  python3 -I tools/log_summary.py --list [folder]   index of all runs, newest first: OpMode,
      duration, rows, code version, tune tag, warnings. Pick the run that matches the test
      (time + OpMode + code version), not just the newest.

Output: file, rows, duration, loop timing, then one line per column: min p50 max mean and how
many values are missing. For mechanism details use tools/analyze_turret_log.py or
tools/analyze_odometry_log.py.
"""
import csv
import glob
import math
import os
import re
import sys


def arg(name, default=None, has_value=True):
    if name not in sys.argv:
        return default
    if not has_value:
        return True
    i = sys.argv.index(name)
    nxt = sys.argv[i + 1] if i + 1 < len(sys.argv) else None
    return nxt if nxt is not None and not nxt.startswith("--") else ""


def find_csv(path):
    if os.path.isdir(path):
        files = sorted(glob.glob(os.path.join(path, "**", "*_loop.csv"), recursive=True),
                       key=os.path.getmtime)
        if not files:
            sys.exit("no *_loop.csv under " + path)
        return files[-1]
    return path


def pct(xs, p):
    return xs[min(len(xs) - 1, int(len(xs) * p))] if xs else math.nan


def num(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return math.nan


def list_runs(folder):
    files = sorted(glob.glob(os.path.join(folder, "**", "*_loop.csv"), recursive=True), reverse=True)
    if not files:
        sys.exit("no runs under %s (python3 tools/deploy/auto_deploy.py logs pulls them from the robot)" % folder)
    print("%-15s %-16s %7s %6s  %-26s %-18s %s" % ("run", "opmode", "secs", "rows", "code", "tune", "notes"))
    for path in files[:40]:
        base = os.path.basename(path)[:-len("_loop.csv")]
        stamp, _, name = base.partition("_")
        stamp2, _, name2 = name.partition("_")
        if stamp2.isdigit():                        # <date>_<time>_<name>
            stamp, name = stamp + "_" + stamp2, name2
        stem = path[:-len("_loop.csv")]
        rows, last = 0, ""
        with open(path, newline="") as fh:
            next(fh, None)
            for line in fh:
                rows += 1
                last = line
        secs = num(last.split(",")[0]) / 1000.0 if last else 0.0
        cfg = read_config(stem)
        code = cfg.get("build.branch", "")
        if cfg.get("build.commit"):
            code = (code + "@" if code else "") + cfg["build.commit"] + ("+local" if cfg.get("build.dirty") == "true" else "")
        tune, notes = "", []
        if os.path.exists(stem + "_events.log"):
            ev = open(stem + "_events.log", errors="replace").read()
            m = re.search(r"tune=(\S+)", ev)
            tune = m.group(1) if m else ""
            for tag in ("WARN", "ERROR", "FAULT", "EXCEPTION", "SOFT_LIMIT", "STALL"):
                n = ev.count(tag)
                if n:
                    notes.append("%s x%d" % (tag, n))
        if rows == 0:
            notes.insert(0, "EMPTY")
        print("%-15s %-16s %7.1f %6d  %-26s %-18s %s" % (stamp, name[:16], secs, rows, code[:26] or "?", tune[:18], ", ".join(notes)))
    if len(files) > 40:
        print("... %d older runs" % (len(files) - 40))


def read_config(stem):
    cfg = {}
    if os.path.exists(stem + "_config.txt"):
        for line in open(stem + "_config.txt", errors="replace"):
            k, sep, v = line.partition("=")
            if sep:
                cfg[k.strip()] = v.strip()
    return cfg


def evidence(runs):
    """Print one line per run for the pull request; exit 1 if any run can't count as evidence."""
    import subprocess
    bad = 0
    for run in runs:
        path = run if run.endswith("_loop.csv") else (glob.glob(os.path.join("logs", "hub", "**", run + "*_loop.csv"), recursive=True) or [run])[0]
        stem = path[:-len("_loop.csv")] if path.endswith("_loop.csv") else path
        if not os.path.exists(path):
            print("NO   %s: log not found (python3 tools/deploy/auto_deploy.py logs)" % run); bad += 1; continue
        cfg = read_config(stem)
        commit, branch, dirty = cfg.get("build.commit"), cfg.get("build.branch", "?"), cfg.get("build.dirty")
        name = os.path.basename(stem)
        if not commit:
            print("NO   %s: no code version recorded (made before version stamping); can't prove which code ran" % name); bad += 1; continue
        if dirty == "true":
            print("NO   %s: built from uncommitted changes (%s@%s+local); the PR's code isn't what ran" % (name, branch, commit)); bad += 1; continue
        on = subprocess.run(["git", "merge-base", "--is-ancestor", commit, "HEAD"], capture_output=True).returncode == 0
        later = subprocess.run(["git", "rev-list", "--count", commit + "..HEAD", "--", "TeamCode"], capture_output=True, text=True).stdout.strip()
        if not on:
            print("NO   %s: ran %s@%s, which is not in this branch's history" % (name, branch, commit)); bad += 1; continue
        note = "" if later in ("", "0") else " (note: %s robot-code commit(s) since; retest if they change behaviour)" % later
        print("OK   %s: ran %s@%s, a clean commit on this branch%s" % (name, branch, commit, note))
    return 1 if bad else 0


def main():
    if "--evidence" in sys.argv:
        return evidence([a for a in sys.argv[1:] if a != "--evidence"])
    if "--list" in sys.argv:
        rest = [a for a in sys.argv[1:] if a != "--list"]
        return list_runs(rest[0] if rest else "logs/hub")
    pos = [a for i, a in enumerate(sys.argv[1:], 1)
           if not a.startswith("--") and not sys.argv[i - 1] in ("--cols", "--from", "--to", "--rows", "--events")]
    path = find_csv(pos[0] if pos else "logs/hub")
    stem = path[:-len("_loop.csv")] if path.endswith("_loop.csv") else os.path.splitext(path)[0]

    with open(path, newline="") as fh:
        reader = csv.reader(fh)
        header = next(reader)
        rows = [r for r in reader if len(r) == len(header)]   # drops a truncated last row
    if not rows:
        sys.exit("%s: header only, no data rows" % path)

    t = [num(r[0]) / 1000.0 for r in rows]
    t0 = t[0]
    lo, hi = arg("--from"), arg("--to")
    keep = [i for i, ts in enumerate(t)
            if (not lo or ts - t0 >= float(lo)) and (not hi or ts - t0 <= float(hi))]
    if not keep:
        sys.exit("no rows in that time window (run is %.1f s long)" % (t[-1] - t0))

    print("FILE %s" % path)
    print("rows=%d duration=%.1fs columns=%d%s" % (
        len(rows), t[-1] - t0, len(header) - 1,
        "  window=%.1f-%.1fs rows=%d" % (t[keep[0]] - t0, t[keep[-1]] - t0, len(keep)) if lo or hi else ""))
    dts = sorted((t[i] - t[i - 1]) * 1000 for i in keep[1:] if i > 0)
    if dts:
        print("loop dt ms: p50=%.1f p95=%.1f max=%.1f (~%.0f Hz)" % (
            pct(dts, .5), pct(dts, .95), dts[-1], 1000 / pct(dts, .5) if pct(dts, .5) else 0))

    wanted = [w for w in (arg("--cols") or "").split(",") if w]
    cols = [c for c in range(1, len(header)) if not wanted or any(w in header[c] for w in wanted)]
    width = max([len(header[c]) for c in cols] + [6])
    print("%-*s %10s %10s %10s %10s %s" % (width, "column", "min", "p50", "max", "mean", "missing"))
    for c in cols:
        vals = [num(rows[i][c]) for i in keep]
        good = sorted(v for v in vals if not math.isnan(v))
        miss = len(vals) - len(good)
        if not good:
            print("%-*s %10s" % (width, header[c], "(all missing)"))
            continue
        print("%-*s %10.4g %10.4g %10.4g %10.4g %s" % (
            width, header[c], good[0], pct(good, .5), good[-1], sum(good) / len(good),
            ("%d" % miss) if miss else ""))

    n_rows = arg("--rows")
    if n_rows is not None:
        n = min(int(n_rows or 30), 60)
        step = max(1, len(keep) // n)
        show = cols[:12]
        print("\n%8s " % "t_s" + " ".join("%12s" % header[c][:12] for c in show))
        for i in keep[::step][:n]:
            print("%8.2f " % (t[i] - t0) + " ".join("%12.5g" % num(rows[i][c]) for c in show))
        if len(cols) > 12:
            print("(first 12 of %d columns; narrow with --cols)" % len(cols))

    ev = arg("--events")
    if ev is not None:
        f = stem + "_events.log"
        if os.path.exists(f):
            lines = [l.rstrip() for l in open(f) if not ev or ev in l]
            print("\nEVENTS %s (%d%s)" % (f, len(lines), " matching" if ev else ""))
            for l in lines[:80]:
                print("  " + l)
            if len(lines) > 80:
                print("  ... %d more (filter: --events <text>)" % (len(lines) - 80))
    if arg("--config", has_value=False):
        f = stem + "_config.txt"
        if os.path.exists(f):
            print("\nCONFIG %s" % f)
            print(open(f).read()[:6000])


if __name__ == "__main__":
    sys.exit(main())
