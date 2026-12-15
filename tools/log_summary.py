#!/usr/bin/env python3
"""Compact summary of a FlightRecorder run, so Claude never has to read a raw CSV.

  python3 -I tools/log_summary.py <loop.csv | run folder | logs/hub>   newest run if a folder
      --cols tur_,shoot_rpm     only columns containing any of these (comma separated)
      --from 2.5 --to 9         time window in seconds from the start of the run
      --rows 30                 also print a downsampled table (max 60 rows) of the chosen columns
      --events [text]           print the run's events (optionally only lines containing text)
      --config                  print the run's _config.txt

Output: file, rows, duration, loop timing, then one line per column: min p50 max mean and how
many values are missing. For mechanism details use tools/analyze_turret_log.py or
tools/analyze_odometry_log.py.
"""
import csv
import glob
import math
import os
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


def main():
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
    main()
