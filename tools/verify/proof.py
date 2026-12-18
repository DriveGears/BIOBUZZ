#!/usr/bin/env python3
"""Proof checker: did the robot do what we wanted? (docs/claude/VERIFICATION.md)

Checks one robot run against acceptance criteria written BEFORE the test, and that the run's code
is a clean commit on this branch. Prints pass/fail per criterion; --write saves a proof record.

  python3 -I tools/verify/proof.py <run stamp | *_loop.csv> --criteria shooter
        [--only SHOOT-A1,SHOOT-A3] --test-id shooter-kp-step-3 --programmer <name>
        [--observed "what the programmer saw"] [--write] [--draft]

  --criteria shooter   reads tools/verify/acceptance/shooter.json
  --write              saves proofs/<date>_<test-id>.json (commit it with the change it proves)
  --draft              allow criteria still marked "draft" (result is never valid evidence)

Criterion types (fields in the acceptance file):
  max / min / range   every value of `column` in the window is <= value / >= value / in [min, max]
  track               |column - target| <= tol for at least hold_s continuously; target is a
                      column name or a number; optional within_s: that stretch must start within
                      within_s of the window start
  loop_p95_ms         95th-percentile loop time <= value
  no_event / event    no line / at least one line of *_events.log contains one of `tags`
Window fields (optional, any type): from_s, to_s (seconds from run start), after (column name:
window starts at the first row where it is true/non-zero), where (column name: only rows where
it is true/non-zero count).
Exit 0 only if the verdict is "pass".
"""
import csv
import datetime
import glob
import io
import json
import math
import os
import sys
from contextlib import redirect_stdout

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, "tools"))
import log_summary  # noqa: E402  (evidence check and config reader live there)

ACCEPT = os.path.join(REPO, "tools", "verify", "acceptance")


def arg(name, default=None):
    if name in sys.argv:
        i = sys.argv.index(name)
        if i + 1 < len(sys.argv) and not sys.argv[i + 1].startswith("--"):
            return sys.argv[i + 1]
    return default


def num(s):
    try:
        return float(s)
    except (TypeError, ValueError):
        return math.nan


def truthy(v):
    return v.strip().lower() in ("true", "1", "1.0") if isinstance(v, str) else bool(v)


def find_run(run):
    if run.endswith("_loop.csv") and os.path.exists(run):
        return run
    if os.path.exists(run + "_loop.csv"):
        return run + "_loop.csv"
    hits = sorted(glob.glob(os.path.join(REPO, "logs", "hub", "**", run + "*_loop.csv"), recursive=True))
    if not hits:
        sys.exit("run %s not found under logs/hub (python3 tools/deploy/auto_deploy.py logs)" % run)
    return hits[-1]


def load(path):
    with open(path, newline="") as fh:
        r = csv.reader(fh)
        header = next(r)
        rows = [x for x in r if len(x) == len(header)]
    if not rows:
        sys.exit("%s has no data rows" % path)
    t0 = num(rows[0][0])
    return header, rows, [(num(x[0]) - t0) / 1000.0 for x in rows]


def window(c, header, rows, t):
    col = {h: i for i, h in enumerate(header)}
    for k in ("after", "where"):
        if c.get(k) and c[k] not in col:
            return None, "column %r not in this log" % c[k]
    start = c.get("from_s", 0.0)
    if c.get("after"):
        first = next((t[i] for i, x in enumerate(rows) if truthy(x[col[c["after"]]])), None)
        if first is None:
            return None, "%s never became true" % c["after"]
        start = max(start, first)
    end = c.get("to_s", float("inf"))
    keep = [i for i in range(len(rows)) if start <= t[i] <= end
            and (not c.get("where") or truthy(rows[i][col[c["where"]]]))]
    if not keep:
        return None, "no rows in the window"
    return keep, None


def evaluate(c, header, rows, t, events):
    kind = c["type"]
    if kind in ("no_event", "event"):
        n = sum(1 for l in events if any(tag in l for tag in c["tags"]))
        ok = (n == 0) if kind == "no_event" else (n > 0)
        return ok, "%d matching event line(s)" % n
    keep, why = window(c, header, rows, t)
    if keep is None:
        return False, why
    if kind == "loop_p95_ms":
        dts = sorted((t[i] - t[i - 1]) * 1000 for i in keep if i > 0)
        p95 = dts[min(len(dts) - 1, int(len(dts) * .95))] if dts else math.nan
        return p95 <= c["value"], "p95 %.1f ms over %d loops" % (p95, len(dts))
    col = {h: i for i, h in enumerate(header)}
    if c["column"] not in col:
        return False, "column %r not in this log (check names with log_summary.py --cols)" % c["column"]
    vals = [(i, num(rows[i][col[c["column"]]])) for i in keep]
    vals = [(i, v) for i, v in vals if not math.isnan(v)]
    if not vals:
        return False, "%s has no values in the window" % c["column"]
    lo, hi = min(v for _, v in vals), max(v for _, v in vals)
    span = "%.4g to %.4g over %.1f s" % (lo, hi, t[keep[-1]] - t[keep[0]])
    if kind == "max":
        return hi <= c["value"], "max %.4g (limit %.4g); %s" % (hi, c["value"], span)
    if kind == "min":
        return lo >= c["value"], "min %.4g (limit %.4g); %s" % (lo, c["value"], span)
    if kind == "range":
        return c["min"] <= lo and hi <= c["max"], span
    if kind == "track":
        tgt = c["target"]
        if isinstance(tgt, str) and tgt not in col:
            return False, "target column %r not in this log" % tgt
        best, best_err, run_start, run_err = 0.0, math.nan, None, 0.0
        w0 = t[keep[0]]
        for i, v in vals:
            target = num(rows[i][col[tgt]]) if isinstance(tgt, str) else float(tgt)
            err = abs(v - target)
            if err <= c["tol"]:
                if run_start is None:
                    run_start, run_err = t[i], 0.0
                    if c.get("within_s") is not None and run_start - w0 > c["within_s"]:
                        run_start = None
                        continue
                run_err = max(run_err, err)
                if t[i] - run_start > best:
                    best, best_err = t[i] - run_start, run_err
            else:
                run_start = None
        ok = best >= c["hold_s"]
        return ok, "longest stretch within %.4g: %.2f s (need %.2f s), max error there %.4g" % (
            c["tol"], best, c["hold_s"], best_err)
    return False, "unknown criterion type %r" % kind


def main():
    os.chdir(REPO)
    pos = [a for i, a in enumerate(sys.argv[1:], 1) if not a.startswith("--")
           and sys.argv[i - 1] not in ("--criteria", "--only", "--test-id", "--programmer", "--observed")]
    name = arg("--criteria")
    if not pos or not name:
        print(__doc__)
        return 2
    spec_path = os.path.join(ACCEPT, name + ".json")
    spec = json.load(open(spec_path))
    draft = spec.get("status") != "approved"
    if draft and "--draft" not in sys.argv:
        sys.exit("%s is still '%s': the lead sets real limits and status 'approved' before it can prove "
                 "anything (use --draft to try it)." % (os.path.relpath(spec_path, REPO), spec.get("status")))
    only = [x for x in (arg("--only") or "").split(",") if x]
    crit = [c for c in spec["criteria"] if not only or c["id"] in only]

    path = find_run(pos[0])
    stem = path[:-len("_loop.csv")]
    header, rows, t = load(path)
    events = open(stem + "_events.log", errors="replace").read().splitlines() if os.path.exists(stem + "_events.log") else []
    cfg = log_summary.read_config(stem)
    buf = io.StringIO()
    with redirect_stdout(buf):
        ev_bad = log_summary.evidence([path])
    ev_line = buf.getvalue().strip()

    results = []
    print("RUN  %s  (%d rows, %.1f s)" % (os.path.basename(stem), len(rows), t[-1]))
    print("CODE %s" % ev_line)
    for c in crit:
        ok, value = evaluate(c, header, rows, t, events)
        results.append({"id": c["id"], "title": c.get("title", ""), "result": "pass" if ok else "fail", "value": value})
        print("%-4s %-10s %s: %s" % ("ok" if ok else "FAIL", c["id"], c.get("title", ""), value))

    all_ok = all(r["result"] == "pass" for r in results) and bool(results)
    verdict = "draft-criteria" if draft else ("not-evidence" if ev_bad else ("pass" if all_ok else "fail"))
    print("VERDICT %s" % verdict)
    if "--write" in sys.argv:
        test_id = arg("--test-id") or sys.exit("--write needs --test-id")
        rec = {
            "schema": 1, "test_id": test_id, "run_id": os.path.basename(stem),
            "log": os.path.relpath(path, REPO),
            "build": {"branch": cfg.get("build.branch"), "commit": cfg.get("build.commit"),
                      "dirty": cfg.get("build.dirty") == "true"},
            "code_check": ev_line, "programmer": arg("--programmer", ""), "observed": arg("--observed", ""),
            "criteria_file": os.path.relpath(spec_path, REPO), "criteria": results, "verdict": verdict,
            "checked": datetime.datetime.now().isoformat(timespec="seconds"),
        }
        os.makedirs(os.path.join(REPO, "proofs"), exist_ok=True)
        out = os.path.join(REPO, "proofs", "%s_%s.json" % (datetime.date.today().isoformat(), test_id))
        with open(out, "w") as fh:
            json.dump(rec, fh, indent=2)
            fh.write("\n")
        print("saved %s" % os.path.relpath(out, REPO))
    return 0 if verdict == "pass" else 1


if __name__ == "__main__":
    sys.exit(main())
