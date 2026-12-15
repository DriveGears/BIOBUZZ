#!/usr/bin/env python3
"""
BIOBUZZ convention checker. Runs in CI on every push / pull request, and locally:

    python3 tools/ci/check_conventions.py             # check (exit 1 on NEW violations)
    python3 tools/ci/check_conventions.py --update-baseline   # lead only: accept current state

Rules (see docs/claude/CODE_CONVENTIONS.md and TELEMETRY.md):
  opmode-recorder    every enabled @TeleOp/@Autonomous records with FlightRecorder (itself or a base class)
  opmode-group       OpMode group is "Competition" (competition folders) or "Testing" (opmodes/testing)
  hardware-access    hardwareMap.get(...) only inside hardware/ (and PedroPathing/)
  device-name        hwMap.get(X.class, "literal") is forbidden: use a Specifications constant
  subsystem-api      every *Subsystem class has logTo(FlightRecorder) and configSnapshot()
  tracked-file       logs/, APKs, local.properties, deploy.local.json must never be committed

Existing violations are listed in tools/ci/conventions_baseline.json ("grandfathered"): they
are reported as warnings so they get fixed over time, but only NEW violations fail the check.
"""

import json
import re
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode"
BASELINE = Path(__file__).resolve().parent / "conventions_baseline.json"


def strip_comments(code):
    """Remove // and /* */ comments, keeping string/char literals intact."""
    out, i, n = [], 0, len(code)
    while i < n:
        c = code[i]
        if c in "\"'":
            j = i + 1
            while j < n and code[j] != c:
                j += 2 if code[j] == "\\" else 1
            out.append(code[i:j + 1])
            i = j + 1
        elif code.startswith("//", i):
            while i < n and code[i] != "\n":
                i += 1
        elif code.startswith("/*", i):
            end = code.find("*/", i + 2)
            out.append("\n" * code.count("\n", i, end if end >= 0 else n))
            i = n if end < 0 else end + 2
        else:
            out.append(c)
            i += 1
    return "".join(out)


def rel(p):
    return p.relative_to(REPO).as_posix()


def load_classes():
    classes = {}
    for f in sorted(SRC.rglob("*.java")):
        code = strip_comments(f.read_text(encoding="utf-8", errors="replace"))
        m = re.search(r"\bclass\s+(\w+)(?:\s*<[^>{]*>)?\s+extends\s+(\w+)", code)
        classes[f.stem] = {"path": f, "code": code, "extends": m.group(2) if m else None}
    return classes


def records(name, classes, seen=None):
    seen = seen or set()
    if name not in classes or name in seen:
        return False
    seen.add(name)
    c = classes[name]
    return "FlightRecorder" in c["code"] or records(c["extends"], classes, seen)


def check():
    classes = load_classes()
    found = []  # (rule, path, message)

    for name, c in classes.items():
        path, code = c["path"], c["code"]
        r = rel(path)
        under = path.relative_to(SRC).as_posix()
        ann = re.search(r'@(TeleOp|Autonomous)\s*\(((?:"(?:[^"\\]|\\.)*"|[^)"])*)\)', code)
        if ann:
            disabled = re.search(r"@Disabled\b", code) is not None
            if not disabled and not records(name, classes):
                found.append(("opmode-recorder", r, f"{name} doesn't record telemetry (FlightRecorder) itself or via its base class"))
            g = re.search(r'group\s*=\s*"([^"]*)"', ann.group(2))
            group = g.group(1) if g else None
            want = "Testing" if under.startswith("opmodes/testing/") else (
                "Competition" if under.startswith("opmodes/competition") else None)
            if want and group != want:
                found.append(("opmode-group", r, f'{name} has group={group!r}; OpModes in this folder use group = "{want}"'))
        if not (under.startswith("hardware/") or under.startswith("PedroPathing/")):
            if re.search(r"\b(hardwareMap|hwMap)\s*\.\s*(get|getAll|tryGet)\s*\(", code):
                found.append(("hardware-access", r, f"{name} reads hardwareMap directly; get devices through Hardware"))
        if re.search(r"\b(hardwareMap|hwMap)\s*\.\s*get\s*\(\s*\w+\.class\s*,\s*\"", code):
            found.append(("device-name", r, f"{name} uses a literal device name; add a constant to Specifications"))
        if under.startswith("subsystems/") and name.lower().endswith("subsystem"):
            for method in ("logTo", "configSnapshot"):
                if not re.search(rf"\b{method}\s*\(", code):
                    found.append(("subsystem-api", r, f"{name} is missing {method}()"))

    tracked = subprocess.run(["git", "ls-files"], cwd=REPO, capture_output=True, text=True).stdout.splitlines()
    for t in tracked:
        if (t.startswith("logs/") or t.endswith(".apk") or t.endswith("local.properties")
                or t.endswith("deploy.local.json") or t.endswith(".hprof")):
            found.append(("tracked-file", t, "this file must not be committed (git rm --cached it)"))
    return found


def main():
    found = check()
    keys = sorted({f"{rule}:{path}" for rule, path, _ in found})
    if "--update-baseline" in sys.argv:
        BASELINE.write_text(json.dumps({"_comment": "Grandfathered violations. Fix them over time; never add new ones by hand.",
                                        "violations": keys}, indent=2) + "\n")
        print(f"Baseline updated: {len(keys)} grandfathered violation(s).")
        return 0
    baseline = set(json.loads(BASELINE.read_text())["violations"]) if BASELINE.exists() else set()
    new = [f for f in found if f"{f[0]}:{f[1]}" not in baseline]
    old = [f for f in found if f"{f[0]}:{f[1]}" in baseline]
    fixed = sorted(baseline - set(keys))
    for rule, path, msg in old:
        print(f"warning (grandfathered) [{rule}] {path}: {msg}")
    for k in fixed:
        print(f"note: '{k}' is fixed. Remove it from tools/ci/conventions_baseline.json")
    for rule, path, msg in new:
        print(f"ERROR [{rule}] {path}: {msg}")
    if new:
        print(f"\n{len(new)} new convention violation(s). See docs/claude/CODE_CONVENTIONS.md.")
        return 1
    print(f"Conventions OK ({len(old)} grandfathered warning(s)).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
