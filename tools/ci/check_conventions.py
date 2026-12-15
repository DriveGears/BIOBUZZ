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
PROTECTED = Path(__file__).resolve().parent / "protected_values.json"
TESTS = REPO / "TeamCode/src/test"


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
        if re.search(r"\bwhile\s*\(\s*true\s*\)|\bfor\s*\(\s*;\s*;\s*\)", code):
            found.append(("infinite-loop", r, f"{name} has a loop that never checks for STOP; use while (opModeIsActive()) or a loop that ends"))
        if re.search(r"\bnew\s+Thread\s*\(|\bExecutors\s*\.", code):
            found.append(("new-thread", r, f"{name} starts its own thread; extra threads keep running after STOP and race the main loop"))
        if re.search(r"\bcatch\s*\([^)]*\)\s*\{\s*\}", code):
            found.append(("empty-catch", r, f"{name} has an empty catch block that hides failures; log it with recorder.event(...) or rethrow"))
        if (under.startswith("subsystems/") or under.startswith("hardware/") or under.startswith("opmodes/competitionTeleOp/")) \
                and re.search(r"\b(Thread\.)?sleep\s*\(", code):
            found.append(("blocking-sleep", r, f"{name} calls sleep(); it freezes the loop (drive, turret, STOP response). Use a timer and check it each loop"))
        if under.startswith("subsystems/") and name.lower().endswith("subsystem"):
            for method in ("logTo", "configSnapshot"):
                if not re.search(rf"\b{method}\s*\(", code):
                    found.append(("subsystem-api", r, f"{name} is missing {method}()"))

    tracked = subprocess.run(["git", "ls-files"], cwd=REPO, capture_output=True, text=True).stdout.splitlines()
    for t in tracked:
        if t.startswith("TeamCode/") and t.endswith((".kt", ".kts")) and not t.endswith("build.gradle.kts"):
            found.append(("kotlin-file", t, "the team's code is Java; don't add Kotlin files"))
        if (t.startswith("logs/") or t.endswith(".apk") or t.endswith("local.properties")
                or t.endswith("deploy.local.json") or t.endswith(".hprof")):
            found.append(("tracked-file", t, "this file must not be committed (git rm --cached it)"))
    return found


def check_protected():
    """Exact values that must not change without the lead. Never grandfathered."""
    found = []
    if not PROTECTED.exists():
        return found
    spec = json.loads(PROTECTED.read_text())
    how = "If this change is intended, update tools/ci/protected_values.json in the same PR and say why; the lead approves."

    def code_of(f):
        p = REPO / f
        return strip_comments(p.read_text(encoding="utf-8", errors="replace")) if p.exists() else None

    for v in spec.get("values", []):
        code = code_of(v["file"])
        m = re.search(rf"\b{v['name']}\s*=\s*([^;]+);", code or "")
        got = m.group(1).strip() if m else None
        if got != v["value"]:
            found.append(("protected-value", v["file"], f"{v['name']} is {got!r}, expected {v['value']!r} ({v['why']}). {how}"))

    dn = spec.get("device_names")
    if dn:
        have = dict(re.findall(r'static final String (\w+)\s*=\s*"([^"]*)"', code_of(dn["file"]) or ""))
        for const, want in dn["names"].items():
            if have.get(const) != want:
                found.append(("protected-device", dn["file"], f"device {const} is {have.get(const)!r}, expected {want!r} ({dn['why']}). {how}"))

    co = spec.get("competition_opmodes")
    if co:
        names = set()
        for f in SRC.glob("opmodes/competition*/**/*.java"):
            names.update(re.findall(r'@(?:TeleOp|Autonomous)\s*\(\s*name\s*=\s*"([^"]+)"', strip_comments(f.read_text(encoding="utf-8", errors="replace"))))
        for n in co["names"]:
            if n not in names:
                found.append(("protected-opmode", "opmodes/competition*", f'competition OpMode "{n}" is missing or renamed ({co["why"]}). {how}'))

    dep = spec.get("dependencies")
    if dep:
        p = REPO / dep["file"]
        lines = [l.strip() for l in p.read_text().splitlines() if re.match(r"\s*(implementation|api|annotationProcessor)\b", l)] if p.exists() else []
        if sorted(lines) != sorted(dep["lines"]):
            added = sorted(set(lines) - set(dep["lines"])); removed = sorted(set(dep["lines"]) - set(lines))
            found.append(("protected-dependency", dep["file"], f"libraries changed (added {added}, removed {removed}); {dep['why']}. {how}"))

    cs = spec.get("claude_safeguards")
    sp = REPO / ".claude" / "settings.json"
    if cs and sp.exists():
        try:
            st = json.loads(sp.read_text())
        except ValueError as e:
            st = {}
            found.append(("protected-safeguards", ".claude/settings.json", f"not valid JSON ({e}); Claude Code would ignore every rule in it"))
        hooks = st.get("hooks", {})
        for event, script in cs["hook_events"].items():
            cmds = [h.get("command", "") for g in hooks.get(event, []) for h in g.get("hooks", [])]
            if not any(script in c for c in cmds):
                found.append(("protected-safeguards", ".claude/settings.json", f"the {event} hook running {script} is missing ({cs['why']}). {how}"))
        matchers = " ".join(g.get("matcher", "") for g in hooks.get("PreToolUse", []))
        for tool in cs["gate_matcher_tools"]:
            if not re.search(rf"\b{tool}\b", matchers):
                found.append(("protected-safeguards", ".claude/settings.json", f"the tool gate no longer checks {tool} actions. {how}"))
        perms = st.get("permissions", {})
        for kind in ("deny", "ask"):
            missing = [e for e in cs.get("required_" + kind, []) if e not in perms.get(kind, [])]
            if missing:
                found.append(("protected-safeguards", ".claude/settings.json", f"{len(missing)} required '{kind}' rule(s) removed: {missing[:4]}. {how}"))
        if st.get("disableAllHooks"):
            found.append(("protected-safeguards", ".claude/settings.json", "disableAllHooks switches every safeguard off."))

    n_tests = 0
    for f in TESTS.rglob("*.java"):
        code = strip_comments(f.read_text(encoding="utf-8", errors="replace"))
        n_tests += len(re.findall(r"@Test\b", code))
        if re.search(r"@Ignore\b|\bAssume\s*\.", code):
            found.append(("protected-tests", rel(f), "tests are switched off (@Ignore/Assume). Fix the code or the test, never silence it."))
    if n_tests > spec.get("min_unit_tests", 0):
        print(f"note: {n_tests} unit tests now; raise min_unit_tests in tools/ci/protected_values.json to {n_tests} "
              "in this PR so they can't be quietly removed later")
    if n_tests < spec.get("min_unit_tests", 0):
        found.append(("protected-tests", "TeamCode/src/test", f"only {n_tests} unit tests, minimum {spec['min_unit_tests']}; tests were deleted. Restore them. {how}"))
    return found


def main():
    found = check()
    protected = check_protected()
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
    new += protected   # never grandfathered
    for rule, path, msg in new:
        print(f"ERROR [{rule}] {path}: {msg}")
    if new:
        print(f"\n{len(new)} new convention violation(s). See docs/claude/CODE_CONVENTIONS.md.")
        return 1
    print(f"Conventions OK ({len(old)} grandfathered warning(s)).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
