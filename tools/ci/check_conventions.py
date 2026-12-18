#!/usr/bin/env python3
"""
BIOBUZZ convention checker. Runs in CI on every push / pull request, and locally:

    python3 tools/ci/check_conventions.py             # check (exit 1 on NEW violations)
    python3 tools/ci/check_conventions.py --update-baseline   # lead only: accept current state
    python3 tools/ci/check_conventions.py --verifying          # also show rules still being verified

Rules: one file each in tools/lint/rules/, listed with IDs in docs/claude/RULES.md and proven by
python3 -I tools/lint/test_rules.py. This file also checks the pinned values (protected_values.json).

Existing violations are listed in tools/ci/conventions_baseline.json ("grandfathered"): they
are reported as warnings so they get fixed over time, but only NEW violations fail the check.
"""

import json
import re
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "lint"))
import engine  # noqa: E402  tools/lint/engine.py: one file per rule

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


def check():
    """Per-file rules live one per file in tools/lint/rules/ (IDs in docs/claude/RULES.md).
    Returns (slug, path, message) for rules in state "lint"; prints "verifying" ones as info."""
    tracked = subprocess.run(["git", "ls-files"], cwd=REPO, capture_output=True, text=True).stdout.splitlines()
    found = []
    for r, path, msg in engine.run(SRC, tracked, lambda p: rel(Path(p))):
        if r.STATE == "lint":
            found.append((r.SLUG, path, msg))
        elif "--verifying" in sys.argv:
            print(f"info (verifying {r.ID}, not enforced yet) {path}: {msg}")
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

    lr = spec.get("lint_rules")
    if lr:
        have = {r.ID: r.STATE for r in engine.load_rules()}
        for rid, want in lr["states"].items():
            if have.get(rid) != want:
                found.append(("protected-lint-rule", f"tools/lint/rules ({rid})", f"{rid} is {have.get(rid) or 'deleted'!r}, expected {want!r} ({lr['why']}). {how}"))
        for rid in sorted(set(have) - set(lr["states"])):
            print(f"note: new lint rule {rid} ({have[rid]}); add it to lint_rules in tools/ci/protected_values.json in this PR")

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
