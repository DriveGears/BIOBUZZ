#!/usr/bin/env python3
"""Lint engine for the FTC Software Factory. One rule = one file in tools/lint/rules/.

Every rule file defines:
  ID      "R-008"            permanent; also in docs/claude/RULES.md, its fixtures and its messages
  SLUG    "blocking-sleep"   the key used in tools/ci/conventions_baseline.json
  TITLE   one line
  STATE   "lint"       enforced: a new violation fails the check
          "verifying"  runs and reports, but does not fail yet (gate step 5 not done on real code)
  SCOPE   "class" -> check(name, cls, ctx) returns a list of messages for one Java class
          "repo"  -> check(tracked_files) returns a list of (path, message)

Fixtures prove each rule (docs/claude/RULES.md, gate steps 3-4):
  tools/lint/fixtures/<ID>/bad/   a mini source tree (or tracked.txt) the rule MUST flag
  tools/lint/fixtures/<ID>/good/  one it must NOT flag
Run them with: python3 -I tools/lint/test_rules.py

This file is imported by tools/ci/check_conventions.py, which keeps the baseline, the pinned
values and the command line the team already uses.
"""
import importlib.util
import re
from pathlib import Path

RULES_DIR = Path(__file__).resolve().parent / "rules"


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


def load_rules():
    rules = []
    for f in sorted(RULES_DIR.glob("R*.py")):
        spec = importlib.util.spec_from_file_location("lint_rule_" + f.stem, f)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        for attr in ("ID", "SLUG", "TITLE", "STATE", "SCOPE", "check"):
            if not hasattr(mod, attr):
                raise SystemExit("lint rule %s is missing %s" % (f.name, attr))
        if mod.STATE not in ("lint", "verifying"):
            raise SystemExit("lint rule %s has STATE %r (use 'lint' or 'verifying')" % (f.name, mod.STATE))
        mod.FILE = f
        rules.append(mod)
    ids = [r.ID for r in rules]
    dup = sorted({i for i in ids if ids.count(i) > 1})
    if dup:
        raise SystemExit("duplicate lint rule IDs: %s" % dup)
    return rules


def load_classes(src):
    """Every .java file under src -> {name: {path, under, code, extends}}."""
    classes = {}
    src = Path(src)
    for f in sorted(src.rglob("*.java")):
        code = strip_comments(f.read_text(encoding="utf-8", errors="replace"))
        m = re.search(r"\bclass\s+(\w+)(?:\s*<[^>{]*>)?\s+extends\s+(\w+)", code)
        classes[f.stem] = {"path": f, "under": f.relative_to(src).as_posix(), "code": code,
                           "extends": m.group(2) if m else None}
    return classes


class Context:
    def __init__(self, src, classes):
        self.src = Path(src)
        self.classes = classes

    def records(self, name, seen=None):
        """True if the class or any base class uses FlightRecorder."""
        seen = seen or set()
        if name not in self.classes or name in seen:
            return False
        seen.add(name)
        c = self.classes[name]
        return "FlightRecorder" in c["code"] or self.records(c["extends"], seen)


def run(src, tracked, rel, rules=None, only=None):
    """Return (rule, path, message) for every hit. rel(path) -> repo-relative string."""
    rules = rules if rules is not None else load_rules()
    if only:
        rules = [r for r in rules if r.ID in only]
    classes = load_classes(src)
    ctx = Context(src, classes)
    found = []
    for r in rules:
        if r.SCOPE == "class":
            for name, c in classes.items():
                for msg in r.check(name, c, ctx):
                    found.append((r, rel(c["path"]), msg))
        else:
            for path, msg in r.check(tracked):
                found.append((r, path, msg))
    return found
