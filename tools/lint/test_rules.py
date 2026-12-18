#!/usr/bin/env python3
"""Proves every lint rule against its fixtures (gate steps 3 and 4 in docs/claude/RULES.md).

  python3 -I tools/lint/test_rules.py          all rules
  python3 -I tools/lint/test_rules.py R-021    one rule

For each rule: EVERY file in fixtures/<ID>/bad/ (every line of bad/tracked.txt) must be flagged (except files whose first line says `// fixture: context`), and
fixtures/<ID>/good/ must produce none. A rule with no fixtures fails: an untested check
can't be trusted (LESSONS.md, 2026-12-15). Also checks every rule is listed in RULES.md.
Exit 1 on any failure. GitHub runs this on every push.
"""
import os
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import engine  # noqa: E402

HERE = Path(__file__).resolve().parent
FIX = HERE / "fixtures"
REGISTRY = HERE.parents[1] / "docs" / "claude" / "RULES.md"


def hits(rule, tree):
    tracked = []
    t = tree / "tracked.txt"
    if t.exists():
        tracked = [l.strip() for l in t.read_text().splitlines() if l.strip()]
    found = engine.run(tree, tracked, lambda p: Path(p).relative_to(tree).as_posix(), rules=[rule])
    return [(p, m) for r, p, m in found]


def main():
    only = [a for a in sys.argv[1:] if a.startswith("R-")]
    rules = [r for r in engine.load_rules() if not only or r.ID in only]
    registry = REGISTRY.read_text(encoding="utf-8") if REGISTRY.exists() else ""
    bad = 0
    for r in rules:
        problems = []
        for kind in ("bad", "good"):
            if not (FIX / r.ID / kind).is_dir():
                problems.append("no fixtures/%s/%s/" % (r.ID, kind))
        if not problems:
            b = hits(r, FIX / r.ID / "bad")
            g = hits(r, FIX / r.ID / "good")
            tree = FIX / r.ID / "bad"
            want = {f.relative_to(tree).as_posix() for f in tree.rglob("*.java")
                    if "fixture: context" not in f.read_text().split("\n", 1)[0]}
            if (tree / "tracked.txt").exists():
                want |= {l.strip() for l in (tree / "tracked.txt").read_text().splitlines() if l.strip()}
            missed = sorted(want - {p for p, _ in b})
            if missed:
                problems.append("bad fixture NOT flagged: %s (the rule misses a mistake it exists for)" % ", ".join(missed))
            if g:
                problems.append("good fixture flagged (false alarm): %s" % g[0][1])
            if any(("[%s]" % r.ID) not in m for _, m in b):
                problems.append("message doesn't cite [%s]" % r.ID)
        if not re.search(r"\|\s*%s\s*\|" % re.escape(r.ID), registry):
            problems.append("not listed in docs/claude/RULES.md")
        if problems:
            bad += 1
            print("FAIL %s %-22s %s" % (r.ID, r.SLUG, "; ".join(problems)))
        else:
            print("ok   %s %-22s %-9s bad: %d hit(s), good: 0" % (r.ID, r.SLUG, r.STATE, len(b)))
    print("\n%d rule(s), %d failing" % (len(rules), bad))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
