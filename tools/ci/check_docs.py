#!/usr/bin/env python3
"""Check that the team's rule files stay usable. Runs in GitHub's build check and before
every commit/push from Claude Code.

  - every relative link in CLAUDE.md, docs/ and .claude/skills/ points to a file that exists;
  - every skill named in CLAUDE.md exists in .claude/skills/<name>/SKILL.md;
  - every skill has a name and description (that's how Claude knows when to use it);
  - rule files stay short enough to actually be read (size budgets below);
  - tuning reports stay summaries: at most 500 lines, no code block over 40 lines (source code
    and raw rows are identified by commit and log name, never pasted).

Usage: python3 -I tools/ci/check_docs.py   (exit 1 on any problem)
"""
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# Long rule files get skimmed and their rules get missed. Split before raising a budget.
BUDGETS = {"CLAUDE.md": 110, os.path.join("docs", "claude", "CODE_MAP.md"): 400,
           os.path.join("docs", "claude", "LOG_COLUMNS.md"): 400}   # generated pages
DEFAULT_DOC_BUDGET = 200          # docs/claude/*.md
SKILL_BUDGET = 120                # .claude/skills/*/SKILL.md

REPORT_BUDGET = 500
REPORT_MAX_CODE_BLOCK = 40
# Reports written before this rule existed. Don't add to this list.
GRANDFATHERED_REPORTS = {"TUNING_REPORT_2026-12-11.md"}

LINK = re.compile(r"\]\(([^)\s]+)\)")


def md_files():
    yield os.path.join(ROOT, "CLAUDE.md")
    for base in ("docs", os.path.join(".claude", "skills")):
        for d, _, files in os.walk(os.path.join(ROOT, base)):
            for f in files:
                if f.endswith(".md"):
                    yield os.path.join(d, f)


def strip_code(text):
    text = re.sub(r"```.*?```", "", text, flags=re.S)
    return re.sub(r"`[^`\n]*`", "", text)


def main():
    problems = []
    for path in md_files():
        if not os.path.exists(path):
            continue
        rel = os.path.relpath(path, ROOT)
        with open(path, encoding="utf-8") as fh:
            text = fh.read()
        lines = text.count("\n") + 1

        for target in LINK.findall(strip_code(text)):
            if re.match(r"^[a-z]+:", target) or target.startswith("#"):
                continue
            target = target.split("#")[0]
            if "<" in target:     # template placeholder like <date>
                continue
            if not os.path.exists(os.path.normpath(os.path.join(os.path.dirname(path), target))):
                problems.append("%s: broken link -> %s" % (rel, target))

        if rel in BUDGETS:
            budget = BUDGETS[rel]
        elif rel.startswith(os.path.join("docs", "claude")) and os.sep not in rel[len("docs/claude/"):]:
            budget = DEFAULT_DOC_BUDGET
        elif rel.endswith("SKILL.md"):
            budget = SKILL_BUDGET
            head = text.split("---")
            if not (text.startswith("---") and len(head) >= 3
                    and re.search(r"^name:\s*\S", head[1], re.M)
                    and re.search(r"^description:\s*\S", head[1], re.M)):
                problems.append("%s: needs front matter with name: and description:" % rel)
        else:
            budget = None
        if budget and lines > budget:
            problems.append("%s: %d lines, budget %d (move detail into a linked doc)" % (rel, lines, budget))

    import glob
    for path in sorted(glob.glob(os.path.join(ROOT, "tools", "TUNING_REPORT_*.md"))):
        name = os.path.basename(path)
        if name in GRANDFATHERED_REPORTS:
            continue
        text = open(path, encoding="utf-8").read()
        n = text.count("\n") + 1
        if n > REPORT_BUDGET:
            problems.append("tools/%s: %d lines, budget %d (summarize; reference commits and log files "
                            "instead of pasting them)" % (name, n, REPORT_BUDGET))
        for block in re.findall(r"```.*?```", text, flags=re.S):
            if block.count("\n") > REPORT_MAX_CODE_BLOCK:
                problems.append("tools/%s: a code block has %d lines (max %d); don't paste source "
                                "code or raw log rows" % (name, block.count("\n"), REPORT_MAX_CODE_BLOCK))
                break

    claude_md = open(os.path.join(ROOT, "CLAUDE.md"), encoding="utf-8").read()
    for name in sorted(set(re.findall(r"`/?([a-z][a-z-]+)` skill", claude_md))):
        if not os.path.exists(os.path.join(ROOT, ".claude", "skills", name, "SKILL.md")):
            problems.append("CLAUDE.md: names skill '%s' but .claude/skills/%s/SKILL.md is missing" % (name, name))

    if problems:
        print("Docs check: %d problem(s)" % len(problems))
        for p in problems:
            print("  ERROR " + p)
        return 1
    print("Docs check: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
