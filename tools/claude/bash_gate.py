#!/usr/bin/env python3
"""Claude Code PreToolUse gate for Bash commands (wired in .claude/settings.json).

The permission lists in settings.json match command *prefixes*, so a flag in the middle
of a command (git commit -m x --no-verify) or an unusual spelling of a push to master
(git push origin HEAD:master) can slip past them. This gate reads the actual command
and blocks those cases, and runs the convention check before every commit and push so a
broken rule never leaves the laptop.

Exit 0 = allow. Exit 2 = block; the message on stderr is shown to Claude, which must
explain it to the programmer and fix the cause (never work around the gate).
If the gate itself breaks, it allows the command and prints a warning; GitHub's build
check is the final guard.
"""
import json
import os
import re
import subprocess
import sys

MAIN_BRANCHES = ("master", "main")


def strip_quoted(cmd):
    """Remove quoted strings so words inside commit messages don't trigger rules."""
    cmd = re.sub(r"'[^']*'", "''", cmd)
    return re.sub(r'"(?:\\.|[^"\\])*"', '""', cmd)


def errors_only(out):
    """Drop grandfathered warnings so the real problem is visible."""
    lines = [l for l in out.splitlines() if not l.startswith("warning (grandfathered)")]
    return "\n".join(lines)[-2500:]


def block(msg):
    print("BLOCKED by BIOBUZZ guardrail gate: " + msg, file=sys.stderr)
    print("Explain this to the programmer in plain words and fix the cause; "
          "don't try another way around it. See docs/claude/GUARDRAILS.md.", file=sys.stderr)
    sys.exit(2)


def current_branch(root):
    try:
        out = subprocess.run(["git", "rev-parse", "--abbrev-ref", "HEAD"], cwd=root,
                             capture_output=True, text=True, timeout=10)
        return out.stdout.strip()
    except Exception:
        return ""


def check(cmd, root):
    bare = strip_quoted(cmd)
    # Split chained commands (&&, ||, ;, |) and look at each git commit/push.
    for part in re.split(r"&&|\|\||;|\|", bare):
        words = part.split()
        if len(words) < 2 or words[0] != "git":
            continue
        # skip "git -C dir" style global options
        i = 1
        while i < len(words) and words[i].startswith("-"):
            i += 2 if words[i] in ("-C", "-c") else 1
        if i >= len(words):
            continue
        sub, args = words[i], words[i + 1:]

        if sub in ("commit", "push", "merge", "revert") and "--no-verify" in args:
            block("--no-verify skips the team's checks. Commit/push normally and fix what the "
                  "check reports.")
        if sub == "commit" and "-n" in args:
            block("'git commit -n' is --no-verify (skips checks). Commit without it.")

        if sub == "push":
            targets = [a for a in args if not a.startswith("-")]
            for t in targets[1:]:  # first non-flag word is the remote
                dest = t.split(":")[-1].replace("refs/heads/", "").lstrip("+")
                if dest in MAIN_BRANCHES:
                    block("pushing to %s. master only changes through a pull request the lead "
                          "approves: use the request-approval skill." % dest)
            if len(targets) <= 1 and current_branch(root) in MAIN_BRANCHES:
                block("you are on master; a plain 'git push' would push to master. Move the work "
                      "to the programmer's own branch (git switch -c <name>/<topic>), then push.")

        if sub in ("commit", "push"):
            checker = os.path.join(root, "tools", "ci", "check_conventions.py")
            if os.path.exists(checker):
                r = subprocess.run([sys.executable, "-I", checker], cwd=root,
                                   capture_output=True, text=True, timeout=60)
                if r.returncode != 0:
                    block("the convention check fails, so this %s would put a rule break on "
                          "GitHub.\n%s" % (sub, errors_only(r.stdout + r.stderr)))
            docs = os.path.join(root, "tools", "ci", "check_docs.py")
            if os.path.exists(docs):
                r = subprocess.run([sys.executable, "-I", docs], cwd=root,
                                   capture_output=True, text=True, timeout=60)
                if r.returncode != 0:
                    block("the docs check fails (broken link or rule file too long).\n%s"
                          % errors_only(r.stdout + r.stderr))


def main():
    try:
        data = json.load(sys.stdin)
        cmd = (data.get("tool_input") or {}).get("command") or ""
        root = os.environ.get("CLAUDE_PROJECT_DIR") or data.get("cwd") or os.getcwd()
    except Exception as e:  # never block on our own bug
        print("bash_gate: could not read hook input (%s); allowing" % e, file=sys.stderr)
        return 0
    try:
        check(cmd, root)
    except SystemExit:
        raise
    except Exception as e:
        print("bash_gate: internal error (%s); allowing" % e, file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
