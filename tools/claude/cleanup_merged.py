#!/usr/bin/env python3
"""Delete local branches whose work is already in master through a merged pull request.

GitHub squash-merges PRs, so 'git branch -d' always says "not fully merged" afterwards, and
'git branch -D' is blocked for safety (it can throw away work). This deletes a local branch
only when its tip is exactly the head commit of a merged PR, so nothing can be lost.
Branches with commits after the merge, or with no merged PR, are left alone and listed.

Usage: python3 -I tools/claude/cleanup_merged.py           (dry run: shows what it would do)
       python3 -I tools/claude/cleanup_merged.py --delete
"""
import json
import subprocess
import sys


def run(*args):
    return subprocess.run(args, capture_output=True, text=True, check=True).stdout.strip()


def main():
    delete = "--delete" in sys.argv
    current = run("git", "rev-parse", "--abbrev-ref", "HEAD")
    branches = run("git", "for-each-ref", "--format=%(refname:short)", "refs/heads").split()
    for b in branches:
        if b in ("master", "main"):
            continue
        tip = run("git", "rev-parse", b)
        prs = json.loads(run("gh", "pr", "list", "--state", "merged", "--head", b,
                             "--json", "number,headRefOid", "--limit", "20"))
        match = [p for p in prs if p["headRefOid"] == tip]
        if not match:
            why = "has commits not in a merged PR" if prs else "no merged PR"
            print("keep   %s (%s)" % (b, why))
        elif b == current:
            print("keep   %s (merged in #%d, but you're on it: git switch master first)" % (b, match[0]["number"]))
        elif delete:
            run("git", "branch", "-D", b)
            print("delete %s (merged in #%d)" % (b, match[0]["number"]))
        else:
            print("would delete %s (merged in #%d)" % (b, match[0]["number"]))
    if not delete:
        print("(dry run; add --delete to remove the branches marked 'would delete')")


if __name__ == "__main__":
    main()
