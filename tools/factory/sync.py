#!/usr/bin/env python3
"""Bring factory-owned files from the FTC Software Factory template into this team's repo.

  python3 -I tools/factory/sync.py <template checkout>            dry run: list what would change
  python3 -I tools/factory/sync.py <template checkout> --apply    copy them onto the current branch
  python3 -I tools/factory/sync.py --owner <path> [...]           say who owns a path

Only paths that tools/factory/factory_files.json marks factory-owned are copied; team-owned files
(this robot's values, ROBOT.md, LESSONS.md, the baseline, acceptance criteria) are never touched.
Nothing is deleted: a factory file the template no longer has is listed for a human to remove.
--apply refuses to run on master/main or with uncommitted changes. Afterwards run every check,
commit, and open a pull request for the lead (docs/claude/STRUCTURE.md).
"""
import filecmp
import fnmatch
import json
import os
import shutil
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SPEC = os.path.join(REPO, "tools", "factory", "factory_files.json")


def match(path, pattern):
    if pattern.endswith("/**"):
        return path.startswith(pattern[:-2])
    return fnmatch.fnmatchcase(path, pattern) and path.count("/") == pattern.count("/")


def owner(path, spec):
    if any(match(path, p) for p in spec["team"]):
        return "team"
    if any(match(path, p) for p in spec["factory"]):
        return "factory"
    return "team"


def files_under(root):
    out = []
    for d, dirs, fs in os.walk(root):
        dirs[:] = [x for x in dirs if x not in (".git", "build", ".gradle", "logs", "__pycache__")]
        for f in fs:
            out.append(os.path.relpath(os.path.join(d, f), root).replace(os.sep, "/"))
    return out


def git(*args):
    return subprocess.run(["git"] + list(args), cwd=REPO, capture_output=True, text=True).stdout.strip()


def main():
    spec = json.load(open(SPEC))
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if "--owner" in sys.argv:
        for p in args:
            print("%-8s %s" % (owner(p.replace(os.sep, "/"), spec), p))
        return 0
    if not args or not os.path.isdir(args[0]):
        print(__doc__)
        return 2
    tpl = os.path.abspath(args[0])
    tspec = json.load(open(os.path.join(tpl, "tools", "factory", "factory_files.json"))) \
        if os.path.exists(os.path.join(tpl, "tools", "factory", "factory_files.json")) else spec
    added, changed, gone = [], [], []
    for p in sorted(files_under(tpl)):
        if owner(p, spec) != "factory" or owner(p, tspec) != "factory":
            continue
        mine = os.path.join(REPO, p)
        if not os.path.exists(mine):
            added.append(p)
        elif not filecmp.cmp(mine, os.path.join(tpl, p), shallow=False):
            changed.append(p)
    tpl_files = set(files_under(tpl))
    for p in sorted(files_under(REPO)):
        if owner(p, spec) == "factory" and p not in tpl_files:
            gone.append(p)
    for tag, lst in (("new", added), ("changed", changed), ("not in template (remove by hand if retired)", gone)):
        for p in lst:
            print("%-9s %s" % (tag.split(" ")[0], p))
    print("\n%d new, %d changed, %d only here" % (len(added), len(changed), len(gone)))
    if "--apply" not in sys.argv:
        print("Dry run. Add --apply to copy the new and changed files onto this branch.")
        return 0
    branch = git("branch", "--show-current")
    if branch in ("master", "main", ""):
        print("Refusing: switch to a branch first (e.g. <name>/factory-sync); master changes only by pull request.")
        return 1
    if git("status", "--porcelain"):
        print("Refusing: commit or stash your changes first, so the sync is its own reviewable commit.")
        return 1
    for p in added + changed:
        dst = os.path.join(REPO, p)
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        shutil.copy2(os.path.join(tpl, p), dst)
    print("Copied %d file(s). Now: run the checks, commit 'Sync factory files', push, open a PR." % len(added + changed))
    return 0


if __name__ == "__main__":
    sys.exit(main())
