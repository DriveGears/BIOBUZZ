#!/usr/bin/env python3
"""Claude Code PreToolUse gate for Bash, Read, Write and Edit (wired in .claude/settings.json).

Three jobs:
1. Guardrails (Bash): block skipped checks and pushes to master; run checks before commit/push.
2. Risky AI changes (Write/Edit/commit): no whole-file rewrites of existing code, no Kotlin,
   no giant commits (docs/claude/RISKY_REQUESTS.md).
3. Token budget (Read and Bash): the team shares one account's usage limit, so block the
   reads that burn it for nothing (whole huge files, raw logs, SDK samples, build output,
   full CI logs) and say the cheap way instead. Rules: docs/claude/TOKENS.md.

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


BIG_FILE_LINES = 600       # whole-file reads above this need offset/limit or a search first
LOG_EXT = (".csv", ".log", ".txt", ".jsonl")
NEVER_READ = ("FtcRobotController/", "build/", ".gradle/", ".idea/", "logs/logcat/")


def save_tokens(msg):
    """Efficiency block: Claude should just use the cheaper way, no need to involve the programmer."""
    print("BLOCKED to save the team's shared usage limit (docs/claude/TOKENS.md): " + msg,
          file=sys.stderr)
    sys.exit(2)


def count_lines(path, stop=100000):
    n = 0
    with open(path, "rb") as fh:
        for n, _ in enumerate(fh, 1):
            if n >= stop:
                break
    return n


def rel_to(path, root):
    try:
        r = os.path.relpath(os.path.abspath(path), os.path.abspath(root))
    except ValueError:
        return path
    return path if r.startswith("..") else r


def check_read(inp, root):
    path = inp.get("file_path") or ""
    rel = rel_to(path, root).replace(os.sep, "/")
    for bad in NEVER_READ:
        if rel.startswith(bad) or ("/" + bad) in ("/" + rel):
            save_tokens("%s is generated output, the SDK sample app, or a raw logcat; the team never "
                        "edits it. Search it instead (git grep -n <text> -- %s) if you really need "
                        "something from it." % (rel, bad.rstrip("/")))
    if rel.endswith((".apk", ".aar", ".jar", ".so", ".class")):
        save_tokens("%s is a binary file." % rel)
    if inp.get("limit") or not os.path.isfile(path):
        return
    lines = count_lines(path)
    if rel.startswith("logs/") and rel.endswith(LOG_EXT) and lines > 60:
        save_tokens("%s is a raw robot log (%d lines). Use python3 -I tools/log_summary.py %s "
                    "(--cols, --from/--to, --rows, --events, --config) or the analyzers in tools/."
                    % (rel, lines, rel))
    if os.path.basename(rel).startswith("TUNING_REPORT_") and lines > 120:
        save_tokens("%s has %d lines. Read the top summary only (limit=100: Current settings, "
                    "Open items), or grep -n for the section you need." % (rel, lines))
    if lines > BIG_FILE_LINES:
        save_tokens("%s has %d lines. Find what you need first (grep -n '<method or name>' %s), "
                    "then Read with offset and limit around it." % (rel, lines, rel))


def check_bash_tokens(part, words, piped):
    cmd = words[0]
    if cmd in ("cat", "less", "more", "bat") and not piped:
        for w in words[1:]:
            if w.startswith("-") or not os.path.isfile(w):
                continue
            n = count_lines(w)
            if w.startswith("logs/") and w.endswith(LOG_EXT) and n > 60:
                save_tokens("%s is a raw robot log (%d lines): python3 -I tools/log_summary.py %s" % (w, n, w))
            if n > BIG_FILE_LINES:
                save_tokens("%s has %d lines: grep -n for what you need, then sed -n 'A,Bp' or Read "
                            "with offset/limit." % (w, n))
    if cmd == "gh" and "run" in words and "view" in words and "--log" in words and not piped:
        save_tokens("a full CI log is thousands of lines. Use gh run view <id> --log-failed, or "
                    "pipe --log into grep -E 'ERROR|FAILED|error:|Conventions|Docs check'.")
    if cmd == "git" and ("-p" in words or "--patch" in words) and "log" in words and not any(
            re.match(r"^(-\d+|-n|--max-count.*)$", w) for w in words):
        save_tokens("git log -p without a limit prints every diff in history. Use git log --oneline "
                    "or --stat, or add -n 3 and a path.")
    if cmd in ("grep", "egrep") and any(re.match(r"^-[a-zA-Z]*[rR]", w) for w in words[1:]) \
            and "--exclude-dir" not in part and "--include" not in part:
        save_tokens("grep -r also searches build output and logs. Use git grep -n '<text>' "
                    "(tracked files only), or add --exclude-dir=build --exclude-dir=logs.")
    if cmd in ("find",) and len(words) > 1 and words[1] in ("/", "~", os.path.expanduser("~")):
        save_tokens("searching the whole disk is slow and huge. Search inside the repo.")
    if cmd == "adb" and "logcat" in words and "-d" not in words:
        save_tokens("adb logcat without -d streams forever. Use python3 tools/deploy/auto_deploy.py logs "
                    "(saves logcat to logs/logcat/), then grep it.")
    if (cmd in ("./gradlew", "gradlew", "gradle") or cmd.endswith("/gradlew")) and \
            not any(w in ("-q", "--quiet") for w in words):
        save_tokens("gradle prints hundreds of progress lines. Add -q (errors still show), e.g. "
                    "./gradlew -q :TeamCode:testDebugUnitTest assembleDebug.")


MAX_COMMIT_LINES = 400     # changed lines in TeamCode/src/main per commit
MAX_COMMIT_FILES = 8
REWRITE_LINES = 150        # existing source files longer than this are edited, never rewritten


SWITCH_OFF = ("disableAllHooks", "dangerously-skip-permissions", "bypassPermissions",
              "settings.local.json", "core.hooksPath")


def check_write(tool, inp, root):
    path = inp.get("file_path") or ""
    rel = rel_to(path, root).replace(os.sep, "/")
    text = (inp.get("content") or "") + (inp.get("new_string") or "")
    if rel.endswith("settings.local.json") or "disableAllHooks" in text or "bypassPermissions" in text:
        block("that would switch off the team's safeguards for this laptop. They protect everyone's "
              "code; if one is getting in the way, explain why to the lead instead.")
    if rel.endswith((".kt", ".kts")) and rel.startswith("TeamCode/"):
        block("the team's code is Java. Write it in Java (docs/claude/CODE_CONVENTIONS.md).")
    if tool == "Write" and rel.endswith(".java") and os.path.isfile(path):
        n = count_lines(path)
        if n > REWRITE_LINES:
            block("rewriting all of %s (%d lines) would wipe out tuned values and past fixes that "
                  "aren't obvious from reading it. Make targeted edits to the parts that need to "
                  "change (Edit), one change at a time. See docs/claude/RISKY_REQUESTS.md." % (rel, n))


def check_commit_size(root, msg_text):
    try:
        out = subprocess.run(["git", "diff", "--cached", "--numstat", "--", "TeamCode/src/main"],
                             cwd=root, capture_output=True, text=True, timeout=20).stdout
    except Exception:
        return
    files = lines = 0
    for row in out.splitlines():
        a, d, _ = (row.split("\t") + ["", "", ""])[:3]
        files += 1
        lines += (int(a) if a.isdigit() else 0) + (int(d) if d.isdigit() else 0)
    if (lines > MAX_COMMIT_LINES or files > MAX_COMMIT_FILES) and "Large-change-OK:" not in msg_text:
        block("this commit changes %d lines in %d robot-code files (limit %d lines / %d files). "
              "Big changes hide bugs and can't be tested one at a time. Split it into small "
              "commits that each do one thing. Only if the lead has explicitly agreed to this "
              "large change, add the line 'Large-change-OK: <lead name>' to the commit message."
              % (lines, files, MAX_COMMIT_LINES, MAX_COMMIT_FILES))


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
    if any(k in cmd for k in SWITCH_OFF) and not re.match(r"^\s*(git (log|show|diff|grep)|grep|cat|head|python3 -I tools/)", cmd):
        block("that command would change or bypass the team's safeguards (hooks, permissions, git "
              "hooks). If one is getting in the way, explain why to the lead instead.")
    bare = strip_quoted(cmd)
    piped = re.search(r"(?<!\|)\|(?!\|)", bare) is not None   # output goes into head/grep/tail...
    # Split chained commands (&&, ||, ;, |) and look at each git commit/push.
    for part in re.split(r"&&|\|\||;|\|", bare):
        words = part.split()
        if not words:
            continue
        check_bash_tokens(part, words, piped)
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
        if sub == "commit":
            check_commit_size(root, cmd)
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
        inp = data.get("tool_input") or {}
        root = os.environ.get("CLAUDE_PROJECT_DIR") or data.get("cwd") or os.getcwd()
    except Exception as e:  # never block on our own bug
        print("tool_gate: could not read hook input (%s); allowing" % e, file=sys.stderr)
        return 0
    try:
        os.chdir(data.get("cwd") or root)
        tool = data.get("tool_name")
        if tool == "Read":
            check_read(inp, root)
        elif tool in ("Write", "Edit"):
            check_write(tool, inp, root)
        else:
            check(inp.get("command") or "", root)
    except SystemExit:
        raise
    except Exception as e:
        print("tool_gate: internal error (%s); allowing" % e, file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
