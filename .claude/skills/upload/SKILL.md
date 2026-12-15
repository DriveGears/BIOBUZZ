---
name: upload
description: Upload/deploy the current code to the BIOBUZZ robot (Control Hub 20261-RC) wirelessly. Use whenever someone says "upload it", "deploy", "put it on the robot", "send it to the robot", or "push it to the robot".
---

# Upload to the robot

Follow `docs/claude/DEPLOY.md`. In short:

1. One line: what changed and what will move. If motion changed: "Keep hands clear; be ready to press STOP."
   Warn that the laptop will be offline for ~1–3 minutes.
2. `python3 tools/deploy/auto_deploy.py build`. If it fails, fix or undo; stop here.
3. Make sure you're on the student's own branch `<name>/<topic>` (never master). Commit only this task's
   files (`docs/claude/GIT_WORKFLOW.md` message format, `Test: not yet tested`, `Programmer: <name>`).
   If there's nothing new to commit, skip.
4. `git fetch origin && git merge origin/master` (conflicts → GIT_WORKFLOW.md; never take one side blindly),
   rebuild if anything came in, then `git push` (first time `git push -u origin <branch>`).
5. `python3 tools/deploy/auto_deploy.py deploy` (allow up to 10 minutes). If it refuses, fix the cause it
   names. Never bypass its checks. Use `--offline` only when GitHub is unreachable and the programmer agrees.
6. Report: success/failure, commit installed, seconds offline, new log files saved.
7. Give the test card from `docs/claude/FEEDBACK.md` and wait for their feedback.
