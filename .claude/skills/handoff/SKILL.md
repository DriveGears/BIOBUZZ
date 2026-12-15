---
name: handoff
description: Write the BIOBUZZ handoff note so the next chat or teammate can continue without re-explaining. Use when someone says "I'm done", "stopping for today", "gotta go", "hand it off", "save where we are", or at the end of any session that changed code or tested on the robot.
---

# Write a handoff note

Format and rules: `docs/claude/HANDOFF.md`.

1. Make sure you're on the programmer's own branch (not master).
2. Collect the facts. Don't rely on memory of the chat alone:
   - `git log --oneline origin/master..HEAD` and `git status` (anything uncommitted?);
   - the newest `tools/TUNING_REPORT_*.md` section from today;
   - `python3 tools/deploy/auto_deploy.py status` if the robot is on (otherwise the last line of
     `logs/deploy_history.jsonl`);
   - ask the programmer two things: "Anything you noticed that isn't written down yet?" and
     "Did you change anything on the robot or in FTC Dashboard that isn't in the code?"
3. Write `docs/handoff/<branch with / → ->.md` from the template (overwrite the old one). Mark
   every change as either robot-tested (log name + number) or "builds only".
   The "Next step" must be specific enough to start without asking anyone.
4. If anything went wrong this session that could happen again, add a line to `docs/claude/LESSONS.md`.
5. Commit the note with any finished work (`handoff: <branch> (<one-line state>)`) and push to
   their branch. Uncommitted half-done code: ask whether to commit it as work in progress or
   revert it. Never leave it uncommitted on a shared laptop.
6. Tell them: "Saved. Next time, anyone can open Claude Code here and say *continue <branch>*."
