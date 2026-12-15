---
name: status
description: Show where BIOBUZZ work stands and what to say next. Use when someone asks "where are we?", "status", "what's next?", "what can I do?", "help", "what do I say?", or seems lost about the process.
---

# Status and next step

Gather these (read-only), then answer in under 15 lines:

1. **Branch:** `git status -sb` (branch, uncommitted files, ahead/behind) and
   `git log --oneline origin/master..HEAD`.
2. **Handoff note:** `docs/handoff/<branch with / → ->.md`, if it exists. Give its "Next step".
3. **Approval:** `gh pr view --json number,state,reviewDecision,statusCheckRollup,url` (if a PR exists).
   Report: waiting for the lead / build check failing (and why) / changes requested / merged.
4. **Robot:** last line of `logs/deploy_history.jsonl`. Run `python3 tools/deploy/auto_deploy.py status`
   only if they say the robot is on.
5. **Tuning:** "Open items" from the newest `tools/TUNING_REPORT_*.md`.
6. **Issues:** `gh issue list --limit 5`.

Then give **one recommended next step**, plus this menu of things they can say:

| Say | What happens |
|---|---|
| "upload it" | builds, checks, installs on the robot over Wi-Fi, comes back to home Wi-Fi |
| "get the logs" / "how did that go?" | pulls robot logs and explains the numbers |
| "test <thing>" | a step-by-step test plan with what to watch |
| "save my work" | commits and pushes to your branch |
| "it's ready" | opens a pull request for the lead to approve |
| "undo that" | safely reverses a change |
| "there's a bug: …" | files a GitHub issue with the log attached |
| "I'm done for today" | writes a handoff note so the next person can continue |
| "what does <word> mean?" | explains it (docs/claude/GLOSSARY.md) |
