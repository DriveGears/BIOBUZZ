---
name: robot-test
description: Plan, run, and evaluate a BIOBUZZ robot test or tuning step (shooter RPM/PIDF, turret aim, odometry, autonomous paths, teleop behaviour) with telemetry and programmer feedback. Use when someone wants to tune, test, fix robot behaviour, or asks "why did the robot do X".
---

# Robot test cycle

Read `docs/claude/TESTING.md`, `docs/claude/TELEMETRY.md`, `docs/claude/FEEDBACK.md`, and the newest
`tools/TUNING_REPORT_*.md` (current settings + open items) first.

1. **Understand**: ask what they saw. If there's a recent run, get logs first
   (`python3 tools/deploy/auto_deploy.py logs`) and look at the numbers before proposing anything.
2. **Propose ONE change** with the old value, the new value, the reason (from the log), and how to roll back.
   Prefer test OpModes / Dashboard values over competition defaults. Protected files → GUARDRAILS.md §3.
3. Make sure the change is visible in telemetry (new `logTo` columns / `configSnapshot` keys / version bump).
4. Build, then upload (`upload` skill), then give the test card.
5. After the run: ask the FEEDBACK.md questions, pull logs, analyze, compare observation vs. numbers.
6. Decide keep / adjust one step / revert (`git revert`), and record the section in
   `tools/TUNING_REPORT_<today>.md` with numbers and the programmer's name.
7. Never call something fixed or tuned without a robot log that shows it.
