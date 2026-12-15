# Lessons — mistakes turn into checks, not reminders

A lesson that lives only in someone's head or a chat gets repeated. Write it down here, and
when it's worth it, turn it into something that catches the mistake automatically.

## Strongest form first

When a lesson needs action, use the strongest form that fits:

1. **Automatic check**: `tools/ci/check_conventions.py`, `tools/ci/check_docs.py`, the deploy
   tool's guard, or the commit gate. It runs every time and nobody has to remember it.
2. **Unit test** in `TeamCode/src/test/`, for math, tables and limits.
3. **Convention or guardrail rule** in `docs/claude/`, for judgement calls a script can't make.
4. **Runbook step** (TESTING, DEPLOY, RELEASE checklists), for physical or one-off procedures.

Rules for promoting:
- A lesson seen **twice** gets promoted. Claude proposes it; checks, tests and rule files are
  protected, so the lead approves (normal pull request).
- A new check must catch the real mistake. Show it failing on a deliberate bad example first,
  then passing on the fix (see CODE_CONVENTIONS.md, machine-checked section).
- Never "fix" a lesson by weakening an existing check.

## When to add a line

Claude adds a line (in the same branch as the work) when:
- a robot test found a bug the code review missed,
- the build, a check, or a deploy failed for a reason that could happen again,
- a guardrail almost got bypassed, or the programmer was confused by a process,
- the programmer gives the same correction twice.

## Log

| Date | What happened | Lesson | Promoted to |
|---|---|---|---|
| 2026-12-15 | Deploy refused: Python `__pycache__` counted as uncommitted work | Generated files must be git-ignored | `.gitignore` (automatic) |
| 2026-12-15 | macOS wouldn't join saved Wi-Fi from a script; laptop stuck off the internet | Read passwords before leaving home Wi-Fi; always have a fallback back to home | Deploy tool (automatic) |
| 2026-12-15 | First deploy came from a folder that wasn't the git repo | Only deploy committed, pushed code from the repo | Deploy tool guard (automatic) |
| 2026-12-15 | Convention checker missed OpModes with `(` in their name | Each new check must be tested on a deliberate bad example | Rule in this file + CODE_CONVENTIONS |
