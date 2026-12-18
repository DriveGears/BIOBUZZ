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
- A new check must catch the real mistake: it goes through the gate in [RULES.md](RULES.md),
  with the real mistake as its `bad` fixture.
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
| 2026-12-15 | Session start read a 4,284-line tuning report, mostly a pasted copy of the source code | Reports reference commits and log files, never paste them; sessions read only the top | Docs-check budget + tool gate (automatic) |
| 2026-12-15 | `git branch -d` always refuses after a squash merge, and `-D` is blocked | Clean up with a script that checks the merged PR | `tools/claude/cleanup_merged.py` |
| 2026-12-15 | Process review: all merged PRs so far used the admin bypass with no second review | The human layer only works if it's used; bypass rules written down | MAINTENANCE.md policy; second reviewer = lead decision |
| 2026-12-15 | Process review: protected-path lists in GUARDRAILS, settings.json and CODEOWNERS had drifted apart | Pin the lists the checks rely on | `protected_values.json` → `claude_safeguards` (automatic) |
| 2026-12-15 | Process review: the hooks could be switched off locally, and non-Claude commits skipped the checks | Every layer needs a backstop at the next layer | gate blocks switch-offs; git pre-commit hook; CI verifies the settings (automatic) |
| 2026-12-15 | New checks: first draft of the competition OpMode list included 4 commented-out autos | Generate pinned lists from the same parser the check uses, and run the check right away | Rule in this file |
| 2026-12-15 | Convention checker missed OpModes with `(` in their name | Each new check must be tested on a deliberate bad example | Rule in this file + CODE_CONVENTIONS |
| 2026-12-16 | Review: rules had no IDs, linted rules were still read as prose, bad examples weren't kept | Every rule gets an ID and state; fixtures live beside each rule | RULES.md + `tools/lint/test_rules.py` (automatic) |
| 2026-12-16 | Review: robot tests had no pass/fail written beforehand | Criteria before the test; proofs saved | VERIFICATION.md + `tools/verify/proof.py` |
| 2026-12-17 | Limelight settings changed in the web UI were lost when the robot lost power soon after; a 3D run then logged all-zero poses | After changing Limelight settings, reload the page to confirm, and re-check after any power cycle before trusting a run | Rule in this file; handoff "Robot state" lists the settings |
| 2026-12-17 | Competition TeleOp (protected) was edited for display only without asking first; fused aiming was shipped default-on before a clean robot test and showed jumps | Ask before any protected file, even display-only; new steering behaviour starts default-off (shadow mode) until a robot log shows it works | Rule in this file; flagged in PR #8 |
| 2026-12-17 | Turret encoder keeps its count across OpModes; a wrong zero silently rotated every camera direction in vision localization | Check `tur_ticks` at INIT before trusting anything that uses the absolute turret angle | Handoff next step 3 (guard) |
