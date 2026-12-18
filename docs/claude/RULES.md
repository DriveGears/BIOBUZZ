# Rule registry: every rule has an ID, a state, and what enforces it

Rules move one way: **candidate → rule → (verified) → lint**. A rule that a script can enforce
should end up as lint, because lint costs no tokens until it fails, while a written rule costs
tokens every time its file is read. Judgment calls stay written rules forever.

| State | Lives in | Enforced by | Token cost |
|---|---|---|---|
| Candidate | [LESSONS.md](LESSONS.md) log line | nobody yet | none (not read every session) |
| Rule | the doc named in the table below | Claude + the lead's review | every read of that doc |
| Verifying | `tools/lint/rules/R###_*.py`, STATE `verifying` | reported, doesn't fail builds | none |
| Lint | same file, STATE `lint` | commit gate, pre-commit hook, GitHub | only when it fails |

## The verification gate (rule → lint)

All five, shown in the promotion pull request; the lead approves:

1. **Real.** Seen twice in LESSONS.md, or decided in an ADR (`docs/decisions/`).
2. **Detectable.** A script can find it: a text pattern, a file location, a pinned value, a
   missing method. If it needs judgment, it stays a rule.
3. **Fails on bad.** `tools/lint/fixtures/<ID>/bad/` is flagged.
4. **Passes on good.** `tools/lint/fixtures/<ID>/good/` is not flagged.
   Steps 3-4 run with `python3 -I tools/lint/test_rules.py` (GitHub runs it on every push).
5. **No false alarms on the real code.** `python3 -I tools/ci/check_conventions.py --verifying`:
   every hit is a real violation. Fix it, or the lead adds it to the baseline in the same PR
   (`--update-baseline`). Then change STATE to `lint`.

After promotion, shrink the rule's paragraph in its doc to one line pointing here. A lint rule is
never loosened to make code pass; if it's wrong, set it back to `verifying` and say why in the PR.

## Adding a rule

1. Pick the next free ID. IDs are never reused, even after a rule is retired.
2. Copy the closest `tools/lint/rules/R###_*.py`; set ID, SLUG, TITLE, STATE `verifying`, and put
   `[R-###]` at the end of every message.
3. Write `fixtures/<ID>/bad/` (include the exact mistake that happened) and `good/`.
4. Add a row below. Run `test_rules.py`, then `check_conventions.py --verifying`.

## Registry

Lint and verifying rules (one file each in `tools/lint/rules/`):

| ID | Rule | State | Details |
|---|---|---|---|
| R-001 | Every enabled OpMode records with FlightRecorder | lint | [TELEMETRY.md](TELEMETRY.md), ADR 0002 |
| R-002 | OpMode group matches its folder | lint | [CODE_CONVENTIONS.md](CODE_CONVENTIONS.md) |
| R-003 | hardwareMap is read only in `hardware/` | lint | [ARCHITECTURE.md](ARCHITECTURE.md) |
| R-004 | Device names only as `Specifications` constants | lint | CODE_CONVENTIONS.md |
| R-005 | No `while (true)` / `for (;;)` | lint | CODE_CONVENTIONS.md |
| R-006 | No extra threads | lint | CODE_CONVENTIONS.md |
| R-007 | No empty catch blocks | lint | TELEMETRY.md |
| R-008 | No `sleep()` in subsystems, hardware, competition TeleOp | lint | CODE_CONVENTIONS.md |
| R-009 | Subsystems have `logTo()` and `configSnapshot()` | lint | TELEMETRY.md |
| R-010 | No Kotlin files in TeamCode | lint | CODE_CONVENTIONS.md |
| R-011 | No logs, APKs or local settings in git | lint | GUARDRAILS.md |
| R-020 | A subsystem never uses another subsystem | verifying | ARCHITECTURE.md |
| R-021 | Each actuator is commanded by one subsystem | verifying | ARCHITECTURE.md |
| R-022 | Log columns are `Column` constants, not string keys | verifying | [LOG_SCHEMA.md](LOG_SCHEMA.md) |

Checks outside the engine (in `tools/ci/check_conventions.py` and `check_docs.py`, never baselined):

| ID | Rule | State | Details |
|---|---|---|---|
| R-030 | Pinned safety values, device names, competition OpMode names, libraries | lint | `tools/ci/protected_values.json` |
| R-031 | AI safeguard settings (hooks, deny/ask rules) can't be removed | lint | same file, `claude_safeguards` |
| R-032 | Unit tests can't be deleted or `@Ignore`d | lint | same file, `min_unit_tests` |
| R-033 | Doc links resolve, skills exist, rule files stay within size budgets | lint | `tools/ci/check_docs.py` |

Written rules (judgment; Claude and the reviewer enforce them):

| ID | Rule | State | Details |
|---|---|---|---|
| R-101 | One change at a time, with the old value recorded | rule | [TESTING.md](TESTING.md) |
| R-102 | Smallest diff that solves it; no drive-by refactors | rule | [GUARDRAILS.md](GUARDRAILS.md) |
| R-103 | A behaviour claim needs a proof, not "it builds" | rule | [VERIFICATION.md](VERIFICATION.md) |
| R-104 | Something two subsystems need goes to the system layer | rule | ARCHITECTURE.md (R-020/R-021 catch part of it) |
| R-105 | Events use a level (`INFO`/`WARN`/`FAULT`) and a standard tag | rule | LOG_SCHEMA.md |
| R-106 | Acceptance criteria are written before the robot test | rule | VERIFICATION.md |
| R-107 | Comments explain why, not what | rule | CODE_CONVENTIONS.md |
| R-108 | Three failures of the same thing: stop and ask | rule | [CLAUDE.md](../../CLAUDE.md) |
