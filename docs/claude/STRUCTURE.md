# Folder structure: factory files and team files

This repo is the first copy of the **FTC Software Factory**: the same rules, checks and tools,
reused by every Wiz Robotics FTC team. Every file is one of two kinds, listed in
[`tools/factory/factory_files.json`](../../tools/factory/factory_files.json):

- **Factory-owned**: identical for every team. Changed only in the template repo, then synced
  into each team repo by pull request (`tools/factory/sync.py`). Never edit them per team; if a
  team needs a change, propose it for the template.
- **Team-owned**: this robot and this team only. A sync never touches them.

A file is never both. When one would be (a checker that also holds this robot's values), split it:
the factory file holds the logic, a team file holds the values (`protected_values.json`,
`conventions_baseline.json`, `deploy_config.json`).

## Layout

```
CLAUDE.md                         F  the AI's main rules (short; links into docs/claude/)
.claude/  settings.json, skills/  F
.github/  workflows/, templates   F   (CODEOWNERS: T, names this team's lead)
docs/
  claude/                         F  how we work: GUARDRAILS, GIT_WORKFLOW, TESTING, TELEMETRY,
                                     RULES (registry), ARCHITECTURE, VERIFICATION, LOG_SCHEMA, …
  claude/ROBOT.md, LESSONS.md     T  this robot; this team's lessons (good ones go to the template)
  decisions/                      T  this team's ADRs
  handoff/                        T  per-branch notes
TeamCode/src/main/java/.../teamcode/
  hardware/                       T  system layer: Hardware, Specifications, OdometryConfig,
                                     later Localization, Indicators (ARCHITECTURE.md)
  subsystems/                     T  one class per mechanism, plus pure-logic helpers
  subsystems/FlightRecorder.java  F  logging (LOG_SCHEMA.md)
  subsystems/Column.java          F  log column declarations
  commands/                       T  sequences across subsystems (when needed)
  opmodes/competitionTeleOp/      T
  opmodes/competitionAutoOp/<Routine>/   T
  opmodes/testing/                T  one test OpMode per mechanism
  PedroPathing/                   T
TeamCode/src/test/                T  unit tests
tools/
  ci/  lint/  verify/  logs/  claude/  deploy/  factory/  githooks/   F  (the scripts)
  ci/protected_values.json, ci/conventions_baseline.json            T  (this robot's values)
  deploy/deploy_config.json                                         T
  verify/acceptance/              T  this robot's pass/fail criteria (VERIFICATION.md)
  TUNING_REPORT_*.md, analyze_*.py   T
proofs/                           T  committed proof records (small JSON), never raw logs
logs/                             T  git-ignored; pulled from the Control Hub
```

F = factory-owned, T = team-owned.

## Starting a new team

1. On GitHub: template repo → **Use this template** → `ftc-<team#>`.
2. Edit only team files: `deploy_config.json` (team number, Wi-Fi, lead), `CODEOWNERS`,
   `ROBOT.md`, `protected_values.json` (empty `values` until the robot's limits exist).
3. Turn on branch protection for the main branch (GIT_WORKFLOW.md) before the first student works.

## Taking factory updates

`python3 -I tools/factory/sync.py <path to a checkout of the template>` lists what would change
(dry run). With `--apply` it copies only factory-owned files onto the current branch. Then run
all checks, open a pull request, and the lead reviews it like any other protected change.
