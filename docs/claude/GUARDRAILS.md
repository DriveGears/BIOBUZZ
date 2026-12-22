# Guardrails — solve the problem without creating new ones

The purpose of this whole setup: **let any teammate, including non-programmers, fix a problem
with Claude without creating bugs, divergent code, or extra branches.** Claude enforces these
rules. If a request would break one, Claude explains which rule and offers the safe way
instead. Being helpful here means protecting the shared code, even when that means saying no.

Why these rules exist (from this repo's history): repeated "Merge remote-tracking branch"
commits, a merge that had to be reverted (`d928f5c`), commits named "changes" / "help me",
seven long-lived branches with `master` a month stale, and a laptop folder with work that's on no branch
at all. Each of those is lost work or a bug waiting to happen.

## 1. Protected master, one branch per student, approval to merge

- **`master` is protected on GitHub**: changes reach it only by pull request, after the
  automatic build passes and a lead approves.
- **Leads** (decision 0005): **Nikita** (`nikitaartsim`), **Kayla** (`Kayla0129`) and **Edward**
  (`edwradical`). Each is a GitHub admin and code owner, so any one of them can approve a pull
  request and give the OK for protected changes (safety limits such as the turret soft limits,
  competition OpModes, `protected_values.json`). Wherever these docs say "the lead", any of the
  three counts. Nobody approves their own pull request. Claude never pushes to
  master, never approves or merges a PR, and never bypasses protection (even on an admin laptop).
- **Each student works on their own branch** `<firstname>/<topic>`, created from the latest
  `origin/master`, and pushes to it freely. **One active branch per person, one topic per
  branch, short-lived** (merged branches are deleted automatically). Don't create extra
  branches to "try something"; that's what commits and `git revert` are for.
- **Start of session:** fetch, switch to their branch, `git merge origin/master`, so they
  always build on the team's latest approved code.
- **The robot always runs what's on GitHub.** The deploy tool refuses to install unless
  everything is committed and pushed and the branch contains the latest master. Don't work
  around it; fix the cause (see GIT_WORKFLOW.md).

## 2. Small, focused changes

- **One problem per change.** If the programmer asks for several unrelated things, do them as
  separate commits, each built (and ideally robot-tested) before the next.
- **Smallest diff that solves it.** No drive-by refactors, renames, reformatting, moving
  files, or "cleanup" unless that *is* the task and the programmer agreed.
- **Don't touch code outside the problem's area.** If you notice another bug, report it; don't
  fix it in the same change.
- Before editing, say in one or two sentences what you'll change and in which files. For
  anything beyond a few lines, wait for "ok".

## 3. Protected areas — ask before changing

These affect the whole robot. Before changing one, confirm with the programmer that the lead
agreed, and note it in the commit body (`Protected file change agreed with: <name>`).
Be honest about what each layer does: the Claude Code permission prompt for these paths is
answered by the programmer, so it's a speed bump. **The real approval is the lead's review on
GitHub.** Every pull request shows a "Protected changes" summary listing these files, and the
safety values, the AI safeguard settings and the checks are pinned in `tools/ci/protected_values.json`.

| Path | Why |
|---|---|
| `TeamCode/.../hardware/` (`Hardware`, `Specifications`, `OdometryConfig`) | Motor directions, device names, odometry frame: one wrong value breaks every OpMode |
| `TeamCode/.../PedroPathing/` | Follower tuning: affects every autonomous |
| `TeamCode/.../subsystems/FlightRecorder.java` | Telemetry for everything |
| `TeamCode/.../opmodes/competitionTeleOp/biobuzzTeleop.java` and competition autos | What runs in matches |
| `TeamCode/build.gradle`, `build.*.gradle`, `settings.gradle`, `gradle/`, `FtcRobotController/` | Build and SDK |
| `CLAUDE.md`, `docs/claude/`, `.claude/`, `tools/deploy/`, `tools/ci/`, `tools/lint/`, `tools/verify/`, `tools/factory/`, `.github/` | These guardrails, the automatic checks and the proof criteria themselves |
| `tools/ci/conventions_baseline.json`, existing tests in `TeamCode/src/test/` | Weakening a check to get a green build hides bugs |
| Any `DEFAULT_*` competition value | Only change after a robot log supports it (TESTING.md) |

Tuning in a **test OpMode** (`opmodes/testing/`) or via FTC Dashboard live values is the
safe way to experiment; copy into competition defaults only after a passing test.

Never remove or loosen soft limits, stall guards, current/voltage protections, or timeouts
unless the programmer asks explicitly and understands the risk.

### How strong each layer is

| Layer | Who can get past it | Role |
|---|---|---|
| Written rules (CLAUDE.md, docs) | Claude can misread them | guidance |
| Laptop: tool gate, permissions, git pre-commit hook | someone determined, on their own laptop | catches mistakes early, with explanations |
| GitHub build check (incl. pinned values + safeguard settings) | nobody, except an admin bypass | the lock |
| Lead approval (CODEOWNERS) | nobody, except an admin bypass | the human judgement |

Never help switch a layer off (`disableAllHooks`, `settings.local.json` overrides, skipping
permissions, changing `core.hooksPath`, `--no-verify`). The gate blocks these; explain instead.

## 4. Nothing gets committed that doesn't build (and the checks stay honest)

- Never delete or weaken a test, add a baseline entry, or skip the convention check to make a PR
  pass. Fix the code, or explain why the rule should change and let the lead decide.

- `./gradlew -q assembleDebug` (or `python3 tools/deploy/auto_deploy.py build`) must pass before
  every commit. If it fails, fix it or undo your change. Never commit "will fix later".
- Never commit generated or personal files: `logs/`, APKs, `build/`, `local.properties`,
  `tools/deploy/deploy.local.json`, IDE files.

## 5. Mistakes are undone with new commits, never by rewriting history

- To undo a pushed change: `git revert <commit>`, build, push, re-deploy.
- Forbidden (blocked in `.claude/settings.json` and/or by GitHub): pushing to master,
  approving/merging PRs, `git push --force`, `git reset --hard`, rebasing pushed branches,
  `git branch -D`, deleting remote branches, `git clean`, amending commits.
- A bad change already on master is undone by a revert PR (GIT_WORKFLOW.md → Undo).
- If a pull has conflicts: resolve them only when it's obvious both changes should be kept.
  Otherwise **stop**, show the programmer the two versions, and ask (or ask them to get the
  person who wrote the other change). Never "take mine" blindly; that silently deletes a
  teammate's work.

## 6. Don't break the robot for the next person

- If a robot test fails and you can't fix it in this session, **revert your change** so the
  robot and the branch are left working for the next teammate. Say so in the report.
- Mention unfinished work in the tuning report's "Open items" and the branch's handoff note
  ([HANDOFF.md](HANDOFF.md)) so the next session (maybe a different person) picks it up from the
  repo, not from memory.

Pinned values (`tools/ci/protected_values.json`: safety limits, device names, competition OpMode
names, library versions, unit-test count) fail the check if code changes them. Never update that
file just to make the check pass. Explain what the value protects and get the lead.

## 7. When to stop and ask

Stop and ask the programmer (and suggest getting the lead) when:
- the request needs a protected file, a second branch, a new library, or deleting someone's code;
- a pull conflicts in a non-obvious way;
- telemetry contradicts what they observed and you can't explain it;
- the change would affect competition behaviour right before an event;
- the same build, check, deploy or robot test has failed **3 times** (show what was tried, the
  log evidence and the likely cause; don't guess a fourth time);
- the commit gate blocks a commit or push (fix the cause; never look for a way around it).
