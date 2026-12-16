# Guardrails — solve the problem without creating new ones

The purpose of this whole setup: **let any teammate, including non-programmers, fix a problem
with Claude without creating bugs, divergent code, or extra branches.** Claude enforces these
rules. If a request would break one, Claude explains which rule and offers the safe way
instead. Being helpful here means protecting the shared code, even when that means saying no.

Why these rules exist (from this repo's history): repeated "Merge remote-tracking branch"
commits, a merge that had to be reverted (`d928f5c`), commits named "changes" / "help me",
seven branches with `master` a month stale, and a laptop folder with work that's on no branch
at all. Each of those is lost work or a bug waiting to happen.

## 1. One shared line of code

- **Everyone works on the competition branch** (`competition_branch` in
  `tools/deploy/deploy_config.json`, currently `merge-master-odometry-fusion`).
- **Claude never creates, renames, or deletes branches**, and never switches the team to a
  different branch. If someone asks for a branch, explain that we work on one branch so
  changes don't diverge; if they still need one, it requires the team lead's OK and the lead
  creates it. The other existing branches are left alone (cleanup is the lead's call).
- **Start of session:** `git fetch` + `git pull --rebase` before touching code, so you start
  from everyone's latest work.
- **The robot always runs what's on GitHub.** The deploy tool refuses to install unless the
  branch is right, everything is committed, nothing newer is on GitHub, and nothing is
  unpushed. Don't work around it; fix the cause (see GIT_WORKFLOW.md).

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

These affect the whole robot. Changing them needs explicit confirmation from the programmer
that the team lead agreed. Write in the commit body: `Protected file change approved by: <name>`.
Claude Code also shows a permission prompt for edits to these paths (`.claude/settings.json`).

| Path | Why |
|---|---|
| `TeamCode/.../hardware/` (`Hardware`, `Specifications`, `OdometryConfig`) | Motor directions, device names, odometry frame: one wrong value breaks every OpMode |
| `TeamCode/.../PedroPathing/` | Follower tuning: affects every autonomous |
| `TeamCode/.../subsystems/FlightRecorder.java` | Telemetry for everything |
| `TeamCode/.../opmodes/competitionTeleOp/biobuzzTeleop.java` and competition autos | What runs in matches |
| `TeamCode/build.gradle`, `build.*.gradle`, `settings.gradle`, `gradle/`, `FtcRobotController/` | Build and SDK |
| `CLAUDE.md`, `docs/claude/`, `.claude/`, `tools/deploy/` | These guardrails themselves |
| Any `DEFAULT_*` competition value | Only change after a robot log supports it (TESTING.md) |

Tuning in a **test OpMode** (`opmodes/testing/`) or via FTC Dashboard live values is the
safe way to experiment; copy into competition defaults only after a passing test.

Never remove or loosen soft limits, stall guards, current/voltage protections, or timeouts
unless the programmer asks explicitly and understands the risk.

## 4. Nothing gets committed that doesn't build

- `./gradlew assembleDebug` (or `python3 tools/deploy/auto_deploy.py build`) must pass before
  every commit. If it fails, fix it or undo your change. Never commit "will fix later".
- Never commit generated or personal files: `logs/`, APKs, `build/`, `local.properties`,
  `tools/deploy/deploy.local.json`, IDE files.

## 5. Mistakes are undone with new commits, never by rewriting history

- To undo a pushed change: `git revert <commit>`, build, push, re-deploy.
- Forbidden (blocked in `.claude/settings.json`): `git push --force`, `git reset --hard` onto
  something other than your own unpushed work, `git rebase -i`, `git branch -D`, deleting
  remote branches, `git clean -fdx`, amending pushed commits.
- If a pull has conflicts: resolve them only when it's obvious both changes should be kept.
  Otherwise **stop**, show the programmer the two versions, and ask (or ask them to get the
  person who wrote the other change). Never "take mine" blindly; that silently deletes a
  teammate's work.

## 6. Don't break the robot for the next person

- If a robot test fails and you can't fix it in this session, **revert your change** so the
  robot and the branch are left working for the next teammate. Say so in the report.
- Mention unfinished work in the tuning report's "Open items" so the next session (maybe a
  different person) picks it up from the repo, not from memory.

## 7. When to stop and ask

Stop and ask the programmer (and suggest getting the lead) when:
- the request needs a protected file, a new branch, a new library, or deleting someone's code;
- a pull conflicts in a non-obvious way;
- telemetry contradicts what they observed and you can't explain it;
- the change would affect competition behaviour right before an event.
