# Maintenance (lead tasks Claude can help with)

## FTC SDK update (each season / new SDK release)
1. Branch `<name>/sdk-<version>` from master. Protected-file change: lead approval needed.
2. Follow FIRST's upgrade notes. Usually: replace `FtcRobotController/`, update versions in
   `build.dependencies.gradle` (`org.firstinspires.ftc:*`), `build.gradle` (Android Gradle plugin),
   `gradle/wrapper/gradle-wrapper.properties`. Don't touch `TeamCode/` beyond what the SDK requires.
3. `./gradlew -q :TeamCode:testDebugUnitTest assembleDebug` and `python3 -I tools/ci/check_conventions.py`.
4. Robot test: every competition OpMode INITs and runs; Limelight pipeline, Pinpoint and Dashboard work.
   Update the Driver Station app and the Control Hub OS/firmware to versions that match the SDK.
5. PR with the test logs. Tag a new release after merge if an event is coming.

## Keeping the claude.ai Project in sync
The repo is the master copy of the rules. When anything in `CLAUDE.md` or `docs/claude/` changes
on master, re-upload those files to the claude.ai Project knowledge (and re-paste
`docs/claude/claude-ai-project/PROJECT_INSTRUCTIONS.md` if it changed). PRs that touch them
have a checklist item reminding the lead.

## Admin bypass ("Merge without waiting for requirements")
Admins (nikitaartsim, Kayla0129, edwradical) can merge without approval, and that also skips the build
check. Use it only when the build check has passed and no second reviewer is available, and
never for competition code without an `OK` evidence line. GitHub records who bypassed.

## Exports (claude.ai Project files, review bundle)
After rule changes merge, run `bash tools/claude/export_for_review.sh` (default output: Desktop).

## Weekly
- Once the shared account exists: check its usage page. If a week runs high, look at which
  sessions caused it and add a lesson (LESSONS.md) or a gate rule.
- Read the "Stale branches report" issue (updated every Monday by GitHub Actions); finish,
  merge or delete branches with their owners.
- Read `docs/claude/LESSONS.md`: promote any lesson seen twice to a check, test or rule
  (strongest form first).
- Look for handoff notes in `docs/handoff/` on branches nobody has touched in a week.
- Skim master's history (`git log --oneline origin/master -20`) and open issues.
- Fix one grandfathered convention warning (`python3 -I tools/ci/check_conventions.py`), then
  remove it from `tools/ci/conventions_baseline.json` in the same PR. Never add entries by hand;
  `--update-baseline` is a lead decision.

## Repo settings that must stay on (GitHub → Settings)
- Branch protection on `master`: PR required, 1 approval, code owner review, dismiss stale
  approvals, required check `build` (strict), no force pushes, no deletion.
- Merge: squash only; automatically delete head branches.
- `.github/CODEOWNERS` names the approver(s).
