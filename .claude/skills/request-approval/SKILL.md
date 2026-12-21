---
name: request-approval
description: Open a pull request to get a BIOBUZZ change approved into the protected master branch. Use when someone says "it's ready", "merge it", "put it in master", "make it official", "submit it", or "send it to the lead".
---

# Request approval into master

master is protected: only a pull request approved by the lead (`approver` in
`tools/deploy/deploy_config.json`, currently nikitaartsim) with a passing `build` check can merge.
You never approve, merge, or push to master yourself.

1. Check readiness. Competition code (TeleOp/autos/subsystem defaults) needs robot-test evidence:
   a log in `logs/hub/` and the numbers. Verify it: `python3 -I tools/log_summary.py --evidence <run>`
   must print `OK` (the log was made by a clean commit on this branch). A `NO` run is not evidence:
   upload the committed code and retest. Paste the `OK` lines into the PR. If it hasn't been tested, say so and plan the test (`robot-test`) first.
   Docs/tools/test-OpMode-only changes may go without a robot test (say so in the PR).
2. `git status` clean; `git fetch origin && git merge origin/master`; `python3 -I tools/ci/check_conventions.py`;
   `./gradlew -q :TeamCode:testDebugUnitTest assembleDebug` (all must pass; fix on the branch, never weaken a check); `git push`.
3. If `docs/handoff/<branch>.md` exists, move its open questions and next steps into the PR description
   (or a GitHub issue), then `git rm` the note and commit it. A merged branch needs no handoff.
   Open the PR with the template filled in from the session (what, why, telemetry evidence with log names and
   key numbers, protected files touched, rollback, programmer, `Fixes #<n>` if it closes an issue):
   `gh pr create --base master --head <branch> --title "<area>: <what changed>" --body-file <temp file>`
   If one already exists for the branch (`gh pr view`), update its description instead of opening another.
4. Give the programmer the PR link and say: "It's waiting for approval from the lead. You can keep testing
   on this branch; new pushes update the PR."
5. Check status when asked: `gh pr view --json state,reviewDecision,statusCheckRollup`. If the build check
   fails, fix it on the branch and push. If the lead requests changes, make them on the branch.
6. After it's merged: `git switch master && git pull && python3 -I tools/claude/cleanup_merged.py --delete` (never `git branch -D`). The next task gets a new branch.
