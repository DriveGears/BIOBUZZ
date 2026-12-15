# Git workflow — your own branch, approved merges into master

Repo: https://github.com/DriveGears/BIOBUZZ. Read GUARDRAILS.md first; this file is the how-to.

## The model

```
master  (protected: the code the robot runs at competitions)
  ▲  pull request, approved by the lead (nikitaartsim) + "build" check must pass, squash-merged
  │
<name>/<topic>   (a student's branch: push to it freely, test it on the robot)
```

- **`master` is protected on GitHub.** Nobody pushes to it directly. Changes reach it only
  through a pull request (PR) that passes the automatic build check and is approved by the
  lead (`approver` in `tools/deploy/deploy_config.json`; enforced by `.github/CODEOWNERS`).
- **Students work on their own branch** and push to it as often as they like.
- **Claude never approves or merges a PR**, never pushes to `master`, and never bypasses
  branch protection, even on a laptop logged in as an admin.
- Competition versions are tagged on master: `comp-<yyyy-mm-dd>-<event>` (e.g. `comp-2026-12-13-bolton`).
  Only the lead creates tags (RELEASE.md).
- Bugs and tasks live in GitHub Issues (templates require a log for bugs). Work on an issue →
  name the branch after it (`kayla/12-shoot2-pose`) and put `Fixes #12` in the PR.

## Keeping branches under control

- **Name:** `<firstname>/<short-topic>`, lowercase with dashes: `kayla/2tip-shoot2-pose`, `edward/shooter-kf`.
- **One active branch per person.** At session start, list theirs:
  `git branch -r --list "origin/<name>/*"`. If one exists and isn't merged, continue on it
  (or finish/PR it) instead of starting another. A second branch needs a reason (e.g. the
  first is waiting for approval and the new work is unrelated).
- **One topic per branch.** Unrelated work → finish and PR the current branch first.
- **Short-lived:** aim to open the PR within a few days. GitHub deletes the branch
  automatically when its PR is merged.
- Report branches with no commits for 14+ days to the programmer at session start
  (`git for-each-ref --sort=committerdate refs/remotes/origin --format='%(committerdate:short) %(refname:short)'`);
  deleting them is the lead's call.
- Never branch from another student's branch; always from the latest `origin/master`.

## Session start

```bash
git status                         # leftovers? show `git diff --stat`, ask whose, commit or stash; never discard
git fetch origin --prune
git switch <name>/<topic>          # their existing branch, or create one:
git switch -c <name>/<topic> origin/master
git pull                           # their branch's latest (if it exists on GitHub)
git merge origin/master            # bring in teammates' approved work (merge, never rebase a pushed branch)
```
Conflicts in the merge → see below. If the laptop is on someone else's branch, ask before switching.

## Commit (every unit of work, before every upload)

1. Build passes (`python3 tools/deploy/auto_deploy.py build`).
2. `git add` only this task's files (check `git status`; never `git add -A` blindly).
3. Message:
   ```
   <area>: <what changed> (<why / status>)

   Programmer: <name>
   Test: <not yet tested | robot-tested, log <stamp>_<name> — result>
   ```
   `<area>`: `shooter`, `turret`, `vision`, `odometry`, `drive`, `intake`, `transfer`, `auto`,
   `teleop`, `test`, `tools`, `docs`. Never "changes", "fix", "help me", "auto".
4. `git push` (first time: `git push -u origin <name>/<topic>`).

## Testing a branch on the robot

The deploy tool installs from the student's branch only if it's committed, pushed, and
already contains the latest `origin/master` (so testing never removes teammates' approved
work from the robot). Every install is recorded with the branch and commit.

## Asking for approval (pull request into master)

When the change is robot-tested (or is docs/tools only), use the `request-approval` skill:
1. `git fetch origin && git merge origin/master`, then `python3 -I tools/ci/check_conventions.py`
   and `./gradlew -q :TeamCode:testDebugUnitTest assembleDebug`, then push.
2. `gh pr create --base master --head <branch>` with the template filled in: what, why,
   **telemetry evidence** (log names + numbers), protected files touched, rollback, and
   `Fixes #<issue>` if it solves an issue.
3. Tell the programmer it's waiting for the lead's approval, and give them the PR link.
4. While waiting they may keep testing on the same branch (new pushes update the PR; the
   lead's approval is dismissed if the code changes, so they re-check it).
5. After merge: `git switch master && git pull`, then `python3 -I tools/claude/cleanup_merged.py --delete` (squash merges make `git branch -d` refuse; this deletes only branches fully contained in a merged PR).

Competition TeleOp/auto changes without robot-test evidence should not be proposed for
approval; say so and plan the test instead.

## Conflicts

- Independent changes (different lines/purposes): keep both, build, commit the merge.
- Same lines changed differently (e.g. two people tuned the same constant): **stop**. Show
  both values and their commits (`git log -1 <sha>`), and ask. If unsure, keep master's
  (approved) value and re-apply theirs as a separate tested change.
- Messy: `git merge --abort` returns to before the merge; nothing is lost.

## Undo

- Bad commit on their branch → `git revert <sha>`, build, push.
- Bad change already on master → `git switch -c <name>/revert-<topic> origin/master`,
  `git revert <merge-sha>`, build, push, PR it for approval (`Revert "<title>" (<why>)`).
  If the robot is broken right now, deploy the last good tag or master commit while waiting.

## Offline (competition venue, no internet)

Commit as normal; `python3 tools/deploy/auto_deploy.py deploy --offline`. Push as soon as
there's internet. At events, prefer deploying master or the event's `comp-*` tag.

## Never (blocked in `.claude/settings.json` or by GitHub)

Pushing to master, approving or merging PRs, force-push, deleting remote branches,
`reset --hard`, rebasing pushed branches, `git branch -D`, `git clean`, committing `logs/`,
APKs, `local.properties` or `deploy.local.json`.
