# Git workflow — one branch, small commits, always pushed

Repo: https://github.com/DriveGears/BIOBUZZ — shared branch: the `competition_branch` in
`tools/deploy/deploy_config.json` (currently `merge-master-odometry-fusion`). Read
GUARDRAILS.md first; this file is the how-to.

## Session start

```bash
git status                      # anything uncommitted from last time? ask before discarding
git fetch origin
git switch <competition_branch> # only if not already on it and the tree is clean
git pull --rebase               # start from everyone's latest work
```
- Uncommitted leftovers from a previous session: show the programmer `git diff --stat`, ask
  whose they are, and either commit them (if they build and someone vouches for them) or
  `git stash push -m "<who/what>"`. Never silently discard them.
- If the laptop is on another branch with unpushed commits, stop and ask; don't switch away
  and strand that work.

## Commit (every unit of work, before every upload)

1. Build passes (`python3 tools/deploy/auto_deploy.py build`).
2. `git add` only the files you changed for this task (check `git status`; never `git add -A`
   blindly, so logs or someone's scratch files aren't included).
3. Message format:
   ```
   <area>: <what changed> (<why / status>)

   Programmer: <name>
   Test: <not yet tested | robot-tested, log <stamp>_<name> — result>
   ```
   `<area>` is one of `shooter`, `turret`, `vision`, `odometry`, `drive`, `intake`, `transfer`,
   `auto`, `teleop`, `test`, `tools`, `docs`. Examples:
   - `shooter: lower kF 0.000414→0.000405 (log 12-11 20:39 settled +28 RPM high)`
   - `auto: move shoot2 pose 2 in left (2-tip red missed left twice)`
   - Never "changes", "fix", "help me", "auto".

## Push (before every upload; deploy refuses otherwise)

```bash
git pull --rebase    # replay your commit on top of teammates' latest
# conflicts? -> see below; never force anything
./gradlew assembleDebug   # build again if the pull brought in changes
git push
```

## Conflicts

- Both sides clearly independent (different lines/purposes): keep both, build, continue
  (`git rebase --continue`).
- Same lines changed differently (e.g. two people tuned the same constant): **stop**. Show the
  programmer both values and the commits they came from (`git log -1 <sha>`), and ask which is
  right. If unsure, keep the teammate's already-pushed value and re-apply yours as a separate,
  tested change.
- If it gets messy: `git rebase --abort` returns to before the pull; nothing is lost.

## Undo

- Pushed commit is bad → `git revert <sha>`, build, push, re-deploy. Message:
  `Revert "<original subject>" (<why: log/observation>)`.
- Unpushed local commit is bad → `git reset --soft HEAD~1` (keeps the edits) or fix forward.

## Offline (competition venue, no internet)

- Commit as normal. Deploy with `python3 tools/deploy/auto_deploy.py deploy --offline`.
- As soon as there's internet: `git pull --rebase && git push`. The deploy history marks
  offline deploys `"github": "offline-unpushed"`; check for them at session start.

## Never (blocked or forbidden)

Creating/deleting/renaming branches, force-push, `reset --hard` onto pushed history,
interactive rebase, amending pushed commits, `git clean -fdx`, committing `logs/`/APKs/
`local.properties`/`deploy.local.json`, merging other branches into the competition branch
without the lead's OK.

## Pull requests and other branches

The team works on one branch, so PRs aren't part of the normal flow. The old branches
(`master`, `pose-recorder-auto-tuning`, `pedroPathingTelop`, `turret-test`, `Annie-Auto`,
`fieldOrientedTest`) are history. Bringing code over from one is a lead decision: copy the
specific change in as a normal small commit (with `Ported from <branch>@<sha>` in the body);
don't merge whole branches.
