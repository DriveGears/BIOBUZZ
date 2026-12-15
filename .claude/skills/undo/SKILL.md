---
name: undo
description: Safely undo a bad change on the BIOBUZZ robot code ("it's broken", "undo that", "go back to how it was", "roll back"). Uses git revert, never history rewrites.
---

# Undo safely

1. `git log --oneline -15` and `logs/deploy_history.jsonl`: identify the commit(s) to undo; confirm with the programmer.
2. **Only on their branch** (not yet in master): `git revert <sha>` (newest first if several),
   message `Revert "<subject>" (<why: log/observation>)`, build, `git push`, upload (`upload` skill).
3. **Already in master:** `git fetch origin && git switch -c <name>/revert-<topic> origin/master`,
   `git revert <merge-sha>`, build, push, then `request-approval` (PR titled `Revert "<title>" (<why>)`).
   If the robot is broken right now, upload the last good master commit or `comp-*` tag while waiting.
4. Conflicts → stop and ask (GIT_WORKFLOW.md).
5. Note the rollback in today's tuning report, with the log that showed the problem.
Never use `git reset --hard`, force-push, or delete commits. If only uncommitted edits are bad, show
`git diff` and ask before `git restore <file>`.
