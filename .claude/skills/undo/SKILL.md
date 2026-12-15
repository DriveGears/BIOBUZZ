---
name: undo
description: Safely undo a bad change on the BIOBUZZ robot code ("it's broken", "undo that", "go back to how it was", "roll back"). Uses git revert, never history rewrites.
---

# Undo safely

1. `git log --oneline -15` and `logs/deploy_history.jsonl`: identify the commit(s) to undo; confirm with the programmer.
2. `git revert <sha>` (newest first if several). Message: `Revert "<subject>" (<why: log/observation>)`.
   Conflicts → stop and ask (GIT_WORKFLOW.md).
3. Build, `git pull --rebase`, `git push`, then upload (`upload` skill) so the robot matches.
4. Note the rollback in today's tuning report, with the log that showed the problem.
Never use `git reset --hard`, force-push, or delete commits. If only uncommitted edits are bad, show
`git diff` and ask before `git restore <file>`.
