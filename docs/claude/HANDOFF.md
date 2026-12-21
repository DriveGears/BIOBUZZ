# Handoff notes — so the next chat (or teammate) picks up without re-explaining

Several people share one Claude account and chats don't remember each other. Anything that
exists only in a chat is lost when it closes. A handoff note keeps it in the repo.

## When

- The programmer says they're done, stopping, leaving, or "hand it off" → `handoff` skill.
- Before a long break mid-task (lunch, end of meeting), even if the work isn't finished.
- Claude offers one when a session has changed code or tested on the robot and no note was written.

## Where

One note per branch: `docs/handoff/<branch with / replaced by ->.md`, for example
`docs/handoff/maya-turret-kp.md` for branch `maya/turret-kp`. Overwrite it each time (git
keeps the history). The session-start hook prints the note for the current branch and lists
other branches that have one. It's committed and pushed with the work, so it works on any laptop.

The note is deleted in the same pull request that merges the branch (`request-approval` skill
copies anything still open into the PR description or a GitHub issue first).

## Template (keep every heading; write "none" rather than deleting one)

```markdown
# Handoff: <branch>
Updated: <YYYY-MM-DD HH:MM> by <programmer> (with Claude)

## Goal
<one sentence: what this branch is for>

## Done (with evidence)
- <change> — <robot-tested: log name + key number | builds only, not robot-tested>

## Next step (exact)
<the very next thing to do, specific enough to start without asking>

## Open questions / blockers
- <question, who can answer it>

## Robot state
Code on robot: <branch@commit from `auto_deploy.py status`>
Changed only on the robot, not in code yet: <FTC Dashboard values, hardware changes, or "none">

## Not recorded anywhere else yet
<observations, ideas, measurements that aren't in a tuning report, issue, or commit>
```

"Changed only on the robot" matters: FTC Dashboard `@Config` edits vanish on restart. Copy any
value worth keeping into code, or write it here.
