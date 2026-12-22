# 0001: Protected master, one branch per student, lead approval

> Approver part replaced by [0005](0005-three-leads.md): any of three leads approves.

Status: Accepted
Date: 2026-12-15
Decided by: nikitaartsim (programming lead)

## Problem
Several students, some new to programming, edit the same robot code through one shared
Claude account. Without limits that means conflicting edits, many half-finished branches,
code that diverges, and bugs reaching the competition robot.

## Decision
`master` is protected on GitHub: it changes only through a pull request that passes the
`build` check (convention check, unit tests, build) and is approved by the code owner
(nikitaartsim). Students push freely to their own `<firstname>/<topic>` branch, one active
branch each. Merges are squash-only and the branch is deleted after merging. Mistakes are
undone with `git revert`, never by rewriting history. Claude Code's permissions and commit
gate enforce the same rules on the laptop.

## Options considered
- Everyone pushes to master: fastest, but one bad push breaks everyone, with no review.
- Students can't push at all and send patches to the lead: safe, but a bottleneck that
  loses work.
- Several approvers: less bottleneck, but conventions drift. Revisit if the lead becomes a bottleneck.

## Consequences
The lead must review PRs promptly. The lead's own PRs need an admin-bypass merge, because
GitHub doesn't let authors approve themselves. Admins: nikitaartsim, Kayla0129.
