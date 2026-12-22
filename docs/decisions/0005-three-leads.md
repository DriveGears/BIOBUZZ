# 0005: Three leads can approve

Status: Accepted
Date: 2026-12-22
Decided by: Nikita (lead)
Replaces: the single-approver part of [0001](0001-protected-master-and-student-branches.md)

## Problem
Only Nikita could approve pull requests into master and protected changes (safety limits,
competition OpModes, pinned values). Kayla and Edward need to push, pull and change limits such
as the turret soft limits without waiting for him.

## Decision
Kayla (`Kayla0129`) and Edward (`edwradical`) are leads alongside Nikita (`nikitaartsim`):
- GitHub repo role **admin** for all three (Edward raised from maintain on 2026-12-22).
- All three are code owners (`.github/CODEOWNERS`), so an approval from **any one** of them
  satisfies master's protection. GitHub still never lets authors approve their own PR.
- Any lead's OK counts for protected changes; the rest of 0001 (protected master, one branch
  per student, the build check) is unchanged.

## Options considered
- Keep one approver: simplest, but everything waits on Nikita.
- Three leads (chosen): faster approvals, slightly more room for drift.

## Consequences
- Less waiting on one person; three people can now also bypass protection as admins, so
  "never bypass, use a PR" (GUARDRAILS) matters more.
- Conventions can drift between approvers: protected changes still need the reason in the PR.
- Revisit if approvals become rubber stamps.
