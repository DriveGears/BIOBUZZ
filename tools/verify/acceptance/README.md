# Acceptance criteria (team-owned)

One JSON file per subsystem: what "works" means, in numbers, written **before** the robot test.
`tools/verify/proof.py` checks a run against them (docs/claude/VERIFICATION.md).

- Criterion IDs are `<SUBSYSTEM>-A<n>` and never reused.
- A file starts as `"status": "draft"`. The lead sets real limits, `"status": "approved"` and
  `"approved_by"` in a pull request. Draft criteria never count as proof.
- Changing an approved limit is a protected change: say why in the PR, cite the log.
