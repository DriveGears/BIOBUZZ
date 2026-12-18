# 0003: Turn the BIOBUZZ safeguards into the FTC Software Factory

Status: Proposed
Date: 2026-12-16
Decided by: nikitaartsim (programming lead), pending review by the Wiz Robotics FTC program

## Problem
The rules, checks and tools in this repo were built for one team. Other Wiz FTC teams need the
same setup, and a review (2026-12-16) found four gaps: no split between shared and team files, no
rule for what is a subsystem vs system, rules with no IDs (so nobody could tell which were already
lint and the AI kept paying tokens to read them), and robot tests with no written pass/fail
criteria or saved verdict.

## Decision
Every file is factory-owned or team-owned (`tools/factory/factory_files.json`, STRUCTURE.md).
Architecture follows the ownership rule (ARCHITECTURE.md). Every rule has an ID and a state in
RULES.md and moves candidate → rule → verifying → lint through a five-step gate, with one file
and bad/good fixtures per lint rule (`tools/lint/`). A behaviour claim needs code verification
plus a proof: a commit-matched log checked against criteria written before the test
(VERIFICATION.md, `tools/verify/proof.py`). Logs get a manifest, a run index and declared
columns (LOG_SCHEMA.md).

## Options considered
- One repo with a folder per team: one team's bad merge breaks everyone; permissions get messy.
- Copy the files by hand to each team: they drift apart within weeks (see LESSONS.md, protected
  lists drifting).
- Keep rules as prose only: every rule costs tokens every session, and nothing proves it works.

## Consequences
New architecture lint (R-020, R-021, R-022) starts in `verifying` and must pass gate step 5 on the
real code before it can fail a build. Moving Localization and Indicators out of `turretSubsystem`
is done one flagged, robot-tested pull request at a time. Before the template is published, the
team-specific words in factory docs (team name, lead's GitHub name) must be replaced with
references to `deploy_config.json`. Revisit if a second team finds the split doesn't fit them.
