## What changed
<!-- One problem per pull request. Area: shooter / turret / vision / odometry / drive / intake / transfer / auto / teleop / test / tools / docs -->

## Why
<!-- The problem, with the robot log or observation that showed it -->

## Robot test evidence
<!-- Paste the output of: python3 -I tools/log_summary.py --evidence <run>  (every line must say OK) --> (telemetry)
<!-- Log file(s) from logs/hub/, duration, key numbers. "Not robot-tested" if none; it won't be approved for competition code without this. -->

## Protected files touched?
<!-- hardware/, PedroPathing/, FlightRecorder, competition TeleOp/autos, gradle/SDK, CLAUDE.md, docs/claude/, .claude/, tools/deploy/ -->

## How to roll back
<!-- Old values, or "revert this PR" -->

## Checks
- [ ] `python3 -I tools/ci/check_conventions.py` passes (no new violations)
- [ ] `./gradlew -q :TeamCode:testDebugUnitTest` passes; tests added/updated for changed logic
- [ ] Fixes #
- [ ] Touches `CLAUDE.md` or `docs/claude/`? Lead: re-upload them to the claude.ai Project after merge

Programmer:
