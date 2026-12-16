# Handoff: emil/turret-split
Updated: 2026-12-16 17:46 by Emil (with Claude)

## Goal
Split the 2,686-line `turretSubsystem.java` into small single-purpose classes in
`subsystems/turret/`, with no behaviour change.

## Done (with evidence)
- 26 classes in `TeamCode/.../subsystems/turret/` (6–296 lines each); `turretSubsystem.java`
  now 636 lines (about 265 of them are the Dashboard tunables + pinned safety values, which stay
  there on purpose). Public API, Dashboard names and every caller are unchanged. Builds only, not robot-tested.
- Checked against master: same 133 telemetry columns in the same order, same config keys,
  all 251 string literals (event texts) still present. Builds only, not robot-tested.
- Visibility-only changes (values unchanged): `MAX_RESULT_AGE_MS`, `MAX_DISTANCE_IN`,
  `TX_MEDIAN_WINDOW`, `POSITION_TOLERANCE_TICKS`, `FIELD_TARGET_FILTER_ALPHA`,
  `FUSION_RATE_FILTER_ALPHA`, the pinned `NEAR_TARGET_STALL_*` are now public;
  `TurretPositionController` is public. Pinned-value check passes.
- New unit tests: `TurretMathTest`, `SoftLimitsTest`, `StallGuardTest` (34 tests total, all pass).

## Next step (exact)
Robot test, behaviour must match master:
1. Say "upload it" (deploys `emil/turret-split`). The turret will move: hands clear, ready on STOP.
2. Run the normal TeleOp (`OFFICIAL RED/BLUE TeleOp`) for ~2 min: auto-aim on, drive around
   the field, lose and reacquire the goal, shoot a few balls, toggle manual aim, push the turret
   toward each soft stop in manual.
3. "get the logs" and compare with today's 2026-12-16 runs (e.g. `20261216_151531_teleop`):
   `aim_ready` %, `vis_err_deg` while VISION, `fus_reseeds`, `tur_upd_us`; events
   AIM_READY / TRACKING_STATE / SOFT_LIMIT should look the same.
4. If it matches, say "it's ready" (`request-approval`). If not, `undo` / revert — master is untouched.

## Open questions / blockers
- Edward wrote most of the turret code: Emil was going to check he has no unpushed turret
  changes before this merges (they would conflict badly).
- PR needs the lead to raise `min_unit_tests` in `tools/ci/protected_values.json` from 25 to 34
  (protected file; the check prints this note).
- Kayla's old branch `pedroPathingTelop` (last touched 11-14) also edits `turretSubsystem.java`.

## Robot state
Code on robot: unknown (no deploy recorded from this laptop; robot was not on)
Changed only on the robot, not in code yet: none known

## Not recorded anywhere else yet
- Odometry drift from today's teleop logs: standing still ≤0.09 in / ≤0.28° over 5–32 s; no pod
  faults, ~55 short `FAULT_BAD_READ` blips that recovered in ~20 ms. Drift while driving could
  NOT be measured: the vision goal estimate jumps 60–90 in when the selected cluster flips 38↔42
  (Limelight 3D off), so it can't serve as ground truth. Use the odometry calibration LOOP_RETURN test.
- Fusion was ON in all 32 runs today, so no fusion-on/off comparison exists yet.
- Candidate LESSONS.md line (protected file, needs lead): "Bulk regex renames also rewrote text
  inside a log message string (`robotStopped=`) → rename code only, never string literals, and
  diff all string literals against master after a refactor."
