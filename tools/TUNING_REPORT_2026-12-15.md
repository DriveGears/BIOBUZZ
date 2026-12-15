# BIOBUZZ tuning report — December 15, 2026

## Current settings

Gains and calibration values are unchanged from `TUNING_REPORT_2026-12-11.md`.
Only the code structure changed (versions below).

| Subsystem | Version | Code |
| --- | --- | --- |
| Turret | `clean-v34-simplified-aim` | `shooter-turret-revamp@abac5a7` |
| Shooter | `clean-v34-simplified-pidf` | `shooter-turret-revamp@04b1e0e` |

## Open items

- **Neither change has been tested on the robot.** Both are on branch `shooter-turret-revamp`,
  not the competition branch. Don't deploy them for a match until the tests below pass.
- The team lead has not approved yet: the new branch, the changes to `biobuzzTeleop.java`
  (telemetry only), or deleting teammates' turret code.
- `docs/claude/ROBOT.md` and `CODE_CONVENTIONS.md` still describe `turretSubsystem` as
  about 2,700 lines with landmark assist and motion prediction. They're protected files,
  so they need the lead's OK to update.

## Code change: shooter + turret simplification   (Programmer: Emil Puthur)

Code: `shooter-turret-revamp@04b1e0e` (shooter), `@abac5a7` (turret)
Changed: code only, no tuning values. Rollback: `git revert abac5a7 04b1e0e`.

Behaviour that may differ and must be checked:
1. Shooter: no RPM slew limit. The recovery boost now triggers on any deficit of 75 RPM
   or more (including spin-up), not only while the transfer feeds. Small target changes
   (≤ 32 RPM) no longer reset the ready timer.
2. Turret range: one EMA (alpha 0.25) instead of a median with outlier, reseed and
   shot-freeze filtering. The RPM table is 2975–3000 RPM, so the effect on RPM is at
   most about 25 RPM.
3. Turret: landmark assist (aiming from the *other* CELL's tags) and the 80 ms lookahead
   are gone. When our CELL's tags are hidden, it falls back to odometry memory only.

### Test plan (in order, one at a time)

1. **Shooter RPM Tester**, stationary: LT on, 10 s at 2975. Expect `shoot_actual_rpm`
   to settle within ±32 of the target and `shoot_at_speed` = 1. Feed 3 balls (hold A)
   and compare the recovery time per shot with the 12-11 logs.
2. **biobuzz turret testing teleop**, shooter off, robot still, facing the hive. Hold RT
   for 10 s. Expect `aim_ready` = 1 and `|tur_pos_err|` p90 ≤ 2 ticks. Run
   `python3 -I tools/analyze_turret_log.py <loop.csv>`.
3. Same OpMode, slow turns, then fast turns, then a hive dropout (block the camera for
   2 s). Expect `odo_tracking` = 1 during the dropout and no `HARD_LIMIT_FAULT` or
   `NEAR_TARGET_STALL_HOLD` spam in `*_events.log`.
4. **OFFICIAL RED/BLUE TeleOp**: full shooting cycle from 40, 60 and 80 in.

Safety: the turret and flywheel move. Keep hands clear and be ready to press STOP.
