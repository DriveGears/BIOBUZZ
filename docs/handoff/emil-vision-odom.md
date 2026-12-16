# Handoff: emil/vision-odom
Updated: 2026-12-16 18:15 by Emil (with Claude)

## Goal
Use the Limelight 3D pose to correct Pinpoint odometry so the saved hive position and turret aim stay accurate (better shots).

## Done (with evidence)
- Branch created from `emil/turret-split` (PR #7, robot-tested, waiting on the lead) because this work builds on its
  `subsystems/turret/` classes (`OdometryTracker`, `FieldTargetFusion`, `VisionTracker`). No code changes yet.
- Confirmed 3D pose is still OFF on the robot: `vis_cluster_roll_deg` is 0 on every visible frame in all runs
  through `20261216_170938_teleop`; 1–7 `CELL_SWITCH` events per run (BLUE flips between clusters 38 and 42).
- Earlier finding (2026-12-16 logs): standing-still odometry drift is 0.09 in or less and 0.28° or less; drift while driving can't
  be measured from teleop logs because the vision goal estimate jumps when the cluster flips.

## Next step (exact)
Turn on Full 3D in the Limelight (web UI setting, not code):
1. Robot on, laptop on `20261-RC`, open http://limelight.local:5801 (or http://172.29.0.1:5801).
2. Pipeline 1 (AprilTag) → 3D/Advanced → enable Full 3D; set tag size to the measured black-square edge in mm; Save.
3. Run any TeleOp ~30 s with a CELL in view, then "get the logs". Check `vis_cluster_roll_deg` is non-zero and
   `CELL_SWITCH` flipping stops.

Then:
1. Measure real driving drift with the odometry calibration OpMode's LOOP_RETURN test (taped start mark) + `tools/analyze_odometry_log.py`.
2. Log the Limelight botpose (MegaTag) next to odometry: logging only, nothing steers yet.
3. Fuse it into odometry behind an on/off flag; robot-test like PR #7.

## Open questions / blockers
- Don't open a PR for this branch until PR #7 merges; then `git merge origin/master` into it.
- Odometry also drives the autos: tell the lead (nikitaartsim) the plan before changing odometry behaviour.
- Tag size for the 3D setting has to be measured on a real field tag.

## Robot state
Code on robot: emil/turret-split@c430afd (from the 17:04–17:09 logs)
Changed only on the robot, not in code yet: none known

## Not recorded anywhere else yet
- This laptop now has `tools/deploy/deploy.local.json` with home Wi-Fi `wizrobotics` (not committed). Change it if
  the usual network is different.
