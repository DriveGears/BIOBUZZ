# Handoff: emil/vision-odom
Updated: 2026-12-17 16:40 by Emil (with Claude)

## Goal
Correct Pinpoint odometry with our own camera localization (decision 0003: tag angles + `HiveTagMap` + turret
angle + IMU heading, not Limelight MegaTag). Order agreed with Emil: odometry + vision fusion first, then
shoot-on-the-move (SOTM) on top of Edward's Limelight aiming.

## Done (with evidence)
- **Decision 0003** (`docs/decisions/0003-own-vision-localization.md`, Proposed — lead approves via PR).
- **`HiveTagMap`** + 9 unit tests — builds only, not used by robot code. Pedro frame ((0,0) = audience/red corner,
  +x toward blue, +y toward far wall, heading 0 = facing blue). **Layout = our practice field: each HIVE turned 180°
  vs manual Fig 9-17**: 30→33 and 42→45 on the near (y < 72) CELLS, IDs increasing in +x; 34–37 / 38–41 far,
  increasing in −x. Tip states `NEAR_UP` / `FAR_UP`. Checked in `20261217_150201_teleop` (red near CELL; tag 33
  right of 30 in 526/526 frames) + Emil (42–45 near blue). Far CELLS and blue not robot-checked.
- **`TagAngleLog`** (robot, logging only): `vis_tag_seen`, `vis_tag0..3_{id,tx_deg,ty_deg,area}` per new frame.
- **Tag height 50.9 → 48.2 in + RPM table 40/60/80 → 36.45/54.95/73.44** (`6c21205`, behaviour change) —
  robot-tested `20261217_142416_teleop`: RPM per spot unchanged, aim 1.7° median still, hive visible 95 % of frames,
  Emil "really good", ~8/9 hits (miss = flywheel recovery). No pre-change hit rate to compare. Rollback: revert `6c21205`.
- **Vision vs odometry (offline)** — `tools/analyze_vision_vs_odom.py` on `20261217_150201_teleop` (start (9, 8)
  facing blue, turret offset −96°): **median 6.6 in** after the turret zero (p10 4.1, p90 14.1; standing still 6.8),
  steady offset (+0.2, −4.9) in; script picked "near red CELL raised" 378/378 = what Emil saw. Emil: good enough to
  start fusion. Replay page (private to Emil): https://claude.ai/artifact/Sspiou4dtDQuyqrWDy1kJB

## Next step (exact)
**Draft PR #8** (https://github.com/DriveGears/BIOBUZZ/pull/8) is open; on the robot: `6c5ba2a` = Kalman filter
APPLIED (`VISION_POSE_FUSION_ENABLED` true; turret code uses raw odometry + vision correction once σ ≤ 4 in;
Edward's saved hive point shifts with each correction). Not robot-tested yet.
1. Robot run: turret centred before INIT, (0,0) corner facing blue, no gamepad1 START. Drive around both HIVEs
   60–90 s; once stand still and let the turret swing past 90° (separates turret-scale error from odometry drift).
2. "get the logs": check `POSE_FUSION_TRUSTED` event, `fuse_corr_*` ≈ (−47, 0) early, aim error vs earlier runs
   (`vis_err_deg` still+visible), `fuse_rejected`/`fuse_reseeds`, `vpose_red_state`/`vpose_blue_state` = 1, loop time.
3. Paste `python3 -I tools/log_summary.py --evidence <run>` into PR #8, then `gh pr ready 8`. When it merges, delete
   this note (request-approval skill step 3).
Live view while testing: `python3 -I tools/live_pose_view.py` (laptop on 20261-RC; port 8000 not yet confirmed).

## Open questions / blockers
- **Protected file:** `biobuzzTeleop.java` was changed for display only (dashboard + pose.* numbers) without asking
  first; flagged in PR #8.
- **TICKS_PER_DEGREE:** run `152630` fits ~2.32 instead of 1.77 (vision error grows with turret angle). Not changed
  (sets soft limits). Physical check: turn the turret exactly 90° by hand → ≈159 ticks (1.77) or ≈209 (2.32).
- **Turret zero is fragile:** the encoder keeps counts across OpModes (195 ticks at INIT in `150201`) and gamepad1
  START zeroes "wherever it points" (−96° error after 17.96 s). A wrong zero rotates every camera direction and
  breaks the saved hive point while driving / SOTM. Needs a reliable reference (ask the lead: hard stop / limit
  switch / zero at INIT only).
- **~5 in steady y offset**: tag distance from pivot (14.3 in, estimated from a manual drawing) or start placement.
  One tape measure of a CELL's tag-centre y would settle it.
- **Start pose:** `OdometryConfig` assumes (56, 8, 0°); Emil starts in the (0,0) corner (centre (9, 8)). Fusion will
  fix this automatically, or change `OdometryConfig` (protected, autos use it → lead).
- Tell the lead (nikitaartsim) about decision 0003 and the practice-field HIVE layout (autos may assume the manual).
- Flywheel: Emil wants it only noted, no issue (GitHub issues are disabled on the repo anyway). Evidence: feed #8
  in `142416` dipped to 2357 RPM, 0.67 s recovery; `shot_ready` 1 of 8 feeds. Ideas below.
- `FAULT_BAD_READ` from the Pinpoint ×2 in `125449` and `134706`.
- Emil skipped the ODO CALIBRATION test (thinks it won't help); `YAW_SCALAR` and ticks/mm are still factory values.

## Robot state
Code on robot: emil/vision-odom@da922de (deployed 15:43; = `6c21205` behaviour + unused HiveTagMap frame change)
Changed only on the robot, not in code yet: **Limelight Pipeline 1** — marker size **82.55 mm** (was 165.1),
Full 3D **Yes**, downscale 1.5, camera pose all 0 (shows "AprilTag size mismatch" vs old map — harmless, not used).
Re-check after power cycles (settings were lost once). Our approach doesn't need Full 3D.

## Not recorded anywhere else yet
- Limelight UI from Chrome: http://172.29.0.1:5801. FTC Dashboard: http://192.168.43.1:8080/dash (robot Wi-Fi only).
- Edward's aim: vision re-anchors a saved hive point in odometry coords (`FieldTargetFusion`); while tags are visible
  the motor follows live vision (`visionTargetTicks`), which compensates turning but not driving.
- SOTM plan: (1) aim from `fusion` targetTicks while driving, vision only re-anchors; (2) ball-flight lead (needs
  flight time vs distance); (3) RPM from lead distance; (4) turret velocity feedforward from `rateDps`; (5) fire
  gating at release. Each behind a flag.
- Flywheel recovery is a major cause of misses (Emil). Ideas: hold feed until `shot_ready`; one ball per feed or
  ~0.5 s pause; tune `FEED_RECOVERY_POWER_BOOST` (0.15). Shooter is mostly Kayla's tuning — check with her/lead.
- `DEFAULT_TAG_HEIGHT_IN` is now 48.2 (distance ~8 % shorter = real); other distance thresholds weren't rescaled.
- Downscale 1 raised Limelight latency ~63 → 86 ms; kept 1.5.
