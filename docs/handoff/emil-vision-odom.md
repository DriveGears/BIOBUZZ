# Handoff: emil/vision-odom
Updated: 2026-12-17 15:30 by Emil (with Claude)

## Goal
Correct Pinpoint odometry with our own Limelight-based localization (decision 0003), then build
shoot-on-the-move on top. Order agreed with Emil: finish odometry + vision fusion BEFORE SOTM.

## Done (with evidence)
- **Vision vs odometry comparison (offline, laptop script, no robot code):** `20261217_150201_teleop`, start in the
  (0,0) corner facing blue (robot 18 in long × 16 wide → centre (9, 8)). After correcting a constant **−96° turret
  zero offset** (driver pressed gamepad1 START = `TURRET_ZERO` at 17.96 s with the turret turned; before that the
  encoder still read 195 ticks from the previous OpMode), vision and odometry agree to **6.6 in median** (p10 4.1,
  p90 14.1; standing still 6.8), systematic offset (+0.2, −4.9) in. The script independently picked "near red CELL
  raised" in 378/378 frames = what Emil saw. Script was in the session scratchpad (not saved); method: per tag,
  ray from tx/ty + 35° pitch hits the tag height → range; bearing = turret + atan2; field angle = heading − bearing.
- **`HiveTagMap` = our practice field** (each HIVE turned 180° vs manual Fig 9-17): 30→33 and 42→45 on the near
  (y < 72) CELLS increasing in +x; 34–37 / 38–41 on the far CELLS increasing in −x. Tip states now `NEAR_UP` /
  `FAR_UP` by field side. Checked: red near CELL (range +5 in, 33 right of 30 in 526/526 frames), Emil: 42–45 near.
- **`6c21205` (behaviour change): tag height 50.9 → 48.2 in + RPM table distances 40/60/80 → 36.45/54.95/73.44**
  (remapped through the ty→distance formula so each physical spot keeps its RPM). Robot-tested:
  `20261217_142416_teleop` — 8 feeds at 45–77 in, RPM 2975/3000 as intended, still+visible aim |err| median 1.7°
  (59 % within 2°), hive visible in 95 % of frames (79 % in `131026` before). Emil: "really good", missed ~1 of 9.
  No pre-change hit rate exists to compare. Rollback: `git revert 6c21205`.
- PR #7 (turret split) merged to master 2026-12-17 (merged by Kayla0129); master merged into this branch, no file changes.
- `docs/decisions/0003-own-vision-localization.md` (Proposed): own localization, not Limelight MegaTag —
  no `.fmap` exists for the tipping HIVEs, camera's map is from an old game, MegaTag can't handle a turret camera.
- `HiveTagMap` + `HiveTagMapTest` (8 tests): field poses of tags 30–45 for both tip states, from manual TU13
  §9.6/9.9 (pages 69–77). Pedro field frame ((0,0) audience/red corner, +X blue, +Y far wall, +Z up). Not used by code yet —
  builds only. Raised-CELL tag height robot-checked: `20261217_135620_teleop`, cluster 30, 469 frames,
  height from 13 in tag spacing + ty = **48.2 in** vs table 48.5 (vs old constant 50.9). Distance from this method
  48.5 in vs `vis_dist_raw_in` 47.2 → camera height 15 in / pitch 35° look right.
- `TagAngleLog`: logs per frame `vis_tag_seen`, `vis_tag0..3_{id,tx_deg,ty_deg,area}` (logging only) —
  robot-tested: `20261217_135620_teleop`, 665 frames with tags, loop 17 ms median (normal).
  (The earlier 3D-pose version logged all zeros in `20261217_134706_teleop`; replaced, no Full 3D needed.)
- Read Edward's Limelight aim: it already fuses — vision re-anchors a saved hive point in odometry coords
  (`FieldTargetFusion`), latency-correct via `poseAt(captureTimeMs)`; while tags are visible the motor follows
  live vision directly (`visionTargetTicks`), odometry prediction only on dropout.

## Next step (exact)
**Turret zero first:** every vision/fusion run needs the turret centred at INIT and START (gamepad1) never pressed
while it's turned — a wrong zero rotates every camera direction (−96° in `150201`). Consider asking the lead about
an absolute turret reference (it also breaks odometry aim while driving / SOTM).
Then: find the ~5 in y offset (tape: one CELL's tag-centre position, or the 14.3 in tag-from-pivot estimate), and
put the vision-pose math into Java + unit tests, logging-only, drawn on the dashboard field.

Older plan (Emil skipped it 12-17): ODO CALIBRATION test (OpMode "ODO CALIBRATION", already on the robot, no upload needed; procedure in
`tools/ODOMETRY_CALIBRATION.md`). Robot on start marks (56, 8, 0°); write down which way the robot's front
points on the field. Y = next test, A = start, B = end. Do: STRAIGHT_FWD ×2 (96 in tape), SPIN_CCW 5 turns,
LOOP_RETURN ×2 (match-like 30 s loop, back exactly on the start mark). Then "get the logs" and
`python3 -I tools/analyze_odometry_log.py logs/hub/<run> --truth STRAIGHT_FWD=96 SPIN_CCW=1800`.
Emil (12-17) doesn't think the full test helps; a 1-minute sanity check in ODO CALIBRATION live telemetry is the
fallback: push +x (x should rise), push left (y should rise), quarter turn left (heading ≈ +90).

Then: Pedro-frame conversion of HiveTagMap → tag angles → robot pose (pure math + unit tests, logging only)
→ robot run comparing vision pose vs odometry → nudge odometry behind an on/off flag → flag on/off robot test → PR.

## Open questions / blockers
- **Field frame (confirmed by Emil 12-17):** Pedro (0,0) = corner of AUDIENCE wall and RED wall, +x toward the blue
  wall, +y toward the far wall, heading 0 = facing +x (blue), +90 = facing +y. `HiveTagMap` now uses this frame directly
  (since 12-17). Hive pivots at about (59.25, 72) red and (84.75, 72) blue.
- **Odometry frame vs field:** `FUSION_SEED field=(120.4, -4.3)` in `135620` and odometry y down to -50 in `142416`
  are explained by Emil's test setup: robot started mid-field with the gyro not zeroed, while `OdometryConfig`
  assumes (56, 8, 0°). In `135620` cluster 30 landed consistently at (107.3, 6.5) (41 slow frames, spread ~1.5 in),
  so odometry + camera agree with each other in a shifted/rotated frame. Still unexplained: in `142416` the same
  estimate scatters 30–40 in (529 frames). Ask Emil whether the robot was re-placed or the gyro reset mid-run.
  For fusion runs, start on the real start pose with heading 0 (or seed odometry from vision).
- Odometry drift while driving: unmeasured. `YAW_SCALAR = 1.0` and ticks/mm = factory, never calibrated.
- `ODO_STATUS FAULT_BAD_READ` ×2 in `20261217_125449_teleop` and ×2 in `20261217_134706_teleop`; none in 135620.
- `142416` had 198 TARGET_ACQUIRED/197 TARGET_LOST in 50 s (short drops; still 95 % visible) — watch it.
- `142132` started with the turret outside its hard limit (`HARD_LIMIT_FAULT ticks=922`) → auto-aim blocked all run.
  Center the turret before INIT.
- Tag-height change is its own topic: consider a small separate PR for it (easier review/revert).
- Lowered CELL (table 34.2 in) and blue HIVE not robot-checked yet (Emil said the 34–37 frames in 135620 were his
  mistake; ignore them).
- Tell the lead (nikitaartsim) about decision 0003 before odometry behaviour changes (draft message was given in chat).
- Unknown which CELL was raised on each HIVE during 135620 (data fits red far CELL raised).

## Robot state
Code on robot: emil/vision-odom@6c21205 (deployed 14:58; tag height 48.2 + remapped RPM table, plus tag-angle logging)
Changed only on the robot, not in code yet: **Limelight Pipeline 1** — Marker Size 165.1 → **82.55 mm** (real tag,
manual p.74), Full 3D Targeting No → **Yes**, Detector Downscale **1.5** (unchanged), camera pose in robot all 0.
Limelight shows "AprilTag size mismatch: Slider 82.550mm, Map 165.100mm" (old field map; harmless, we don't use
MegaTag). Settings were lost once on a power cut right after changing them, so re-check after power cycles.
Our angle approach doesn't need Full 3D; `BankAim` side estimate now reads real inches (it read 2× at 165.1).

## Not recorded anywhere else yet
- Limelight web UI is reachable from Chrome at http://172.29.0.1:5801 (limelight.local doesn't resolve);
  laptop terminal can't reach it while on home Wi-Fi.
- Downscale 1 (vs 1.5) raised Limelight latency ~63 → 86 ms median (`20261217_131026_teleop`); kept 1.5.
- Camera image is visibly rolled; earlier `vis_cluster_roll_deg` median ≈ +14..23° includes the HIVE's 30° tilt.
- 38↔42 `CELL_SWITCH` flips are probably the two blue CELLs of the same HIVE, not a bug.
- SOTM plan with Edward's architecture: (1) while driving, aim from `fusion` targetTicks and let vision only
  re-anchor the hive point (live-vision path compensates turning only, not translation); (2) ball-flight lead
  (needs flight-time-vs-distance table); (3) RPM from lead distance; (4) turret velocity feedforward from
  `rateDps` (check `tur_tgt_vel`); (5) fire-gating at release time. Each behind a flag.
- Save the Limelight pipeline to a file (download button) and commit it so camera settings live in git.
- **Flywheel recovery miss (maybe later, Emil):** in `20261217_142416_teleop` the one miss (~1 of 9) was flywheel
  recovery. Feed #8 (46.8 s) dipped to 2357 RPM (target 2975, other feeds dipped to 2786–2871) and took 0.67 s to
  recover → likely 2 balls in one feed, 2nd fired mid-recovery. Feed #1 started 146 RPM low (ready tolerance 32).
  `shot_ready` was 1 for only 1 of 8 feeds: feeding doesn't wait for the wheel. Normal recovery 0.30–0.40 s.
  Ideas (one at a time, flagged): hold feed until `shot_ready`; one ball per feed / pause ~0.5 s; tune
  `FEED_RECOVERY_POWER_BOOST` (0.15). Shooter is mostly Kayla's tuning: check with her/the lead first.
- Flywheel recovery is a major cause of misses (Emil, 12-17). A GitHub issue couldn't be filed: the repo has issues
  disabled. Ask the lead to enable them or say where bugs go.
