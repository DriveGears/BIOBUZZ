# Handoff: emil/vision-odom
Updated: 2026-12-17 17:30 by Emil (with Claude). Emil is away for a while: anyone can continue.

## ⚠️ Do this first (robot safety)
The robot still runs **`6c5ba2a`**, where **fused aiming is ON** and known to be confused (position jumps
between zones). The fix (`c54f1a8`, fusion default OFF = aiming like master) is committed and pushed but
**not uploaded**: the robot was off when Emil left.
- Next time the robot is on: on this branch say **"upload it"** (deploys `c54f1a8` or newer).
- Before that, if you drive it: FTC Dashboard → Configuration → turretSubsystem →
  `VISION_POSE_FUSION_ENABLED` = **false** (applies immediately, lost on restart).
- Or switch the robot back to master code (ask the lead).

## Goal
Correct the Pinpoint odometry with our own camera localization (decision 0004), so the turret aims from an
accurate field position: first step towards shoot-on-the-move (SOTM). Emil's order: fusion first, SOTM after.

## How it works (code map)
All in `TeamCode/.../subsystems/turret/` unless noted. Field frame everywhere = **Pedro**: (0,0) = corner of
audience wall + red wall, +x toward blue wall, +y toward far wall, heading 0 = facing blue (checked: Pedro's
`PinpointLocalizer` uses raw Pinpoint x/y/heading, no conversion).
1. `HiveTagMap`: field pose of HIVE tags 30–45 for both tip states (`NEAR_UP` / `FAR_UP` = CELL on the y<72 /
   y>72 side raised). **Our practice field differs from manual Fig 9-17: each HIVE turned 180°.**
2. `TagAngleLog`: logs every frame's tag tx/ty/area (first 4 tags only).
3. `VisionPoseEstimator`: robot position from tags: ray from tx/ty at camera pitch 35° up to the tag height →
   range; bearing = turret angle at capture + ray yaw; field angle = heading − bearing; median over tags.
   Each HIVE's tip state comes from a cluster's two outer tags (13 in apart → height). Uses up to 8 tags.
4. `PoseFusionFilter`: Kalman filter on the correction: fused = raw odometry + bias. Vision σ 3 in; odometry
   drift grows linearly (0.05 in/in + 0.2 in/s); 4σ gate; re-seed after 10 agreeing rejected frames.
   Measurement = vision − raw odometry at frame capture (latency-safe).
5. `turretSubsystem.updatePoseFilter/applyPoseCorrection`: runs the filter every loop; if
   `VISION_POSE_FUSION_ENABLED` and trusted (σ ≤ `FUSE_TRUST_SIGMA_IN` 4 in), `OdometryTracker` returns
   raw + correction to all turret code, and `FieldTargetFusion.shiftBy` moves Edward's saved hive point by the
   same amount (no aim jump). The filter itself only sees raw (`rawPoseAt`, `getRawField*`).
6. Logs: `vis_tag0..3_*`, `vpose_*` (vision pose, `vpose_red_state`/`vpose_blue_state` 1 = near raised,
   0 = far raised, −1 = unknown), `fuse_*`, `odo_raw_x_in/y_in`. **`odo_x_in`/`odo_y_in` = corrected** since
   `6c5ba2a`. Tunables `FUSE_*` and the flag are in the config snapshot.
7. Dashboard: `biobuzzTeleop.drawFieldPoses` draws raw odometry (white), fused (green), vision (magenta) and
   sends `pose.*` numbers (Pedro frame; the dashboard field itself is centre-origin, −72 in the drawing only).
8. Laptop tools: `tools/analyze_vision_vs_odom.py <loop.csv> <start_x> <start_y> <out.json> [turret_offset]`
   (offline vision vs odometry); `tools/live_pose_view.py` (live 3-pose view from the dashboard WebSocket,
   laptop on 20261-RC; `--log <csv>` replays). Live port 8000 never confirmed (robot wasn't reachable from here).

## Done (with evidence)
- Decision 0004 (Proposed). Draft **PR #8**: https://github.com/DriveGears/BIOBUZZ/pull/8 (description lists
  evidence; not updated for today's last findings, see below).
- **Tag height 50.9 → 48.2 in + RPM table 40/60/80 → 36.45/54.95/73.44** (`6c21205`): `20261217_142416_teleop`,
  RPM per spot unchanged, still-aim 1.7° median, hive visible 95 % (79 % before); Emil ~8/9 hits. Keep.
- Vision vs odometry, good conditions: 6.6 in median offline (`150201`, after fixing a −96° turret zero);
  ~5 in on the robot while the turret was near 0° (`152630`).
- Kalman filter: 8 unit tests; offline replay found the corner-start correction (−45.5 in) correctly.
- Unit tests: `HiveTagMapTest` 9, `VisionPoseEstimatorTest` 8, `PoseFusionFilterTest` 8. All checks pass.

## What went wrong / what we learned (17:00–17:25 runs: `154940`, `160907`, `161118`)
1. **Far-CELL tags are wrong in the map.** Tags 34–41 (the far CELLs, lowered on our field) are seen **from
   below, under the HIVE** (ty −16° vs +0.6° for near tags). Estimates from them differ from the near-tag
   estimates by a steady **27.8 in** (median, p90 28.3, 1211 frames). Within a frame the tags then disagree
   by 25–30 in, and the fused pose jumps. Near-only frames: spread 0–8 in. Emil's theory, confirmed.
2. **Turret zero is unreliable.** The encoder keeps its count across OpModes (INIT read 366–403 ticks ≈ 200°+
   in `160907`/`161118`), and gamepad1 START zeroes "wherever it points". A wrong zero rotates every camera
   direction (vision ~(100,100) in `160907`). Live vision aim never noticed (it steers by image error).
3. **Turret may skip** (Emil's theory). Logs can't prove it: frame-to-frame mismatch accumulates −28°/−38° in
   `152630`/`154940`, but big jumps come in ± pairs (timing noise) and none line up with STALL events, and robot
   driving also adds mismatch. Earlier fit suggested `TICKS_PER_DEGREE` ≈ 2.32 not 1.77: could also be skipping.
4. Some near-tag-only estimates land outside the field (x −10…−20 in `154940` at 90–101 s) — cause unknown
   without a known robot position (start pose? skipping?).

## Next step (exact, in order)
1. **Upload `c54f1a8`+** (see top).
2. **Estimator: use only the near-CELL tags (30–33, 42–45)**, ignore 34–41 until their position is measured.
   In `VisionTracker.updateVisionPose` skip far-cell IDs (`HiveTagMap.isFarCellTag`). Add a unit test.
3. **Guard: no fusion until the turret has been zeroed in this OpMode.** If `|tur_ticks|` at INIT is not ~0,
   log an event and keep the filter un-applied until gamepad1 START is pressed with the turret centred.
4. **Turret skip test (2 min, physical):** tape mark turret+frame straight; turretTest → read ticks at the
   mark; let it aim/drive hard 1–2 min; manual back to the mark → read ticks. Same (±5) = no skipping.
   Also turn it exactly 90° by hand: ≈159 ticks (1.77/°) or ≈209 (2.32/°).
5. **Ground-truth test:** robot on 3 tape-measured spots, e.g. (24,24), (48,36), (36,60), heading 0. At each:
   5 s still with turret straight, 5 s turned ~45°. Then `analyze_vision_vs_odom.py` or the `vpose_*` columns
   vs the known spot. Settles the ~5 in y offset, outside-field estimates and turret-angle dependence.
6. Only then: `VISION_POSE_FUSION_ENABLED = true` for a robot test → evidence into PR #8 → `gh pr ready 8`.

## Open questions / decisions (who)
- Reliable turret reference (hard stop, limit switch, turret-side encoder, or zero at INIT only)? → lead.
- Fix turret skipping mechanically if the test shows it → build team / lead.
- Practice-field HIVE layout ≠ manual: the autos may assume the manual; re-check `HiveTagMap` on a competition
  field. → lead.
- Measure far-CELL tag positions (or keep ignoring them). Tag-from-pivot 14.3 in is an estimate.
- `TICKS_PER_DEGREE` (1.77) also sets soft limits: change only with the lead.
- Tell the lead about decision 0004 (draft message was in chat; PR #8 covers it).
- **Protected file:** `biobuzzTeleop.java` was changed (display only: dashboard drawing + `pose.*`) without asking
  first. Flagged in PR #8.
- Local branch `emil/turret-split` is merged (PR #7); clean up with `python3 -I tools/claude/cleanup_merged.py --delete`.

## Robot state
Code on robot: **emil/vision-odom@6c5ba2a (fusion ON)** — newer `c54f1a8` (fusion OFF) not uploaded.
Changed only on the robot, not in code: **Limelight Pipeline 1** — marker size **82.55 mm** (was 165.1),
Full 3D **Yes**, downscale 1.5, camera pose all 0 ("AprilTag size mismatch" warning vs old map is harmless).
Settings were once lost after a power cut: re-check at http://172.29.0.1:5801 (Chrome).

## How to run a test (checklist)
- Turret **centred by hand before INIT**; robot on a known spot (write it down); **don't press gamepad1 START**
  unless the turret is centred (it re-zeroes). Robot 18 in long × 16 in wide → centre is (9, 8) in the corner.
- After: "get the logs", then check `vpose_spread_in` (good < 8), `fuse_rejected`/`fuse_reseeds`,
  `vpose_red_state`/`vpose_blue_state`, POSE_FUSION_TRUSTED / POSE_FILTER_RESEED events, start `tur_ticks`.

## Not recorded anywhere else yet
- Edward's aim: vision re-anchors a saved hive point in odometry coords (`FieldTargetFusion`); while tags are
  visible the motor follows live vision (`visionTargetTicks`), which compensates turning but not driving.
- SOTM plan (after fusion): aim from `fusion` targetTicks while driving; ball-flight lead (needs flight time
  vs distance); RPM from lead distance; turret velocity feedforward from `rateDps`; fire gating. Each flagged.
- Flywheel recovery is a major cause of misses (Emil): feed #8 in `142416` dipped to 2357 RPM, 0.67 s
  recovery; `shot_ready` 1 of 8 feeds. Ideas: hold feed until `shot_ready`; one ball per feed; tune
  `FEED_RECOVERY_POWER_BOOST` (0.15). Emil: note only, no issue (repo has issues disabled). Kalman tuning: σ
  drops to ~0.9 in (correlated frames) → raise `FUSE_VISION_SIGMA_IN` if it reacts too slowly.
- Emil skipped the ODO CALIBRATION test; `YAW_SCALAR` and ticks/mm are factory values. `FAULT_BAD_READ` from the
  Pinpoint ~1–2× per run (caught).
- Limelight: Chrome reaches http://172.29.0.1:5801; FTC Dashboard http://192.168.43.1:8080/dash (robot Wi-Fi).
  Downscale 1 raised latency 63 → 86 ms; kept 1.5.
- Replay page of `150201` (private to Emil): https://claude.ai/artifact/Sspiou4dtDQuyqrWDy1kJB
