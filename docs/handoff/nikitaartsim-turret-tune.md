# Handoff: nikitaartsim/turret-tune
Updated: 2026-12-20 by Edward (with Codex).

**IMPORTANT: celebrate.** Shooting while moving is working, including non-strafing motion;
Edward reports above 80% scoring on the successful setup. This is a real milestone, not a
counted acceptance test or proof that fusion/multiple-ball shooting is finished.

## Publication status: unfinished robot-code snapshot

Edward explicitly requests publishing the remaining code now and deferring the failing test
until next session. This follow-up includes the robot patches, both new Java tests unchanged,
and the existing local enablement of ODO CALIBRATION. The known test failure and protected-limit
mismatches remain visible; no checks/baselines are disabled or changed. This is a branch backup
for continued work, NOT ready for merge or deployment. No master push or robot upload.

Fresh validation: APK assembly completes, but the combined build remains FAILED: 85/86 Java
tests pass, one deferred rear-wrap failure, zero errors/skips. All 58 Python tests, docs and
log columns pass. Conventions still fail on the two pinned-limit mismatches. These failures
are retained for next session, not waived as deployment approval.

## Goal

Preserve the successful moving-shot setup, verify raised-CELL selection with Full 3D restored,
then resolve saved-target drift, feed/recovery behavior and reliable moving multi-ball shots.

## Done (with evidence)

- Viewer/tools: Simple/Advanced modes, tag/state overlays, saved/actual/commanded aim rays,
  legend, formatted telemetry, RPM percentage bar, replay slider/speeds and shot-note JSONL.
  Notes do not modify raw CSVs or detect/count ball exits. Five-second telemetry watchdog,
  reconnect attempts and stale-note warnings have offline tests; live recovery is not proven.
  See [viewer instructions](../../tools/POSE_VIEWER.md).
- Robot work in this follow-up snapshot: field-to-body velocity conversion with rollback flag/telemetry, flight
  trial 600 -> 450 -> 400 ms, and recording of shooter-table arrays. Preserve current local
  values; the earlier tools/docs commit 710f883 did not include these patches.
- Recorded running setup: `20261220_154210` and recovered `20261220_163601` confirm dirty/local
  `v46-flight400-trial`, flight 400 ms, P=0.032/D=0.003/tracking FF=0.12, field-velocity conversion
  ON, global pose fusion OFF, and table 35/55/75 in -> 3000/2975/3050 RPM. Not a fitted optimum.
- Recovered the missing main run directly from the connected Control Hub into ignored local
  `logs/hub/20261220_163601_teleop_*`: 337.158 s, 19,833 rows, 17 MB CSV plus config/events.
  Originals remain on the Hub. Four corner notes and two shot-note snapshots match it;
  laptop timestamps/manual release estimates are not exact ball-exit times. The supplied
  164140/164211 files are later 8.6/21.8-second sessions, NOT the main test.
- Main-run vision/odometry disagreement: 5,729 fresh estimates, median 3.96 in, p95 19.11 in.
  Logged near/far estimates differ by median 7.49 in, with large outliers: not a constant
  28-inch split, but NOT fusion-ready or independently surveyed absolute accuracy.
- Saved-target problem confirmed: selected red cluster 30 -> 34 at 94.703 s; subsequent
  reseed moves memory 61.1 in. Direct observation last accepted near 109.072 s, landmarks
  update until 139.062 s, then memory stays at (46.706,110.518) through 200 s. The purple marker
  is learned target memory, not flight lead. Odometry fallback actually uses it even while
  GLOBAL pose fusion is OFF. See [measured analysis](../../tools/TUNING_REPORT_2026-12-20.md).
- All 3,546 recorded selected-CELL rolls were exactly zero. Edward first confirmed Full 3D
  was OFF and now reports it is ON. This is camera-only configuration, not a Java/Git change;
  correct selection, persistence and a fresh post-enable log are still unverified.
- Main-run feeding: 47 clamped and 37 flywheel-disabled feed-command samples; these are not
  ball counts. No hard-limit faults in this main run. Shot-time RPM dips can follow a ball;
  pre-feed RPM was close to target in the two enabled intervals. Do not blindly retune PID.
  Voltage samples fall to about 9.6-10.1 V during moving shots; repeat on a charged battery.
- Edward identified the earlier severe RPM-collapse cause as a wire rubbing the flywheel.
  Keep checking clearance across the CURRENT travel range, rather than assuming every RPM
  dip is renewed rubbing. Useful settled holds in recent logs move only 0-1 encoder step;
  intermittent physical oscillation is not claimed fixed by a new PID change.

## Next step (exact)

1. **IMPORTANT: celebrate**, then preserve the 400 ms/table/PID setup. No more speculative
   flight/PID changes before the camera/target-memory check.
2. Verify active Limelight pipeline 1 has Full 3D ON. Emil's baseline was marker 82.55 mm
   (verify physical tag edge), downscale 1.5, camera robot-pose fields zero. Leave working
   resolution/exposure initially and point-of-interest offsets zero. Robot-pose zeros do NOT
   calibrate MegaTag; current selection uses per-tag camera-relative orientation. Do not put
   the robot footprint into camera-offset fields. Save/export and verify persistence.
3. Fresh TeleOp at its actual configured start pose; flywheel/feed OFF, hands clear, STOP
   ready. Verify physical forward turret zero and current safe endpoints before auto aiming.
   START sets the current physical direction as zero; it does not home the turret.
4. Tip one HIVE at a time and verify the selected group belongs to the physically raised
   CELL, including when both groups are visible. Selected roll can stay near zero; it is the
   REJECTED/lowered CELL that must not qualify. Record actual states/tip times and a new
   CSV/config/events set. Watch whether saved target stays near the CELL after changing view.
5. Investigate remaining landmark-offset/stale-target drift with measured poses. Do not snap
   memory to an unverified map or increase fusion trust to hide errors. Keep global pose
   fusion OFF. Pose fusion and saved-CELL/odometry fallback are separate features.
6. Get Nikita's approval before the proposed protected competition-TeleOp automatic-feed
   interlocks for unreachable/faulted aim or disabled flywheel. NOT implemented. The current
   bump gate is not a precision/recovery gate; do not blindly gate on `shot_ready`, which was
   false during all main-run moving feeds. Review recovery policy separately.
7. Once selection/memory and feed conditions are understood, use a charged battery and
   reachable 10-15 in/s straight passes, single balls with feed release and RPM recovery,
   both travel directions. Label every distinguishable outcome. Only then adjust flight
   time from consistent directional errors; then three SPACED balls, continuous bursts last.
   Never feed clamped; rotate the chassis. Continuous feed freezes RPM range throughout the
   feed plus 300 ms: radial/approach/retreat bursts need a separate guarded range policy.

## Open questions / blockers

- Edward now confirms current -350/+290 limits have been mechanically checked. Full local
  validation still differs from pinned -270/+690; lead baseline approval is not yet recorded.
  Preserve the checked limits; never expand stops or change the baseline just to pass a check.
- Latest local Java result was 85/86 passing. The new rear-wrap test starts at 375.9 ticks,
  outside the current +290 endpoint. Edward asks to defer it until next session. Before any
  merge/deployment, resolve the range/test-assumption conflict legitimately;
  no test removal, skipping, weakening or automatic restoration of old stops.
  This assistant-added regression was not in qualifier code or 710f883; it is included unchanged now.
- Tools/docs publication passes 58 Python tests, 77 unchanged committed Java tests, APK build,
  conventions/docs/lint-fixture/log-column checks in an exact staged-scope detached checkout.
  Those earlier tools/docs checks do NOT validate this unfinished v46 snapshot. Robot edits,
  both new Java tests and the OdometryCalibration enablement are included now, with an older
  local backup under ignored `logs/unpublished-robot-backup-20261220-180837/`. No deploy requested.
- Audience-corner notes have y about 129-133 while the map labels audience y=0. Confirm wall
  names/tag IDs and measured center/heading before ranking raw/fused/vision absolute accuracy.
  Practice map differs from official layout; far-side order/geometry still needs surveying.
- Main-run low/right notes also contain tracking error/RPM recovery/range-freeze effects:
  not enough clean scored evidence to fit another flight time or RPM table.
- Advanced LIVE overlays need additional protected TeleOp telemetry publishing; absent data
  stays UNKNOWN. CSV replay has more fields. Laptop note clocks remain unsynchronized.
- Robot footprint measured 18 in fore/aft x 16.5 in across. Current viewer is still an
  unrotated 18-inch square; rotated-footprint update/geometry tests and reference-center offset
  remain pending. Display dimensions alone cannot improve localization measurements.
- Raw logs, notes JSONL and Edward's personal workshop file remain local, not in Git.

## Robot state

Latest reviewed installed-build evidence: main-run config `nikitaartsim/turret-tune@dafccd2`,
dirty/local, build time 2026-12-20 16:53, v46/400 ms. This is log evidence, not a fresh install
or a claim that either new branch commit represents an installed robot binary.

Current local/recorded values: limits -350/+290, 2.10 ticks/degree, camera height 16 in and
upward pitch 38 degrees, global pose fusion OFF. Saved-CELL odometry fallback and landmark
assistance remain ON; do not confuse these with applied global pose corrections.

Changed only on the robot, not in code: Edward reports Full 3D ON after the analyzed run.
No new post-enable accuracy/persistence evidence yet. No upload or master push in this session.

## Not recorded anywhere else yet

**IMPORTANT: celebrate.** The next session is refinement and verification, not rebuilding
shoot-on-the-move from scratch. See today's report for detailed measurements and caveats.
