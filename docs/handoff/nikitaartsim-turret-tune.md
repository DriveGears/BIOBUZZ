# Handoff: nikitaartsim/turret-tune
Updated: 2026-12-21 by Edward (with Codex).

## Edward's end-of-session handoff / requested branch backup

**IMPORTANT: celebrate.** Edward reports shoot-on-the-move now works in ALL directions,
somewhat consistently. Angular aiming seems good; the priority is RPM/range responsiveness,
not another flight-time or flywheel PID retune. Range still NEEDS TUNING: moving from far
to close leaves RPM higher than it should be because the range/RPM request updates too slowly.
This is Edward's physical observation, not a measured hit-rate claim or proof of the new range trial.

Edward retuned the shooter table and says it is good now. Current source:
35/45/55/70 inches -> **3000/3000/3150/3325 RPM**. Earlier logs used3025 at45; do not confuse
them with this latest table or revert the new table to compensate for a stale range input.
Current AIM_ANGLE_SCALE is **1.02**, separately edited by Edward (attached162905 config was1.01).
Flight400 ms and controller gains remain unchanged by the range/viewer work.

**Edward confirms the mechanical limits -390/+330 are checked.** The old "verify with Nikita"
physical-limit reminder is outdated; do not ask Edward to remeasure them as an uncompleted task.
Separate unresolved administrative/code checks: pinned safety baseline still-270/+690 requires
legitimate lead-approved update; rear-wrap regression starts375.9 ticks outside+330. Neither
test nor baseline was weakened/removed, and lead approval is not claimed.

Included in requested backup: shared guarded range estimator/shadow logs, explicit Solo active
trial and normal red one-button paths, new tests, Edward's RPM/aim/limit edits, Python Advanced
CSV drop/Open CSV/Live switching/launcher/shot-note updates, team operator guides and this handoff.
Shared range records in all turret logs, but **active RPM propagation is still Solo-only opt-in**.
Competition TeleOp/autos were NOT changed; approved feed-guard wiring remains outstanding.
No robot upload, master push, PR approval or deployment-readiness claim.

Exclude raw logs, generated APKs/cache, the laptop .lnk and private workshop runbook from Git.
The private runbook is now redundant with the maintained team handoff/report/solo/viewer guides;
keep it locally ignored rather than publishing or deleting it without another request.

Next session:
1. Use charged battery/check wire clearance. With the reviewed code installed, record a short
   stationary/empty-path shadow comparison first; older normal TeleOp logs lack new range fields.
2. In Solo, opt in BEFORE START. Record far->close and close->far singles at the same modest
   speed, then sideways/diagonal; mark outcomes and keep the retuned table/400-ms flight fixed.
3. Compare raw/filtered/propagated/selected range, target/actual RPM, freeze, feed and odometry
   validity. Stale selected range, stale commanded RPM and slow actual spin-down are different
   problems. Tune only the demonstrated delay/source; do not guess a new table/PID.
4. After singles pass, three spaced balls while moving. Long holds may expire the2.5-s range
   anchor and correctly block feed; release/reacquire rather than bypassing the guard.
5. Occasional stationary chatter remains open (command jitter plus motor motion in162905).
   Global pose fusion remains OFF; saved-target drift/old28-inch issue is not resolved.
6. Confirm real Explorer drop and taskbar-pinned relaunch manually; synthetic OS-drop tests pass.

Publication is an unfinished student-branch backup at Edward's explicit request, with known
failures retained visibly. Use Git history/push result for publication status, not older
"no commit/push" statements in historical sections below.

Fresh publication checks: **150/151 Java pass**, only unchanged rear-wrap failure at line151,
zero errors/skips. APK assembles but the combined build FAILS on that test. **73 Python tests
pass**; docs/log-column/whitespace checks pass. Conventions retain exactly the two existing
protected-limit mismatches. No tests/limits/baselines/checks were weakened to publish this backup.

## Latest: shared range shadow + drag/open CSV + new chatter log

20261221_162905 normal RedTeleop log:138.31 s,7730 rows, build16:21 BEFORE range changes;
no range-trial columns. At40-50 s physically still, turret hunts roughly8.5 cycles/s with
actual up to11-tick extent AND command jitter, while other windows settle to one tick.
Not enough to call it only a2-tick deadband problem. No anti-chatter/PID/flight/table/stop edit.
See [report](../../tools/TUNING_REPORT_2026-12-21.md) for exact windows. Moving-shot tests next
after reviewed deployment/shadow comparison, not evidence that active range already works.

Estimator moved into turretSubsystem for ALL turret log/config snapshots: tur_range_*.
Default still shadow/vision RPM; per-instance active mode remains ONLY in Solo, with the
existing feed block. Shared getter/feed API and safety behavior tested; competition TeleOp/
autos untouched. Requested confirmation of Nikita approval before protected feed-guard wiring;
do not silently enable active RPM in all competition modes without those guards.

Viewer now accepts ONE CSV dropped into its Windows window, Open CSV/Ctrl+O, positional CSV
on launcher, and Live robot to return. Background indexing and isolated queues prevent mixed
live/replay state; corrupt files preserve old source; pending shot outcomes prompt. Matching
config/notes reset per recording. Added shared-range replay/shot-note snapshot compatibility.
Ignored root BIOBUZZ Pose Viewer.lnk created; recreator tools/create_pose_viewer_shortcut.ps1.
Double-click it, then drop a CSV. Taskbar pinning is manual/not yet verified; use the shortcut
Pin menu if offered and verify reopening. No file associations/taskbar/Start-menu changes.
[Viewer instructions](../../tools/POSE_VIEWER.md). No commit/push/robot upload.

Latest validation: 65/65 focused Java (35 path + 27 range + 3 shared API) pass and APK assembles.
Full shared-code run before adding the three API tests was147/148, only old rear-wrap failure;
it is NOT waived. 73 Python tests pass; docs/whitespace/log schema pass; two existing stop
baseline mismatches remain. Hidden-window/synthetic OS-drop tests pass; real Explorer drop
and taskbar-pinned relaunch still need Edward's confirmation. Approval question remains open.

## NEW: approved odometry-range trial implemented, not uploaded

Edward requested range propagation; anti-chatter stays unchanged until new evidence.
**Testing -> RED Solo Moving Shot Test ONLY**, Dashboard ODOMETRY_RANGE_ENABLED=false
defaults to SHADOW: original RPM/feed behavior plus logged proposed range. Set true BEFORE
START to opt in; mode is latched/recorded at START. STOP/re-INIT false to roll back.
Normal competition TeleOp/global pose fusion/PID/flight400/table/checked stops unchanged.

Independent direct-CELL anchor needs three matching distinct accepted frames from raw
capture-aligned odometry. No helper/landmark/saved-memory coordinates become RPM range.
During feed, camera corrections stay frozen but odometry moves range. Age2.5 s, travel36 in,
heuristic drift budget4 in, odometry age100 ms, loop/jump/finite/device/battery/CELL/reference/
calibration guards apply. Active range slews40 in/s before existing bucket/hysteresis/clamp.
Invalid range or >1.5-in handoff blocks forward feeding even manually; all original feed/path/
abort-release guards remain. Long A holds can expire the anchor: release, reacquire, recover.

New test_range_* CSV fields plus Advanced live/replay and DS show baseline/proposed/used range,
mode/validity/age/reason/RPM proposal. Actual shoot_target_rpm remains authoritative.
[Exact test steps](../../tools/SOLO_MOVING_SHOT_TEST.md): charged battery/wiring/clearance,
shadow stationary10 s + empty paths first; then active stationary singles, approach/retreat,
lateral/diagonal singles, three spaced balls only after singles pass. Mark every outcome;
send CSV/config/events/shots JSONL. No success claim until those robot logs exist.

Validation:27/27 new range tests and35/35 path tests pass; full147/148 Java pass, unchanged
rear-wrap fixture still fails line151. APK assembles but full build remains FAILED.
64 Python tests, docs/log columns pass; two existing protected-stop mismatches remain.
No guards/tests/baselines weakened; no commit/push/upload performed.

## Latest: Hub review, stationary chatter and range hold

Seven recent Hub sessions copied read-only to `logs/hub/review-20261221-165056/`;
see [today's report](../../tools/TUNING_REPORT_2026-12-21.md) for times and evidence.
normal-teleop-path-v2 HAS run on the robot. In 155344, three of six scripted trials complete,
two are operator-canceled, one aborts on unhealthy/stale odometry. Keep that guard.
No shot-result annotations: transfer commands/RPM dips cannot establish ball count or hit rate.

- Confirmed stale shooter range: 155344 at 98.42-100.23 s holds 58.403 in/3185 RPM,
  while valid same-CELL raw range reaches 36.439 in. Another hold lasts nearly 4 s.
  Existing protection freezes through ALL forward feeding plus 300 ms afterward.
- Small stationary chatter: same run 43-45 s toggles -141/-142 ticks around a roughly -144
  target; P/deadband and damping switch near 2-tick tolerance. Propose stationary settle
  hysteresis as a separate test, not an unsupported PID/flight-time retune.
- Latest 155923 has 797 target-loss and 1878 tracking-state events in 167.63 s, with source-switch
  target-step p95=29.19 ticks. Need source continuity/selection diagnosis too. Most losses
  are not stale-result timeouts; do not relax freshness/geometry checks to hide them.
- Proposed next range experiment: opt-in SHADOW estimator using a trusted selected-CELL
  anchor plus capture-aligned odometry deltas, including during feed freeze. Same reference
  as RPM calibration, age/uncertainty/cluster/pose guards. Do not blindly use saved fus_dist_in
  or enable global pose fusion; saved target drift is unresolved. Then explicitly approve
  an active A/B range test. Release-delay/radial-velocity compensation comes afterward.
- Early sessions report 6.5-7.4 V: charge/check battery/connections before further tuning.
  Latest source/config stops are now -390/+330, not the earlier -430/+330; preserve Edward's
  changes. Latest table 35/45/55/70 -> 3000/3025/3150/3325, flight 400 and gains unchanged.

Only notes updated in this review: no tuning/code change, commit, push or robot install.
The earlier "no robot test yet" statements below describe initial offline validation only.

## Current session: normal red controls + one-button paths

Edward rejected the initial complex controls. Current unpublished version is
**normal-teleop-path-v2** in Testing -> RED Solo Moving Shot Test.
Normal sticks/RT/LT/A/X/RB/Y/D-pad/START mappings; **LB starts/cancels one out-and-back**,
**BACK cycles forward/back, left/right, diagonal**. A still owns shooting; LB alone never
feeds. Sticks take over. No trigger chord, software dry/shoot unlock, automatic feed or
separate return button. Automatic reversal pauses until stopped; no automatic restart.
Physical empty-path/cancel/takeover checks are still mandatory. Intake/flywheel retain
their normal toggles after completion/cancel: turn them OFF before approaching to load.

Full health/corridor/time/voltage guards and scripted feed checks remain. Current pose/heading
anchors the first path; nearby repeats retain the anchor until manual driving/cancel.
No competition OpMode/subsystem edits by this feature. Exact current controls and procedure:
[solo guide](../../tools/SOLO_MOVING_SHOT_TEST.md);
[today's report](../../tools/TUNING_REPORT_2026-12-21.md).
Ignore the earlier chord-based chat instructions.

Existing local edits observed/preserved, not made here: checked **-430/+330** stops and
Edward's ongoing RPM-table edits. Latest observed source:35/45/55/70 ->3000/3025/3150/3325;
not the initial35/55 ->3000/3125 snapshot. Edward confirms mechanical checks; preserve his edits.
Confirmed physical INIT pose remains RED (56,8,0 deg). Flight400/PID/FF/global fusion OFF
unchanged. Do NOT delete CI checks; Nikita approves the outdated stop baseline update.
No commit/push/revert/upload. Branch base remains21193c0; the earlier take-back request was
not executed. Existing rear-wrap fixture starts375.9 > +330 and still fails.

Evidence: **35/35 new Java tests pass,120/121 full Java pass**, one pre-existing failure,
zero errors/skips. APK assembly completes but combined full build FAILS on that test.
62 unique Python tests and log columns pass; conventions retain exactly two stop mismatches.
No robot test yet; simulation is not a physical safety proof. **IMPORTANT: celebrate.**

## December 20 publication status (historical)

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

**December 21 current priority:** legitimately resolve deployment checks, verify Full3D/
raised red CELL, physical start/zero and BOTH-leg clearance. No ball, intake/flywheel OFF:
tap LB to start, tap again to cancel, test stick takeover with clearance, then complete
one empty out-and-back. After that, LT spins flywheel, LB moves, A feeds as normal; label
singles both ways, then three SPACED A presses. Toggles stay on until the driver turns
them off: stop mechanisms/coast before loading. Keep pose fusion OFF/flight400. Send
CSV/config/events and viewer JSONL. See current guide; no speculative tuning change.

### December 20 background checklist (old source values are historical)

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

- Edward confirms mechanical limit checks; December 21 local values are now -430/+330.
  Full local validation still differs from pinned -270/+690; lead baseline approval is not yet recorded.
  Preserve the checked limits; never expand stops or change the baseline just to pass a check.
- December 20 Java result was 85/86 passing; current full result is 120/121 with35 new path tests passing. The new rear-wrap test starts at 375.9 ticks,
  outside the December 20 +290 and December 21 +330 endpoint. Edward asked to defer it. Before any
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

December 20 recorded values: limits -350/+290 (December 21 LOCAL now -430/+330), 2.10 ticks/degree, camera height 16 in and
upward pitch 38 degrees, global pose fusion OFF. Saved-CELL odometry fallback and landmark
assistance remain ON; do not confuse these with applied global pose corrections.

Changed only on the robot, not in code: Edward reports Full 3D ON after the analyzed run.
No new post-enable accuracy/persistence evidence yet. No upload or master push in this session.

## Not recorded anywhere else yet

**IMPORTANT: celebrate.** The next session is refinement and verification, not rebuilding
shoot-on-the-move from scratch. See today's report for detailed measurements and caveats.
