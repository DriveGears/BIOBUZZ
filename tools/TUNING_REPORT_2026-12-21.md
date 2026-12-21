# Red TeleOp with one-button moving-shot paths - December 21, 2026

Programmer: Edward. Branch nikitaartsim/turret-tune, base 21193c0 plus local work.
Status: **Edward requests an unfinished branch backup with known check failures retained.
New active range remains unvalidated on the robot; no upload or merge/deployment approval.**
Anti-chatter unchanged. Git history/push result supersedes older publication-status notes.

## Edward's latest physical results and final settings

- Moving-shot angular aiming now seems good in ALL directions, somewhat consistent, per Edward.
  More tuning is needed; no new hit-rate percentage or successful active-range test is claimed.
- Main remaining symptom: RPM stays too HIGH while moving FAR -> CLOSE because range/RPM
  updating is too slow. Prioritize range latency/feed-freeze behavior, not flight time or
  retuning an already calibrated table. Logs must distinguish stale range/target from motor
  spin-down lag before changing gains.
- Edward says the retuned RPM table is now good. Latest source35/45/55/70 ->
  **3000/3000/3150/3325 RPM** (45-inch point was3025 in earlier logs). Preserve this table.
  Current AIM_ANGLE_SCALE=1.02 is also Edward's edit;162905 recorded1.01. Flight400 unchanged.
- Mechanical stops **-390/+330 confirmed checked by Edward**. The old physical recheck task
  is obsolete. Lead-approved pinned-baseline reconciliation and out-of-bounds rear-wrap fixture
  remain separate unresolved checks; do not delete/weaken them or claim approval.
- Updated Python viewer/launcher and Solo/shared-range code are included in the backup.
  Active RPM range remains Solo opt-in, NOT enabled in competition TeleOp/autos. Global pose
  fusion remains OFF; old saved-target/28-inch disagreement and occasional chatter remain open.
- Raw logs/generated binaries/laptop shortcut and redundant private workshop file stay out
  of Git; the private file is retained locally and ignored. Shared guides/handoff are the
  maintained next-session instructions. **IMPORTANT: celebrate.**

Final publication validation against Edward's latest settings: **150/151 Java tests pass**,
only the unchanged rear-wrap regression at line151 fails; zero errors/skips. APK assembly
completes but the combined full build remains FAILED. **73 Python tests**, docs, whitespace
and log-column checks pass. Conventions retain the two existing protected-limit mismatches.
Nothing was disabled/removed/weakened to hide these failures. Backup is NOT merge/deploy approval.

## Latest: new chatter evidence, shared shadow range and CSV desktop controls

Reviewed Edward's Downloads 20261221_162905_teleop_loop.csv/config: 7730 rows, 138.31 s,
dirty 21193c0 build 16:21, normal RedTeleop. It has NO test_range_* or tur_range_* columns,
so it does not validate the new odometry-range implementation. Settings still 400-ms flight,
P .032 / D .003 / static .025 / FF .12, latest table and stops -390/+330; no tuning edits made.

Physical-still windows selected by <=0.5-in X/Y extent and <=2-deg heading extent in 2 s,
auto enabled/no clamp/hard fault. At 40-42 s, actual 82-91 ticks, command 82.65-89.10,
error -7.07..+6.85, power -.410..+.440 with 34 reversals (>0.03 magnitude). At 46-48 s,
actual 80-91, command 81.77-89.69, 34 reversals. These are roughly 8.5 back-and-forth cycles/s,
with command jitter too: not just crossing the 2-tick tolerance. Other windows settle to
one tick (102-104 s). At 136-138 s, larger command/source changes confound a PID-only fit.
Median battery 12.769 V, minimum 9.670 V. Keep motion gains unchanged while collecting
stationary/marked-shot comparisons; no new anti-chatter fix claimed.

Shared range: estimator now updates in turretSubsystem, with tur_range_* CSV columns and
guard settings in ALL turret log/config snapshots. Explicit per-instance opt-in supplies
getShooterDistanceIn and isShotRangeFeedAllowed; Solo uses this shared implementation, not
a second estimator. Default remains shadow/vision RPM. Existing competition TeleOp/autos
remain untouched; asked Edward for Nikita approval before protected feed-guard activation.
Do NOT enable a competition caller without honoring the feed guard. Range/flight/PID/table/
limits are not silently promoted. Shared API tests cover default behavior, instance isolation,
immediate rollback and invalid-range feed permission.

Viewer: Windows native one-file CSV drop into the existing window, Open CSV/Ctrl+O everywhere,
Live robot button, background indexing, latest-request-wins, clean live/replay queue/trail/note
switching and invalid-file recovery. Positional CSV supports shortcut drops. Pending outcomes
prompt before switching; shot notes keep their matching source/file. Native callbacks stay
alive and restore the window procedure on close; no third-party packages or file associations.
Created ignored root BIOBUZZ Pose Viewer.lnk using tools/create_pose_viewer_shortcut.ps1 and
pythonw launcher. Target/arguments/working directory checked. No taskbar settings changed;
manual Pin menu/Explorer drag still require Edward's UI confirmation.

Desktop tests exercise actual hidden Tk windows and a synthetic Unicode WM_DROPFILES message,
not a physical Explorer drag. Invalid/multiple files, corrupt CSV keeping old source, stale
worker rejection, fresh config, live/replay isolation and pending-note cancellation covered.
New replay aliasing displays shared range fields; shot snapshots include range state.
Full procedure/pinning fallback: [viewer guide](POSE_VIEWER.md).

Validation for this update: **65/65 focused Java tests pass** (35 path, 27 range, 3 new shared
API tests) and APK assembly succeeds. The preceding full-suite run on the shared code was
147/148, still only the unchanged rear-wrap failure; focused success does NOT waive that.
**73 Python tests pass** (57 pose/viewer including desktop tests, plus 16 shot-note tests).
Docs, whitespace and log columns pass. Conventions still fail exactly the two pre-existing
stop-baseline mismatches; no guardrails/baselines/tests were weakened. No robot upload.

Next: after reviewed upload, shadow range at rest + empty paths first. If clean, enable active
range in Solo before START, then moving singles toward/away/lateral/diagonal and spaced triples,
with shot notes. Yes, moving shots are next, but this attached old-build log is not a range
acceptance. Full3D remains needed for tag orientation, not a reason to enable global pose fusion.

## Implemented: opt-in odometry RPM range

Edward approved adding range propagation and will supply stationary/shooting evidence before
anti-chatter changes. Operator procedure: [solo test guide](SOLO_MOVING_SHOT_TEST.md).

- Scope: RED Solo Moving Shot Test only. ODOMETRY_RANGE_ENABLED defaults false (SHADOW).
  Set in Dashboard before START; accepted mode is latched and recorded at START. Default
  mode preserves normal RPM/feed behavior and logs an independent range proposal. Active
  mode intentionally changes the RPM distance input; existing competition TeleOp remains
  vision-only. Global pose fusion stays OFF. No flight-time/aim/PID/table/stop edits here.
- Pure OdometryShotRange uses THREE distinct matching trusted direct selected-CELL frames,
  each projected from raw capture-aligned pose and physical bearing/opening range. It does
  NOT copy saved fusion target coordinates or learn range from helper/landmark tags.
- VisionTracker exposes a new accepted direct-frame observation only; turretSubsystem adds
  a read-only sample API and reference epoch on calibration/zero/CELL/alliance/auto-mode/
  odometry-resync resets. No existing turret command or getShooterDistanceIn policy changed.
- Independent anchor is smoothed/gated and propagates with raw odometry through camera/feed
  freezes. Bounds: age2500 ms, center travel36 in, heuristic uncertainty4 in, odometry age100 ms,
  loop150 ms, finite data, pose/heading jumps and reference/geometry-signature changes.
  Low battery/device faults also invalidate the range in this test. All settings recorded.
- Active mode limits RPM-input range transitions to40 in/s before existing shooter distance
  bucket/hysteresis and RPM clamp. Range invalid or handoff >1.5 in blocks forward feed in
  manual AND scripted driving. It returns toward baseline with feed blocked; reverse remains
  available. Existing aim/RPM/bump/path-abort release checks are not bypassed or weakened.
- An indefinitely held A may outlast the 2.5-s anchor lifetime. This correctly blocks feeding;
  release A, let the original300-ms camera freeze clear, reacquire and wait for RPM recovery.
- CSV test_range_* columns show accepted mode, validity, source, reason, baseline/estimated/
  selected range, age, uncertainty budget, residual, confirmation, pre-bucket proposed RPM
  and range feed permission. Actual target remains shoot_target_rpm. DS includes text reasons;
  Advanced viewer adds live/replay comparison fields. Older recordings show UNKNOWN.
- Added27 Java range/feed tests; all27 pass, existing35 path tests pass. Full Java147/148 pass,
  only unchanged rearBearingRepresentationChangeDoesNotCommandAnUnwind fails at line151.
  APK assembly completes; combined full build still FAILS on that known regression. No bypass.
  Python48 pose/viewer tests plus16 shot-note tests pass (64 total); docs/log-column checks pass.
  Conventions retain the two existing protected-stop mismatches; no baseline/guardrail edits.

Next test: charged/check-wiring robot, shadow10-s stationary samples and empty forward/back
then lateral path; inspect matching range at rest and smooth propagation. Only then STOP,
re-INIT and enable active range BEFORE START. Five stationary singles, five per travel direction,
then three spaced balls if singles are consistent; mark outcomes in the viewer and send all
matching files. People clear and STOP ready. This is NOT evidence of improved hit rate yet.
Rollback: range flag false before START, or existing TeleOp. Do not adjust anti-chatter yet.

## Hub review: oscillation and moving range

Retrieved seven December 21 session triples, 152550 through 155923, over USB into
`logs/hub/review-20261221-165056/`. Raw Hub files are unchanged. CSV times below are seconds
from each recorder start, not wall-clock time. No shot-result annotations were supplied;
forward transfer commands are NOT proof of balls fired or hits.

| Evidence | Interpretation / next action |
|---|---|
| 155344 solo, 98.42-100.23 s: shooter range stays 58.403 in and target 3185 RPM; at 99.805 s raw selected-CELL range 36.439 in, geometry valid, same cluster 30 | Confirmed moving-range hold, not just a display problem. Raw camera range is not ground truth, but the RPM input is demonstrably stale during motion. |
| Same run, 110.68-114.66 s: range held 37.782 in for nearly 4 s | Freeze lasts the entire forward-feed hold plus 300 ms after the last feed command, not 300 ms total. Keep camera-vibration protection, but investigate propagating range with odometry during it. |
| 155344 solo, 43-45 s: target around -144 ticks, actual toggles -141/-142; P switches between 0 and about -.07 to -.09 as error crosses 2 ticks, D changes sign | Small stationary controller/deadband chatter is visible, separate from large moving errors. Trial stationary-only settle hysteresis before changing flight time or flywheel PID; no controller edit made. |
| 155923 solo: 797 TARGET_LOST events and 1878 TRACKING_STATE events in 167.63 s; source-switch setpoint steps p95=29.19 ticks | Repeated vision/HOLD/odometry/landmark handoffs can also disturb aim. Logged steps include representation changes, not necessarily physical rotation. Inspect switching continuity and selected-frame validity; do not simply increase camera age limits. |
| Only 17 rows in 155923 have camera staleness >=120 ms; many invisible rows have zero reported tags despite low staleness | Most losses cannot be explained by the stale-result threshold alone. Empty/invalid detections, geometry and CELL selection need to be distinguished. Existing telemetry does not uniquely identify every rejection reason. |
| 153807/154007 report battery minima 7.385/6.533 V; latest 155923 p05=10.112 V | Charge/check battery and connections before more motion or shooter tuning. Do not fit control gains from severe sag. |
| 155344 has six scripted trials: three complete, two operator-canceled, one aborts on unhealthy/stale odometry | The new interface ran; not a blanket physical-safety or moving-shot acceptance. Keep the odometry abort. |

Latest two solo configurations: dirty 21193c0, controls normal-teleop-path-v2,
stops -390/+330, table 35/45/55/70 -> 3000/3025/3150/3325, flight 400 ms,
P .032 / D .003 / static .025 / FF .12, global pose fusion OFF. Preserve Edward's newest edits.
The 152550 testteleop is an older merge-master-odometry-fusion build with a different table
and stops; do not pool it with the newer tuning. Earlier tests used -430/+330.

### Initial proposal (range trial now implemented above; anti-chatter still deferred)

1. Separate two changes: first stationary settle chatter; then moving shooter range. Keep
   current PID/table/400-ms flight baseline, all safety guards and global fusion OFF.
2. For range, start with a shadow-only estimator in the isolated test: seed a field anchor
   from a recent trusted selected-CELL observation and capture-aligned odometry. Use odometry
   deltas to propagate range when the camera is occluded or feed-frozen. Freeze camera
   corrections during feed, NOT the robot's changing distance. This is an intentional change
   to the current vision-only RPM policy, requiring an explicit opt-in test.
3. Preserve the SAME opening/shooter reference as the calibrated RPM table. Do not blindly
   replace getShooterDistanceIn with existing fus_dist_in: learned target memory can drift
   or reseed, and its distance is not independently surveyed truth. Reject stale/uncertain
   anchors, cluster changes, odometry discontinuities and invalid pose/rates. Log validity,
   reason, age, source, propagated range, proposed RPM and actual selected RPM; keep the
   existing fallback and bounded/smoothed RPM changes. Shadow mode must not command motors.
4. Only after a no-shoot comparison, opt in for spaced singles moving toward/away, then
   lateral/diagonal, then multiple spaced balls. Record outcomes in the viewer. A global
   vision-position bias is NOT cured by odometry propagation; known-pose checks remain needed.
5. Future RPM should first account for measured feed-to-release delay and release position.
   Radial robot velocity also affects projectile motion because the ball inherits launch
   motion. Simply evaluating the stationary RPM table at robot position 400 ms in the future
   is not a validated ballistic solution. Flight time alone cannot fix a frozen RPM range.

The preceding Hub analysis was read-only CSV/event/config comparison with stationary windows, source-transition
counts and hold intervals; no optimizer or ball-flight fit. Cannot estimate hit rate or choose
a new flight time from unannotated feed commands/RPM dips. Reproduce the key hold by replaying
155344 at 98-101 s in Advanced mode. That review did not change code; the subsequently approved
range implementation and its new validation are documented above.

## Current settings / ownership

| Setting | Current / action |
|---|---|
| Controls | normal-teleop-path-v2, replaces the initial complex solo UI |
| Alliance/start | RED, confirmed physical odometry reference (56,8,0 deg) |
| Latest local stops | -390/+330 in source and latest solo configs; earlier -430/+330 was separately edited by Edward |
| Existing local RPM table | Edward's ongoing local edits preserved; use actual run-config arrays for comparisons |
| Flight / turret gains | 400 ms / P .032, D .003, tracking FF .12; unchanged |
| Pose fusion | OFF for scripted paths; odometry/prediction/field-velocity conversion ON |
| New path defaults | 24-in per-axis offset, 10 in/s requested, one out-and-back, 0.4-s minimum reversal pause |
| Feeding | Normal A hold/release; NO automatic timed pulses or ball counter |

**IMPORTANT: celebrate** the successful December 20 moving shots. No new tuning optimum is
claimed. Current subsystem/table/limit edits were made separately, not by this feature.
The table changed during development; latest observed source is35/45/55/70 inches ->
3000/3025/3150/3325 RPM, not the initial35/55 ->3000/3125 snapshot. No source table edited here.

## Change / rollback

Edward rejected the earlier trigger chords, separate return action and dry/shoot mode.
Replace that unpublished UI with normal red driving/mechanism button mappings in the isolated
Testing -> RED Solo Moving Shot Test. Competition TeleOp, hardware, safety baselines and
existing team regression tests remain untouched.

- Sticks drive, RT intake toggle, LT flywheel toggle, A feed, X reverse transfer, RB reverse
  intake, Y auto/manual turret, D-pad manual turret, START physical zero while stationary.
- NEW LB starts/cancels one out-and-back; BACK selects forward/back, left/right or diagonal.
  Stick movement cancels automation and takes over immediately; DS STOP stops the OpMode.
- No deadman chord, software dry-run unlock, spinup sequence, automatic shot, separate
  return command or automatic restart. The physical empty-path test remains mandatory.
- At LB, capture pose/heading and path settings. Nearby repeat trials reuse the anchor to
  avoid accumulated endpoint-tolerance creep. Manual driving/cancel resets the anchor.
  Automatic reversal waits for minimum pause AND a stopped chassis, with a settle timeout.
- Preserve finite/pose/rate/device/age/timing/voltage/corridor/heading/speed guards, pose-jump,
  stall and leg timeouts, and individual best-effort shutdown. No guard disabled for green CI.
- A always owns forward feeding. Scripted A holds still require fresh reachable direct red
  auto aim and initial RPM recovery plus the existing bump gate. Normal shot dips do not
  repeatedly chop feed; severe RPM loss or aim loss blocks it. New A presses recheck recovery.
  Disabled shooter/hard faults/clamped auto aim/unsafe RPM block forward feed even manually.
  B cannot override scripted-shot gates; after a path abort, release A to rearm feeding.
- Intake/flywheel toggles stay under normal driver control after path completion/cancel.
  Turn them OFF and wait for coast-down before approaching to load, from the floor only.
- Keep existing viewer/recorder integration: full turret/shooter rows, trial/pattern/leg/
  path state, command/RPM/result, accepted settings and robot-clock note anchors. Legacy
  test_solo_pulses_started now counts feed intervals, not automatic pulses or balls.
- Rollback: select existing TeleOp; no competition behavior was changed.

## Offline validation before Hub review

- Revised controller: **35/35 new tests pass**. Coverage includes all three patterns and
  return legs, repeated anchors, multiple cycles, rotated starts, one-button cancel,
  takeover/no restart, bounds/settings, healthy/stale/nonfinite data, speed/heading/cross-
  track/jump/stall/settling guards, RPM/aim feed gating and abort rearm.
- Full Java: **120/121 pass**, zero errors/skips. Only the pre-existing rear-wrap regression
  fails at line151; initial fixture375.9 ticks is outside current +330. It is not modified,
  skipped or weakened. The initial unpublished 24 UI tests were adapted to the requested
  replacement interface, expanding to35; existing team tests are untouched.
- APK assembly completes; combined full build still exits FAILED on that old test. Focused
  path tests plus APK assembly also pass. Not a clean deployment validation.
- **62 unique Python tests pass** (46 pose-file discovery including17 live tests, plus16
  shot-note tests). Viewer compatibility stays intact.
- Log-column checks pass; conventions retain exactly two protected-stop mismatches
  (-430/+330 vs pinned -270/+690), no new mode-specific lint failures.
- At implementation time there was no robot log; the later Hub review above supersedes that
  status. Simulation uses a simple plant, not measured robot dynamics. Logs show completed
  paths but do not establish physical clearance, successful ball delivery or all-pattern acceptance.

## Exact next physical test / acceptance

Follow [the updated operator guide](SOLO_MOVING_SHOT_TEST.md), not the earlier chord-based
instructions. Correct physical start/zero, clear BOTH legs/firing area, flywheel/intake OFF,
no ball: LB starts, LB cancels; prove stick takeover with clearance; then complete and inspect
one full empty out-and-back. Accept correct direction, bounded actual speed, heading, body
clearance, reversal pause and near-start return, no health faults or unexpected restart.

After normal reviewed deployment, normal LT spins the wheel; LB runs the path; A presses
release the desired balls. Record five singles per direction, then three SPACED A presses.
The endpoint reversal pause is not a loading opportunity. Keep hands out of powered mechanisms.

## Open items

1. Keep Edward's checked stops and local table. Get legitimate lead approval for the outdated
   safety baseline and resolve the old rear-wrap fixture before normal deployment; no bypass.
2. Verify Full 3D persistence/raised-CELL selection, charged battery and wire clearance.
3. Hub review above now covers actual paths; investigate the stale-odometry abort before expanding travel.
4. Preserve flight400/PID initially. Use clean directional aim/RPM/range/speed evidence before
   tuning one value. Multi-ball recovery and radial range policy are separate from flight time.
5. Saved-target drift / old28-inch theory still needs known poses/HIVE states with shooting
   OFF. Global pose fusion remains OFF; direct feed gating does not fix memory/prediction.
6. Baseline continuous-feed freezes RPM range through hold+300ms. The opt-in range experiment
   above propagates during the hold with explicit lifetime/feed guards; use spaced A presses
   first. Competition feed-interlock changes remain outside this isolated test.
7. Viewer rotated footprint, remaining live HIVE fields and audience-wall naming are still
   separate unresolved work. Display geometry is not localization ground truth.
