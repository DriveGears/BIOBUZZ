# Turret and moving-shot review - December 20, 2026

Programmer: Edward. Analysis of supplied recordings, not a new deployment.

## Follow-up publication: unfinished robot snapshot, test deferred by Edward

Edward explicitly requests pushing the remaining robot code now and checking the failing test next session. Include the field-velocity conversion/telemetry, v46/400 ms, current camera/table/checked -350/+290 values, existing local ODO CALIBRATION enablement, and both new Java tests unchanged. Keep the known rear-wrap failure and protected-value mismatches visible; do not change baselines, suppress tests, imply a green build, merge to master or deploy. The private workshop file/raw logs stay local. **IMPORTANT: celebrate** remains part of the handoff.

Fresh follow-up validation: 85/86 Java tests pass, exactly the deferred `rearBearingRepresentationChangeDoesNotCommandAnUnwind` fails, zero errors/skips. Running tests and assembly with Gradle's continue-on-failure retains an overall FAILED result while allowing `assembleDebug` to finish and produce the APK; this is NOT a green build. All 58 Python tests, docs and log-column checks pass; conventions retain exactly two protected-limit failures (-350/+290 versus pinned -270/+690). No source/test/baseline change was made to hide a failure. Snapshot is for backup/review on turret-tune only, not approved for merge or deployment.

Latest confirmation: Edward says current -350/+290 limits have been mechanically checked. The failing rear-wrap regression is assistant-added and was not published in 710f883; its 179-degree/375.9-tick starting fixture predates the current +290 endpoint assumption. It is included unchanged in this follow-up. This is a fixture/range mismatch, not proof of a shooting failure. Preserve the checked limits; lead approval to reconcile the protected baseline is still not recorded. No test or robot behavior changed for this clarification.

## Earlier tools/docs-only save (710f883): IMPORTANT: celebrate

Edward reports Full 3D is now ON after the analyzed run. This camera-only change is not stored in a Git commit and is not yet validated by a fresh log or persistence check. **IMPORTANT: celebrate** the operator-reported above-80% moving-shot milestone, including non-strafing motion. Preserve 400 ms, current table/PID and fusion OFF; follow the [updated handoff](../docs/handoff/nikitaartsim-turret-tune.md) for exact next steps. This publication contains tools/docs only: local robot patches remain excluded because their protected limits and rear-wrap test are unresolved. Raw logs, shot journals and the personal workshop file remain local. No deployment or master push requested.

Publication validation: staged tools/docs plus unchanged committed robot code were checked in a separate detached checkout with matching Git tree, not by suppressing failures in the dirty robot-code workspace. All 58 viewer Python tests and 77 committed Java tests pass (zero failures/errors/skips); APK assembly, conventions, docs, lint-rule fixtures and log-column checks pass, with existing warnings. The initial offline clean build lacked lint-gradle; the normal online Gradle retry downloaded dependencies and passed. Protected baselines/tests were not weakened. Unpublished robot diffs and two new Java tests also have an ignored local backup under `logs/unpublished-robot-backup-20261220-180837/`; originals remain untouched. These passing checks do NOT validate the excluded v46 robot patches or claim an uploaded binary.

## Earlier operator confirmation: Full 3D was OFF

Edward confirms the active camera has 3D disabled. Detection can still look correct because zero roll satisfies the selector's upright test for either CELL; when both qualify, tag count/area wins. Full 3D is therefore required to verify the intended roll-based selection, not a guaranteed cure for target-memory drift. Emil's recorded camera baseline (`docs/handoff/emil-vision-odom.md`, Robot state): pipeline 1, marker 82.55 mm (verify physical tag edge), Full 3D Yes, downscale 1.5, camera robot-pose fields zero. Restore Full 3D in Advanced; preserve working family/exposure/resolution initially, leave point-of-interest offsets zero, and save/export/recheck persistence. Robot-pose extrinsics are not needed for the target-camera roll used here; zeros do NOT calibrate MegaTag robot localization. Java camera height 16 in/pitch 38 degrees are separate, and robot footprint dimensions are not camera offsets. Start a fresh known-pose/physically zeroed test with flywheel/feed OFF, check both visible CELLS and repeat tipping; selection must follow the raised CELL, not merely show detected IDs. Keep global pose fusion OFF, 400 ms/PID/table unchanged. No camera setting changed by this assistant and no robot-code/upload/push changes.

## Saved CELL investigation: 90-200 s takes priority over lead tuning

Viewer purple marker reads `fus_x/fus_y`: the learned field target, NOT the lead-compensated aim point or surveyed HIVE center. At 94.703 s selection changes red cluster 30 -> 34; a target reseed at 94.763 s moves memory by 61.1 in. Direct target last accepted around 109.072 s; landmark-38 continues updating until 139.062 s, when memory reaches (46.706,110.518), then remains unchanged through 200 s. That is 27.66 in from the map's raised red-far TAG centroid (59.25,85.87), not an exact CELL-opening error or proof of the original near/far pose-offset theory. Long off-CELL memory is not normal flight compensation. Odometry fallback really uses this memory; global pose fusion OFF does not disable `ODOMETRY_FUSION_ENABLED` or landmarks.
All 3,546 finite selected-cluster roll samples are exactly 0 degrees, including all 33 in 90-200 s. ClusterCandidate/ClusterSelector use target-camera 3D roll to distinguish raised/lowered CELLS; if both appear upright they select the stronger observation. Zero-only roll plus the 30 -> 34 switch while inferred red state remains NEAR_UP is suspicious for missing/uninformative orientation or a selection/state mismatch, not proof that Limelight 3D is disabled. FIRST verify the pipeline supplies meaningful 3D target-camera orientation and selects the physically raised CELL as each HIVE tips; re-enable 3D if disabled. Then investigate learned landmark offsets/stale-anchor handling with measured poses. Do not snap the marker to the map, increase fusion trust, or tune flight/RPM to hide this. Protected TeleOp edit discussed separately is automatic-feed blocking for unreachable/faulted aim or disabled shooter; not implemented and cannot correct this target-memory issue. No robot-code/upload/push changes.

## Main-run tuning decision: feeding conditions before flight time

Reviewed recovered 163601 (v46/400 ms, unchanged recorded gains/table, fusion applied OFF). Across 5,729 fresh estimates, capture-aligned vision/odometry disagreement is median 3.96 in, p95 19.11 in; 424 logged near/far pairs differ by median 7.49 in, p95 45.46 in. No constant 28-inch split; occasional inconsistent HIVE geometry/state remains. The four early stable inferred blocks are 00,01,11,10, consistent with Edward's physical sequence IF audience UP maps to FAR_UP; verify wall/tag IDs and transition times before treating that correspondence as ground truth. No global fusion-gain or map-sign change justified.
Shooting: 243 forward-feed rows (not a ball count), including 47 clamped rows and 37 with flywheel disabled; no hard-limit faults in this main run. The current gate is bump protection, not a reachability/RPM interlock. Low-note snapshot around 281.03 s: aim error 10.21 degrees, 2914/2979 RPM, speed 43.9 in/s; right-note snapshot around 294.37 s: 2.59 degrees, 2829/2994 RPM, 34.2 in/s. Notes are approximate release estimates; shot-time dips may be consequences, not causes, of firing. Pre-feed medians for the two enabled intervals were already 2957/2976 and 3000/2989 RPM. Do not fit flight time or blame all 165 not-at-speed feed rows on failed spin-up; the flag also resets after target changes and shots.
Settled no-feed operation around 285-293 s gives 3043/3050 RPM, supporting keeping PID/table rather than guessing new defaults. Moving-shot voltage samples fall to about 9.6-10.1 V; repeat on a charged battery and investigate persistent sag. Continuous feed holds range (51.38 in while saved-target range reaches about 35.4); these are different range sources, not surveyed truth. KEEP 400 ms, P/D/FF, table, limits and fusion OFF. Proposed next code change: protected competition-TeleOp automatic-feed interlocks for clamped/faulted aim and disabled flywheel, pending Nikita approval; RPM rearm/continuous-range policy is a separate review, not blindly gating on shot_ready (false throughout these moving feeds). Next physical test: reachable straight passes at 10-15 in/s, singles with release/recovery, then three spaced balls; collect both travel directions and outcomes before a flight-time adjustment. No robot-code/upload/commit/push changes during this analysis.

## Recovered main recording: 20261220_163601

The long run was NOT lost: read-only ADB inspection found its CSV (17,210,337 bytes), config and events still on the connected Control Hub. Copied all three without overwriting local files into `logs/hub/20261220_163601_teleop_*`; originals remain on the robot. Recorder ends normally at 337.158 s with 19,833 rows. All four corner-note and both subsequent shot-note snapshots match this CSV across seven numeric fields (summed rounding residual below 0.002); these are telemetry matches, not exact ball-exit timestamps. This run includes shooter-enable and forward-feed commands, with applied fusion OFF. The two originally supplied 164140/164211 recordings are separate later short runs; their fault/error findings below must NOT be attributed to the recovered main run. Main-run analysis is summarized above; no tuning/upload/commit/push changes.

## Latest: 16:41/16:42 supplied files and physical-state sequence

Edward's physical sequence: (1) both audience UP; (2) red audience UP / blue DOWN; (3) both audience DOWN; (4) red audience DOWN / blue UP. Exact transition times/recording coverage and audience-to-map convention remain unconfirmed. Supplied 164140/164211 CSVs contain only 521/1,551 rows, 8.58/21.84 s, and neither contains shooter-enable or forward-feed commands. Both record v46/400 ms, the same gains/table as 154210, fusion applied OFF, and no turret-zero events. They cannot validate four full states or worse moving shots.
First run: 236 fresh vision estimates, median capture-aligned disagreement 39.39 in; 80 logged near/far pairs have median separation 36.47 in. Second: 432 fresh estimates, median disagreement 69.20 in; starts at -424 ticks versus -350 minimum, hard-limit fault through 13.85 s, then target-clamped through the end. Do not retune flight time or loosen guards from these samples. Both INITs assign odometry (56,8,0 degrees), not independently surveyed physical poses. Check physical starting pose and turret reference after a restart.
Found newer journal `logs/shot_notes/20261220_220153_093927Z_live_shots.jsonl`: four fresh corner marks (recorded as misfeed with flywheel OFF, treat as location notes, not shot outcomes), then low/right notes, none matching these short CSVs. Audience notes have y about 129-133 while code labels audience y=0; confirm actual wall/tag IDs before mapping audience UP to NEAR_UP/FAR_UP. Need the longer matching CSV/config/events and actual state/tip times. Robot size 18 in fore/aft by 16.5 in across is operator-measured; viewer still draws an unrotated 18-inch square. Display-only rotated-footprint update/test approval requested; pose-reference-to-chassis-center offset is not measured. No robot tuning/upload/commit/push changes.

## Latest: 15:42 recording, 28-inch check

`20261220_154210_teleop` confirms v46/400 ms, fusion applied OFF throughout, and table 35/55/75 in -> 3000/2975/3050 RPM. Preserve this successful running setup. Among 4,952 fresh vision frames outside the zeroing-disturbance interval (108.8-122.65 s) and hard-limit faults, capture-aligned vision/odometry disagreement is median 5.25 in, p95 12.37 in; neither is surveyed ground truth.
Same-frame reconstruction using this run's camera/encoder calibration matches logged pose to about 0.001 in on 4,176 complete known-state frames. Across 401 logged near/far pairs outside those exclusions, median separation is 7.34 in; only two are 25-31 in apart, so the old persistent 28-inch split is NOT reproduced. Blue inferred FAR_UP still has median 37.75 in separation (12 pairs), versus 6.54 in for inferred NEAR_UP (92 pairs). Only four tag-angle slots are logged; inferred states are not physical-state ground truth. Map/state/camera geometry remains unresolved. The older analyze_vision_vs_odom.py hardcodes different calibration; do not use its defaults to assess this run.
At the 108.882 s turret-zero event, disagreement jumps from 6.77 to 93.61 in with essentially unchanged odometry; following the 122.516 s zero it falls from 81.47 to 4.44 in. START sets the current physical direction as zero; it does not home. Next: keep fusion OFF, correctly align/zero once with feed/flywheel OFF, record a stationary measured pose, tip only one HIVE at a time, and record actual physical state/tip times. No robot code/tuning/upload/commit/push changes for this review; latest run has no matching new shot journal to independently count accuracy.

## Earlier operator feedback: moving shots above 80% (build now confirmed above)

Edward reports above 80% scoring while moving, including non-strafing motion. No matching
new log/video or shot count reviewed yet; actual running flight time/build remains unconfirmed.
Freeze the successful RUNNING values now. Request its config and Dashboard flight value before
making another default/deployment change; local 400 ms must not be assumed to be the tested
value. Next validate per-ball recovery and spaced/continuous three-ball sequences, then work
on fusion separately. Keep fusion OFF and respect travel/clamp protection. No code change.

## Current local candidate: v46 / 400 ms (Programmer: Edward)

Edward requests applying the next tuning value before repeating the same shooting test.
Changed **SHOT_FLIGHT_TIME_MS 450 -> 400 ms**, rollback **450**; profile
**v46-flight400-trial**. This reduces uncapped flight compensation by about 11%; capped
samples may remain unchanged. The two annotated right misses support this trial, not a
fitted optimum or a proven fix. Repeat the same path/range/table in both travel directions,
record actual speed and per-ball outcomes, and avoid the unreachable sector.

P=0.032, D=0.003, FF=0.12, mechanical lookaheads, RPM table, -350/+290 stops, fusion OFF
and all guards are unchanged. No additional stationary PID change: recent usable holds move
only 0-1 encoder step. Range-freeze and clamped-feeding limitations below are NOT fixed by
this value. No upload/commit/push; protected-baseline approval remains outstanding.

Validation: Java compilation passes; **85/86 unit tests pass**, one fails at
`OdometryVelocityFrameTest.rearBearingRepresentationChangeDoesNotCommandAnUnwind`.
Its initial position is 179 * 2.1 = 375.9 ticks, outside the latest +290 stop, so the first
resolved target clamps instead of remaining within one tick of that out-of-range start.
This is a current-range/test-assumption conflict, not a flight-time assertion. No test or
limit was weakened/changed to pass. Docs/whitespace pass; conventions still reject current
-350/+290 versus the protected -270/+690 baseline. This is NOT a clean deployment validation.

## Latest: 14:45 recording review (Programmer: Edward)

Code: `nikitaartsim/turret-tune@dafccd2`, dirty/local build, recorded build time 15:22,
profile **v45-flight450-trial**, `RedTeleop`. This confirms v45 ran; it does not imply this
assistant uploaded it. Log: `20261220_144504_teleop_loop.csv`, **12,878 rows**, 0.166-239.717 s.
Matching config/events are in Downloads; journal is
`logs/shot_notes/20261220_200412_653192Z_live_shots.jsonl`. All inputs were read without edits.

### Current recorded settings and decision

| Setting | This run / decision |
|---|---|
| Flight time | 450 ms; KEEP as current baseline, not a final fitted time |
| P / D / tracking FF | 0.032 / 0.003 / 0.12; no source change |
| Travel | **-350 / +290 ticks**, also now in source; do NOT restore older limits automatically |
| Table | 30/50/70 in -> 3000/3025/3050 RPM, confirmed in config |
| Field-velocity conversion | ON; all logged rows report conversion and valid rates |
| Applied pose fusion | OFF in every row; keep OFF |

New travel spans 640 ticks, about 304.8 degrees at 2.1 ticks/degree; not a full revolution.
Earlier +750 mechanical confirmation used a different range/zero context and does not
independently verify -350/+290. Asked Edward whether both current endpoints were checked.
Lead approval for the protected baseline remains separate. No travel or safeguard changes.

Edward explicitly reports unannotated shots: **absence of a note is NOT evidence of no shot**.
There are 15 forward-feed command intervals, not 15 proven balls. Use actual feed telemetry
and pre-feed wheel state; RPM dips during a feed can be the CONSEQUENCE of firing. This review
does not diagnose renewed wire rubbing or justify raising shooter gains from note-free dips.

### Nine annotation matches (not measured ball-exit timestamps)

All nine outcome anchors have fresh telemetry, ages about 0.03-0.16 s. Eight are manual-release
estimates; the hit near 166.436 s is observation-only. Eight-value snapshot matches to CSV
differ by <0.002 in the summed logged-rounding residual. Age-corrected laptop/CSV offsets
span about 0.050 s. This supports pairing this journal with this run, not exact ball exits.
Trial/motion/ball/extra-note context remains blank, so individual burst attribution is limited.

| CSV sample s | Outcome | Position error, degrees | Actual / target RPM, approximate | Flight lead, degrees |
|---|---|---|---|---|
| 123.160 | Right | +3.97 | 2957 / 3010 | +29.2 |
| 138.018 | Hit | +2.22 | 2786 / 3018 | +22.3 |
| 151.675 | Right | +1.97 | 2786 / 3025 | +30.0 |
| 161.149 | Low | +5.43 | 2957 / 3018 | +21.3 |
| 166.436 | Hit, observation-only | +4.03 | 2957 / 3013 | +27.7 |
| 200.643 | Hit | -3.24 | 2957 / 3010 | -17.9 |
| 212.303 | Hit | +1.51 | 2786 / 3025 | +30.0 |
| 218.954 | Hit | -5.06 | 2743 / 3013 | -17.5 |
| 227.645 | Low | +5.41 | 2614 / 3030 | +30.0 |

These are **five hits, two right, two low among the annotations**, NOT the whole run's hit
rate. Earlier run had another table/limits and different maneuvers; 5/9 versus 2/9 does not
establish a controlled improvement from 600 -> 450. All note snapshots are fresh here; no
repeat of the previous journal's stale-last-five problem is evident in these anchors.

### Oscillation and prediction

- Logged P-term/error ratios outside the tolerance infer **0.032 throughout the run**;
  no evidence of the proposed 0.028 trial in usable samples. No near-target stall holds and
  no hard-limit faults. Do not say the oscillation was fixed by a P change that never ran.
- After excluding 0.7 s of settling in direct-vision, no-feed, unclamped, low-speed/turn holds:
  24.884-27.665 s has actual 5th-95th percentile **78-79 ticks**, target **80.243-80.882**;
  94.759-96.687 s actual **135-135**, target **133.711-134.281**;
  103.556-106.510 s actual **56-57**, target **56.712-57.748**;
  145.032-147.452 s actual **67-68**, target **68.008-70.285**.
  Useful short holds show about 0-1 encoder step of motion, not sustained large hunting.
  Keep P/D unchanged unless Edward still observes a separate physical oscillation.
- Both right-miss marks have target-line leftward velocity about **+35 in/s**, and lead
  about +29/+30 degrees. With the selected behind-shooter reference, those misses are
  consistent with excessive compensation, but not a fitted flight time: there are tracking
  errors, one RPM-depressed mark and a capped sample. Hits also occur at +30 degrees.
  Most annotated speeds are 30-54 in/s, not the requested 10-15 in/s controlled passes.
  Optional NEXT Dashboard experiment is **450 versus 400 ms**, rollback 450, slow matched
  straight passes at one range/table in BOTH directions. No source change made. Do not fit
  time from capped samples or mix P, RPM table or turning changes into that comparison.

### Concrete range/limit limitations, not a request to disable protections

- **709 clamped rows (~5.5%)**; no hard-limit-fault rows. Some rear bearings simply cannot
  be reached with the current stops. Reorient the chassis to keep the commanded target well
  inside the verified range; do not expand stops or add a blanket 180-degree offset.
- **227.824-228.021 s** has **10 clamped rows with forward feed ON and override OFF**.
  This is 10 telemetry rows, NOT 10 shots. The current bump gate judges position error
  relative to the reachable/clamped command, not whether the physical target is reachable.
  Aim-ready separately rejects clamping but does not fully gate forward feed. A protected
  competition-TeleOp change to prevent this needs lead agreement; it was NOT edited here.
- During the first low-shot feed, filtered shooter range stays **42.665 in** while raw and
  saved-target/odometry ranges change. During 226.82-228.02 s feeding, filtered range stays
  **53.813 in**, while saved-target range changes from about **46.6 -> 29.5 -> 30.8 in**,
  with raw vision falling toward 25 in. Target remains 3030 RPM. Continuous feeding refreshes
  the existing camera-shake freeze every loop, plus 300 ms after feed stops.
- Range freeze is real and relevant to approach/retreat and bursts, but does **not** alone
  prove the low-shot cause: this table's requested-RPM difference over that range is only
  about 30 RPM, not the ~416 RPM dip at the last low mark. The first low feed starts healthy
  (~3043 actual / 3018 target, ready); the last starts around 3000 / 3030. Dips later in a
  feeding interval can follow prior balls. Need exit/video context to attribute them.
- Do NOT simply disable the freeze, feed override, stall guard or stops. For now use separate
  single-ball feed pulses with release/recovery between balls. Continuous radial bursts need
  an explicit range-policy design/test; the current getter intentionally allows selected-tag
  range only, not odometry to alter RPM. A proposed odometry-propagated range would change that
  policy and must preserve camera-rejection protections, validity checks and an explicit rollback.
- Vision/odometry disagreement remains unresolved: inferred states (1,1) median **7.61 in**
  (5331 valid rows); (0,1) median **22.67 in** (60 rows). No surveyed ground truth/physical
  state timeline here. This is not proof of the 28-inch theory or permission to enable fusion.

Conclusion: keep 450/P=0.032 as the working baseline, avoid blind-sector shots, isolate an
optional 400 ms slow A/B, then paced balls before continuous/radial feed work. No robot code,
gain, safety, baseline, test, upload, commit or push changes during this recording review.

## Pre-test preparation (Programmer: Edward)

- Viewer recovery now uses bounded 5-second reads plus a no-telemetry watchdog (status-only
  traffic does not count), closes failed sockets and retries after 1 second. Invalid message
  shapes also retry instead of terminating the reader thread. No motor/control messages added.
- Shot notes have an automatically refreshed red stale/missing/read-error banner and mark
  stale saved outcomes in history. Notes remain append-only, available offline, and on the
  laptop clock. Fresh receipt is NOT proof of exact ball-exit timing or robot-clock alignment.
- Preserved Edward's newer source RPM table: **30/50/70 in -> 3000/3025/3050 RPM**. It differs
  from the recorded baseline and was NOT changed by this assistant. Added telemetry-only
  recording of both arrays to shooter config; replay notes retain them when available.
- Compare flight 600/450 using the SAME stationary-validated table, not the old recording's
  table versus today's different table. The current exact sequence is at the TOP of the
  [branch handoff](../docs/handoff/nikitaartsim-turret-tune.md). No additional robot tuning change.
- Hidden Tk smoke passes live missing/fresh/stale/recovered status, release/result/Undo
  persistence, advanced/simple replay and unchanged input CSV. Temporary notes only.
  Real robot Wi-Fi/reconnect, physical oscillation and moving shots remain unvalidated.
- No protected baseline, competition TeleOp, existing Java test or safeguard edits. No
  upload, commit or push. Laptop viewer updates can be used without a robot upload.
- Final validation: **58 Python tests**, **86 Java tests** (zero failures/errors/skips), Python
  syntax checks, hidden Tk smoke, debug APK build and docs/whitespace checks pass. Convention
  check still fails only the existing protected -160/750 versus -270/690 travel mismatches.

## Earlier local trial: reduce overprediction, not a final tune

Edward reports possible overprediction and asks for actual tuning. Local profile is now
`v45-flight450-trial`: **SHOT_FLIGHT_TIME_MS 600 -> 450**, rollback **600**. This is the ONLY
new behavior change in this follow-up. P/D, feedforward, 80/20 ms mechanical lookahead, travel
limits, lead caps, velocity-frame correction, range table and safeguards are unchanged.
Not uploaded; the recording below still describes v44/600, not a test of v45/450.

Validation: Java unit tests and debug APK build pass; docs/whitespace checks pass. Convention
check still reports only the existing protected travel mismatches (-160/750 versus -270/690).
No baseline or safeguard was changed to pass the gate; lead review remains outstanding.

Additional directional check: projecting body velocity onto the left side of the saved
target line gives median **+28.88 in/s** in the first right-miss feed interval
(30.712-31.572 s) and **-39.74 in/s** in the second left-miss interval (45.033-45.975 s).
With the selected behind-shooter reference, those misses are opposite target-relative motion,
consistent with excessive compensation. This assumes the operator used that reference.
The first interval has median tracking error **0.75 degrees** and actual **2957 RPM** versus
2975 target; the second has **-3.32 degrees** tracking error and only **2700 RPM**, so it is
not a clean ballistic calibration. Instantaneous translation-rate estimates using logged
velocities/bearings/ranges (not controller replay) put median flight lead at roughly
**30 -> 23.71 degrees** and **-29.27 -> -21.95 degrees** for 600 -> 450 ms. This supports
a lower trial, not identification of actual flight time or guaranteed improvement.

Test 450 only after unloaded flywheel/RPM health passes. Use matched, slow straight passes
at roughly 10-15 in/s, one measured range, no deliberate turning, single balls with recovery.
Compare opposite travel directions; record marks and per-ball outcomes. Keep the 30-degree
cap; do not fit time from capped, RPM-deficient, source-jump or poor-tracking ball exits.
If opposite-motion misses shrink without becoming same-motion misses, repeat before keeping
450. If clearly worse, restore 600; do not change P or lead cap simultaneously.

**Oscillation is a separate experiment, NOT fixed by changing flight time:** translation
lead is zero once odometry reports stopped. Keep source P=0.032, D=0.003. If unloaded,
fixed-target hunting remains with healthy mechanics, compare a separate shooter/feed-OFF
Dashboard **POSITION_KP 0.032 -> 0.028** trial (rollback **0.032**), other gains/tolerance
unchanged. This is a conservative hypothesis to reduce P kicks as jitter crosses the 2-tick
boundary, not a fitted gain. Retain only if hunting decreases without worse settling,
persistent error or stall holds; otherwise restore 0.032 and diagnose command jitter versus
motor response. Do not persist this P value or combine its trial with the flight comparison.

## Earlier v44 recorded settings

| Setting | Run-start value |
|---|---|
| Build | `nikitaartsim/turret-tune@dafccd2`, dirty/local build |
| Profile / OpMode | `v44-field-velocity-frame` / `RedTeleop` |
| Travel | -160 / +750 ticks; Edward confirms +750 mechanically checked |
| Field-velocity conversion | ON; applied and motion rates valid in every logged row |
| Applied vision-pose fusion | OFF; never applied in this run |
| Turret P / D / stiction / tolerance | 0.032 / 0.003 / 0.025 / 2 ticks |
| Tracking feedforward / flight time | 0.12 / 600 ms |
| Translation / turn lookahead | 80 / 20 ms |
| Flight-lead cap | 30 degrees |

Config describes run-start settings, not a complete audit of live Dashboard edits.

## Open items and next order

1. Check flywheel load/cable clearance and battery under load before tuning flight or PID.
   Sustained RPM loss is still present away from feeding and initial spin-up.
2. Live viewer stopped receiving fresh telemetry around CSV 85.263 s. Restart it when stale;
   add a separately tested reconnect/watchdog change before relying on live snapshots again.
3. Get a fixed-target stationary sample: 20 s flywheel/feed OFF, then 10 s flywheel ON/feed OFF,
   empty ball path, film the turret, comfortably inside limits. Do not change gains yet.
4. Once RPM/aim are healthy, use slower straight constant-speed single-shot passes in both
   directions, then approach/retreat, then spaced and continuous three-ball tests. Record
   speed/range/ball number/settings and avoid mixing turns into the first comparison.
5. Keep pose fusion OFF. Investigate the 28-inch theory separately with measured robot pose,
   physical HIVE states and a stationary before/after tip test; this run cannot establish it.

## 13:38 recording review (Programmer: Edward)

Code: recorded profile/build above. Changed: none during analysis; no motor-controller patch,
gain change, upload, commit or push. Local protected travel baseline remains a separate review.

Log: `20261220_133806_teleop_loop.csv` in Edward's Downloads, 9,442 rows, timestamps
approximately 0.112-195.53 s (about 195.4 s). Matching config and events were directly readable locally.
Shot journal: `logs/shot_notes/20261220_192118_207308Z_live_shots.jsonl` (18 entries).
Original input files were not modified; no `.aiignore` changes were needed.

### What the telemetry establishes

- **Velocity frame:** 390 moving/low-turn windows (sample every eight rows, centered +/-8-row
  raw-position differences, speed >8 in/s, absolute turn rate <15 deg/s) give median velocity
  mismatch **2.333 in/s** for the converted body velocities versus body-position derivatives,
  compared with **35.344 in/s** if raw field velocities were incorrectly treated as body rates.
  This supports the deployed conversion, not complete moving-shot accuracy.
- **Limits:** zero logged target-clamped or hard-limit-fault rows. This is not proof of full
  mechanical travel. There are 41 near-target stall-hold rows, not a disabled safeguard.
- **RPM:** at **85.195-86.801 s**, after at least 3 s enabled and at least 1 s since actual feed,
  median actual/target RPM is **2314/2975**, commanded power **1.0**, current **5.755 A**,
  shooter battery reading **11.532 V**, median turret position **-137 ticks**. Feed request and
  command are OFF. Another qualifying interval **46.986-48.213 s** has **2486/2975 RPM**,
  power **1.0**, current **4.712 A**, battery **10.247 V**. These are not simply ball-exit dips
  or immediate spin-up. They do not establish whether cable drag, another load, electrical
  supply or another hardware issue caused the deficit; do not compensate with flight time.
- **Stationary aim:** at **181.184-183.308 s**, 5th-to-95th percentile actual encoder position
  is **448-448 ticks**, while command is **448.154-448.857**. At **188.950-190.313 s**, actual
  ranges **483-485** and command **481.441-483.668**, median absolute error **1.869 ticks**.
  Command jitter crosses the 2-tick control boundary and damping sometimes opposes recent
  motion. A different stationary interval, **150.308-151.949 s**, has median absolute error
  **4 ticks** and includes a near-target stall hold. This is intermittent jitter/load evidence,
  not proof of sustained fixed-command oscillation or grounds to remove damping/guards.
- **Test coverage:** the initial ~5 s hold has no acquired target; it is not the requested
  20 s stationary auto-aim baseline. Subsequent useful stationary holds are short.
- **Flight:** manual marks for the first two directional misses fall in feeding windows with
  median flight lead at **+30/-30 degrees** near the marks. Increasing 600 ms alone cannot
  increase a lead already at the cap. Do not raise the cap from this mixed-speed/turning run.
- **Localization:** valid frames with inferred HIVE states `(1,1)` have median vision/odometry
  disagreement **1.93 in** (4,165 rows). `(0,1)` has median **17.05 in**, 95th percentile
  **29.24 in** (78 rows). Physical states/ground truth were not recorded; selection, position
  and visibility also changed. This does not prove the proposed 28-inch map/state offset.

### Shot notes and timing limitations

Nine operator outcomes: **4 right, 2 left, 1 short, 2 hit**. Trial/motion/ball/note fields are
blank; left/right reference is behind the shooter looking toward the target.

The first four release-mark snapshots are fresh and jointly match CSV samples at
**31.225, 45.433, 59.444, 78.017 s** (outcomes right, left, short, hit). Their laptop/CSV
offset estimates, corrected for telemetry age, span about **0.050 s**. These are telemetry
sample matches, NOT measured ball exits: the fourth mark precedes the next logged feed
interval (79.854 s) by roughly 1.7 s after age correction.

The last five marks have stale telemetry ages about **13, 28, 39, 59, 83 s**, all retaining
the same last sample at **85.263 s**. Their manual outcomes and click times are still useful;
never assign all five shots to that stale snapshot. Relative laptop timing can estimate
later run intervals if this is one continuous session, but needs video/operator confirmation
for individual ball exits, especially bursts. No journal entries were erased or rewritten.

Conclusion: keep the velocity-frame correction pending controlled aiming validation; do not
guess an oscillation PID fix or tune flight time around saturated RPM/lead. Fix the evidence
and health issues first, then change one tuning value per comparison. No new robot run done.

Lesson: missing attachments can be read from their local paths; a saved live shot note can
remain valid as an observation even when its attached telemetry is stale.
