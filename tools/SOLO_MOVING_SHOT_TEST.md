# Edward's red TeleOp with one-button paths

Programmer: Edward. December 21, 2026, controls version **normal-teleop-path-v2**.
This replaces the earlier complicated solo-test instructions. Hub logs confirm the path UI ran;
the NEW odometry-range trial is **not robot-tested or uploaded by this change**. Competition
TeleOp, shooter/turret gains, tables, anti-chatter behavior and checked stops are untouched.

## NEW: odometry-range comparison and shooting trial

The estimator now lives in turretSubsystem, so all turret logs include tur_range_* shadow
comparisons. Only **Testing -> RED Solo Moving Shot Test** currently opts in to active RPM
range and enforces its feed guard; competition activation awaits Nikita's approval for the
protected OpMode wiring. Normal competition TeleOp still uses its original vision-only range.
Global pose fusion remains OFF. This estimates
current range, NOT future ballistics or a new flight time. Existing target memory/landmarks do
not seed this independent range estimator.

After reviewed deployment, use a charged battery, checked wiring/clearance, correct physical
start and turret zero. Keep people clear of both legs and the firing area, with DS STOP ready.

| Step | Exactly what Edward does |
|---|---|
| 1. Shadow comparison | INIT RED Solo Moving Shot Test. In FTC Dashboard -> SoloMovingShotTest, leave ODOMETRY_RANGE_ENABLED=false. START latches this choice. Shadow logs the proposed range/RPM but normal range still controls the shooter. |
| 2. Stationary sample | Flywheel/intake OFF, auto aim ON: stay still facing the red CELL for 10 seconds. Repeat at another distance/angle. This captures anti-chatter evidence without changing the controller. |
| 3. No-shoot movement | Run one empty, clear forward/back path with LB, then one left/right path selected with BACK. Check DS Range vision / odo / used and Advanced viewer Odo estimate / used. Odo range should change smoothly with travel, agree near rest, and not jump to another CELL. STOP and send the log before enabling active mode if these disagree. |
| 4. Active range trial | STOP, INIT again; set ODOMETRY_RANGE_ENABLED=true BEFORE START. Confirm DS says ACTIVE after START. This mode changes RPM with current odometry-propagated range, including during feeding. Changing the Dashboard flag AFTER START does not switch this run. |
| 5. Shooting samples | LT toggles flywheel, RT intake, A feeds as before. Start with five stationary singles, then five singles each approaching/receding at the same modest speed, then lateral/diagonal. After singles are consistent, try three spaced A presses while moving. Do not start with a continuous burst. Mark every outcome in the viewer, including direction and ball number. |
| 6. Return evidence / rollback | DS STOP; send loop CSV, config, events and viewer shots JSONL. For rollback, INIT with the range flag false before START, or select existing TeleOp. Do not alter flight400, PID/table or geometry during this comparison. |

The mode requires three distinct consistent trusted direct-CELL frames with capture-aligned
raw odometry. During feed, camera corrections stay frozen but robot motion changes range.
An anchor expires after 2.5 seconds without a correction or 36 inches traveled; drift budget,
pose/rate/freshness, clock/jump, CELL/reference/calibration-change and low-battery guards apply.
The displayed drift budget is a conservative model, NOT measured accuracy.

In ACTIVE mode, range transitions are limited to 40 in/s before the existing shooter bucket/
hysteresis and RPM clamp. Forward feed blocks when range is invalid or the handoff differs
by more than 1.5 inches; DS explains the block. Original aim/RPM/path/bump/abort checks remain,
including the need to release A after a path abort. Reverse transfer is still available.
On invalidation the RPM input returns toward the baseline while forward feed stays blocked.
Long continuous holds may therefore stop feeding until direct vision can reseed: release A,
let the 300-ms camera protection clear, and wait for valid range/recovered RPM. Do not bypass it.

New CSV fields are test_range_*: enabled, valid, used, reason code, baseline/estimated/selected
range, anchor age, drift budget, residual, pending frames, pre-bucket proposed RPM and range-feed
permission. Existing shoot_target_rpm remains the actual commanded RPM. Reason codes are
0 confirming, 1 vision correction, 2 propagated, 3 odometry invalid, 4 clock invalid, 5 pose jump,
6 expired/no anchor, 7 range invalid. Advanced live/replay shows mode, estimate/used and age;
DS shows the text reason. Old logs correctly show UNKNOWN for new fields.

## Controls

Driver Station: **Testing -> RED Solo Moving Shot Test**.

| Control | Action |
|---|---|
| Left stick / right stick X | Normal robot-centric drive / turn. Moving either stick cancels the scripted path and gives manual control. |
| RT tap | Normal intake ON/OFF toggle. |
| LT tap | Normal flywheel ON/OFF toggle; no holding or arming chord. |
| A hold | Feed forward, including while a path is running. Release between separate balls. |
| X hold / RB hold | Reverse transfer / reverse intake, as normal. |
| Y / D-pad LEFT/RIGHT | Toggle auto/manual turret; move turret manually in manual mode. |
| START | Redefine physical forward turret zero, as normal; blocked during chassis/path motion. It does NOT home. |
| **LB tap** | **Start ONE out-and-back; tap again to cancel.** No trigger chord, dry/shoot mode or separate return button. |
| **BACK tap** | **Cycle forward/back -> left/right -> diagonal while idle.** Dashboard also shows/sets the pattern. |
| D-pad UP / DOWN | Optional HIT / MISS-or-unclear label for the last completed/canceled path. Detailed per-ball notes remain in Python. |

**A still owns shooting. LB alone NEVER feeds a ball.** Spin up with LT, tap LB for movement,
then press/release A for the shots you want to observe. Releasing LT turns off the flywheel;
it is NOT a path cancel. Use LB, sticks, or Driver Station STOP to stop the path.

## Path behavior

- Default: 24 inches out and back, requested 10 in/s, one cycle, holding starting heading.
  The controller briefly stops before reversing. Actual speed and tracking error are logged.
- First LB anchors at the current raw odometry pose/heading. Nearby repeats retain that
  anchor to avoid accumulating the one-inch endpoint tolerance. Manual stick movement or
  a canceled path clears it; the next LB anchors at the new location.
- With the confirmed initial pose (56,8,0 degrees): forward/back goes to (80,8) and back;
  left/right to (56,32) and back; diagonal to (80,32) and back.
- Clear the ENTIRE route, BOTH directions, body footprint and stopping room. The 18 x 16.5-in
  footprint is not an odometry-reference offset. Point-based bounds do not certify wall
  clearance, especially beside y=8. No people/obstacle detection exists.
- Dashboard under SoloMovingShotTest: SPEED_IN_PER_S (6-15), PATH_DISTANCE_IN (6-24),
  PATH_CYCLES (1-3) and PATTERN_INDEX (0 forward/back, 1 left/right, 2 diagonal).
  Settings are captured on LB; editing them does not redirect an active path.
- It stops after the requested cycles, with no automatic restart. The reversal pause is
  NOT permission to approach or load: the robot will move again.

## First run: no ball

1. Before INIT, put the odometry reference at Edward's confirmed **(56,8), heading 0 (+X)**.
   Remain still during INIT. The visualizer displays this frame; it does not establish the
   physical position. Use a charged battery and check wire clearance over the checked travel.
2. Align turret physical forward zero correctly. START only redefines the current direction.
   Auto-aim starts enabled after PLAY, like normal red TeleOp. Use Y/manual D-pad if needed
   to point the camera at the red HIVE; never re-zero a rotated turret just to change ticks.
3. Leave intake/flywheel OFF and no ball loaded. Clear both legs, tap LB, then tap LB again
   shortly after movement begins to prove cancel stops scripted drive. Test stick takeover
   too with clearance; sticks deliberately move the robot manually, they are not an E-stop.
4. Tap LB again for a full empty out-and-back. Verify direction, heading, clearance, speed
   and return before any shooting. DS STOP is always available. Wrong movement, oscillation
   or a fault means STOP and review the dry-run logs, not disable guards.

There is no software dry-run unlock now; this physical check is still mandatory for new
motion code. No simulation or compilation can promise zero mistakes on real hardware.

## Shooting test

1. With the path stopped, release A/X and turn OFF intake/flywheel before approaching the
   robot. Wait for actual coast-down. Place balls on the FLOOR, clear your hands/body, then
   use RT to collect. Never insert a ball into a powered intake/feeder/flywheel by hand.
2. Toggle flywheel ON with LT and keep auto-aim ON. Once RPM/aim settle, tap LB; feed one
   ball with A while the robot is moving. Observe the ball, not the laptop.
3. Release A after the ball, label its result in Python, and let the full out-and-back finish.
   Optional UP/DOWN labels the whole latest path, not each ball.
4. Wait for DONE before approaching. Toggles remain under your control: **LB completion/cancel
   does not automatically turn off intake/flywheel.** Turn them off before reloading.
5. Repeat five singles in each travel direction, then collect three SPACED balls by separate
   A presses during a path. Increase PATH_CYCLES only after inspecting the whole clear route.
   There is no automatic ball-counting or timed feed mode.

Normal button mappings remain, but this test retains extra feed protections: no forward feed
with disabled/unsafe RPM, hard turret faults or auto-aim clamped. During a scripted shot,
fresh direct RED vision, valid range, <=6-tick aim error, <=100-ticks/s rate mismatch and
initial RPM recovery are required; the normal bump gate also remains. Ordinary shot dips
are allowed while A stays held, down to 80% target RPM; a new A press rechecks recovery.
B's normal bump override is not allowed to bypass scripted-shot checks. After a canceled/
faulted path, release A before feeding again. X still reverses rather than automatically
returning the chassis.

## Visualizer and logs

On robot Wi-Fi 20261-RC:

~~~powershell
python tools/live_pose_view.py --mode advanced --host 192.168.43.1 --port 8000
~~~

Mark detailed hit/left/right/high/low/misfeed outcomes there. Keep a consistent viewpoint,
record whether a miss was in/opposite travel direction, and attach the trial/ball context.
Send the matching _solo_red_loop.csv, _config.txt, _events.log and viewer _shots.jsonl.
Press DS STOP so the session closes cleanly. Notes remain separate from raw CSVs.

CSV/config/events retain trial, pattern, leg, commands, raw coasting RPM, speed/distance/cycles,
flight time and full normal turret/shooter diagnostics. test_solo_pulses_started is a legacy
key now counting forward-feed intervals, NOT automatic pulses or balls. Controls version in
config distinguishes these recordings from the discarded first UI. Live notes include the
robot recorder clock/trial ID, but neither packet time nor button time is exact ball-exit time.
Remaining unexposed HIVE-state/lead-component values stay UNKNOWN live; replay has more data.

## What still needs tuning / review

- Preserve flight 400 ms and working turret/shooter PID initially. Flight time is not the
  only issue: check aim lag, actual speed, RPM recovery, range updates and reachable angles.
- Verify Full 3D stayed ON and selects the physically raised red CELL. Investigate saved
  target drift / the old 28-inch theory separately with known poses/HIVE states. Global
  pose fusion stays OFF; saved-target odometry assistance remains a different feature.
- Baseline continuous A holds freeze RPM range through the feed plus 300 ms. The opt-in
  range trial above propagates through that hold, with explicit expiry/feed guards.
- Latest local limits are -390/+330 (earlier -430/+330). Edward is editing the RPM table independently
  during this session; those edits remain untouched. Use each run's recorded table arrays,
  not the earlier successful three-point table, when comparing shots.
- Keep CI protections. Nikita must approve updating their old stop baseline, and the
  pre-existing out-of-range rear-wrap test must be resolved before normal deployment.
  No commit/push/upload or bypass performed. Rollback: select the existing competition TeleOp.
- **IMPORTANT: celebrate** the already successful moving-shot milestone.

Path guards still stop invalid/stale odometry, raw device faults, nonfinite inputs, >150-ms
loop gaps, low/unknown voltage (<10.5 V), excess speed/turning, heading/cross-track escape,
pose jumps, no progress, leg timeouts and failure to settle before reversal. They are not
obstacle avoidance or proof of physical safety.
