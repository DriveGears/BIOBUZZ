# Turret telemetry workflow

1. Flash from Android Studio, run "OFFICIAL USE THIS TeleOp" (or "biobuzz testing teleop").
   Telemetry shows `Log: REC rows=... /sdcard/FIRST/biobuzz_logs/<stamp>_teleop`.
   Stop the OpMode with the normal STOP button so files are closed cleanly (a power cut still keeps all but the last ~200 ms).
2. Plug the Control Hub in over USB-C, tell Claude.
3. `./tools/pull_logs.sh` -> `logs/<timestamp>/` (loop CSV, events log, config snapshot, logcat)
4. `python3 -I tools/analyze_turret_log.py logs/<timestamp>`

Files per run: `*_loop.csv` (one row/loop, ~110 columns), `*_events.log` (AUTOAIM, TARGET_*, ROBOT_STOPPED, AIM_READY afterStop=..ms, SOFT_LIMIT, exceptions), `*_config.txt` (every tunable).
Last 40 sessions are kept on the hub.

# Turret retest order

Use `biobuzz turret testing teleop` and check for `clean-v33-motion-aware-center-aim`.
The previous run used odometry for 4,037 of 5,445 auto-aim loops and had repeated
target jumps exceeding 400 ticks. Its `vis_tags` column counted selected target
tags, so zero does not establish that the camera detected no other tags.

Live target vision controls aim directly. When target tags disappear, valid
odometry keeps projecting the saved field-space hive position for reacquisition;
there is no visual-loss timeout that stops tracking. After the 250 ms visual
confidence window, pure odometry aims at the remembered center without shot trim,
bank offset, or velocity lookahead. Live target vision takes over again as soon
as a valid target is seen. Aim-ready still requires recent visual confidence.
An invalid odometry pose pauses projection without deleting the saved hive;
tracking resumes when the pose recovers. An alliance change or forced odometry
coordinate resync still invalidates memory that no longer belongs to that frame.
Motion prediction starts at 80 ms, limited to 6 degrees. It uses measured chassis
rotation/translation and turret-pivot geometry, not changes in the vision anchor.
It is zero below the existing stopped-motion thresholds. Live vision retains the
center measurement while odometry advances it between images and supplies target
velocity to the motor controller. While moving, a missed image uses hive memory
immediately instead of freezing the old bearing for 120 ms. The target-rate limit
is 450 deg/s; the previous 60 deg/s limit was below the recorded chassis spin rate.
Blind odometry reacquisition still aims at the untrimmed center. The nearest reachable
equivalent angle is selected even if the original angle is already within limits.
`AIM_ANGLE_SCALE` provides a deliberate mirrored aim bias. A value of 1.0 means
no bias. Above 1.0 aims farther left/right; below 1.0 pulls both sides inward.
Through +/-90 degrees it matches the original bearing scaling: at 1.04,
+60 degrees becomes +62.4 and -60 becomes -62.4. Behind +/-90 degrees the
correction tapers to zero at +/-180 degrees, keeping it continuous through a full
turn. Equivalent bearings such as -60 and +300 receive the same physical aim.
This affects the final aim point, not encoder gearing or camera-error gain, and
does not depend on which rotation direction approached that point. Vision and
visually corrected odometry apply the same correction after calculating the
physical target bearing. Blind reacquisition aims at the untrimmed center.
The saved field target remains unbiased. `AIM_OFFSET_DEG` adds a separate constant
mounting trim, so mirrored testing should start with that trim at zero.
The stopping deadband is two ticks (about 1.13 degrees at the current encoder
calibration). Velocity damping remains active inside that band while the turret
is moving. The near-target stall guard is retained; a tighter deadband should
only be considered after measuring friction, backlash, and stationary jitter.

1. With the shooter off, verify turret zero and mechanically safe min/max encoder
   limits. Measure a known physical turret rotation in both directions:
   `TICKS_PER_DEGREE = abs(endTicks - startTicks) / measuredDegrees`. A complete
   revolution should agree with `360 * TICKS_PER_DEGREE`. Do not use aim scale
   or aim offset to compensate for incorrect encoder gearing or belt backlash.
2. Check the live Limelight image and pipeline with the chassis stationary. One
   tag from the selected alliance's upward CELL is sufficient; another cluster
   can assist only after a simultaneous observation has taught its offset.
   Keep the correct alliance selected. Aim at the CELL opening, not necessarily
   the middle of a visible tag. Check camera height, pitch, and lateral offset.
   Each tag's known offset is removed before averaging the opening center. If
   center geometry is unavailable, the controller now rejects that observation
   and retains hive memory instead of pointing at the mean of individual tags.
3. D-pad UP disables odometry fusion for a vision-only comparison. Hold RT and
   approach the same target slowly from both turret directions at several chassis
   headings. Start with aim scale at 1.0. Once the mechanical response repeats,
   select `AIM_ANGLE_SCALE` with X and use LB/RB in 0.005 steps to tune the desired
   mirrored overshoot/inward bias. Check equal positive/negative bearings at the
   same range. A difference caused only by the approach direction suggests
   backlash, slip, or controller settling and needs a separate investigation.
4. Re-enable fusion and turn the chassis slowly through 360 degrees, then reverse
   through the same headings. Some vision loss during a required cable unwind is
   expected. After first acquiring a target, obscure the camera for several
   seconds while slowly turning or translating the chassis. The turret should
   continue pointing toward the saved hive center and reacquire automatically
   when the view clears. Check that the source is ODOMETRY, field memory is valid,
   and aim-ready is false during a long dropout. Releasing/re-enabling RT should
   retain the saved hive. Do not re-zero away from the physical forward reference.
5. Save the full loop CSV and config. New `vis_all_tags`, `vis_biobuzz_tag_mask`,
   `vis_candidate_clusters`, and selected-tag/cluster/roll columns distinguish a
   missed image from a rejected target. `vis_robot_move_deg` shows the short
   capture-latency heading correction. `vis_selected_tag_mask` isolates the target
   cluster from other visible tags; `vis_motion_delta_deg` shows the extra motion
   correction. Keep P=0.032 and D=0.003 while measuring belt friction. Start stiction
   at 0.025 and raise it in 0.005 steps only after checking for excess belt drag;
   find the smallest value that starts small corrections reliably in both directions.
   This is an experiment, not a measured final friction tune. Do not increase
   prediction to repair an error while stationary. After repeatable stationary
   aiming, tune lookahead in 10 ms steps and inspect both turns and abrupt stops;
   reduce it if aim leads the hive or overshoots when stopping.
6. Tune the shooter RPM table after turret repeatability is established. Current
   pairs in `shooterSubsystem` are 33 in / 2650 RPM, 45 / 2850, 52 / 3050, and
   58 / 3150. Measure distance to the opening and record a successful burst RPM
   at each point. Change matching `SHOT_DISTANCE_IN` and `SHOT_RPM` entries;
   distances must increase and the arrays must have equal lengths. Beyond the
   last point the controller holds the last RPM, so add measured farther points
   if needed. Test full bursts with the competition transfer speed.

## December 10, 17:59 log findings

The attached 15.7-second run reports v31, so it does not include the v32 persistent
reacquisition fix. Prediction was disabled. Selected-target vision was present in
309/986 loops, and center geometry was valid for all 309. Aim-ready was never true.
During the roughly 0.95-1.55 second stationary hold, all four target tags remained
selected, the requested target stayed between 388.6 and 389.7 ticks, and the motor
only moved from 382 to 384 ticks despite about 0.18-0.23 output power. This suggests
friction/drag rather than selecting different individual tags as the dominant
cause of the remaining error in that hold. The chassis reached 393 deg/s, while
the old target-velocity limit was only 60 deg/s and live vision requested zero
target velocity. Those are separate causes of moving-target lag.
The log used aim scale 1.05; temporarily use 1.0 with zero fixed/bank trims when
checking the exact geometric center, then restore the deliberate shot bias.

Retest with the shooter off: 5 seconds still, small left/right corrections, then
slow turns, faster turns, reversals, and stops. Keep vision on the same CELL and
repeat at another turret angle. Watch position error, target velocity, power,
current, target-tag mask, and center bearing. Save loop/config files. The supplied
log has no shooter-on or feeding samples, so it cannot establish new shooter
gains or successful RPM-table values. The competition log now also saves shooter
configuration at full precision.

# December 11 tuning session

Before tuning, deploy the current build and INIT the chosen OpMode. Competition
TeleOp, `turretTest`, and `Shooter RPM Tester` display `Limelight Pipeline` during
INIT and running. The pipeline is requested once during startup. Wait for
`OK: pipeline 1`; this confirms a recent camera frame, even with no visible
target. Confirmation is latched for the OpMode, with no periodic verification
or switch retries. Re-INIT to retry a failed request. A switch request alone does
not count as confirmation. Frames from another pipeline cannot update AprilTag
tracking. The recorder saves startup values in `vis_pipeline`,
`vis_pipeline_ready`, and `vis_pipeline_switch_ok`, plus the confirmation event.
`Pollen Flight Capture` can still use pipeline 6 while its burst pauses turret
updates.

1. Tune the RPM table with `Shooter RPM Tester`, aiming manually. First check
   that actual RPM holds the requested value; correct major speed-control issues
   before recording table points. Measure each distance to the CELL opening,
   compare the camera range, and record successful burst RPMs at the current
   33, 45, 52, and 58 inch points. Adjust in 25 RPM steps. Match competition feed
   rate, and add measured farther points if needed.
2. Tune turret aiming with the shooter off. Verify zero, encoder gearing, and
   camera geometry before changing aim offset or scale. Use the stationary,
   opposite-approach, mirrored-bearing, and moving tests described above.
3. Finish the shooter PIDF and turret PD tuning using actual/target RPM and
   position/velocity logs. Shooter gains are live in `ShooterRpmTester`; turret
   gains are live in `turretSubsystem` through Dashboard. Change one value at a
   time and copy verified settings into their competition defaults.
4. Recheck table shots and moving aim in competition TeleOp after changing gains.
   Save loop/config/event files and record distance, requested/actual RPM, battery
   voltage, and shot result. Final calibration values require robot measurements.

# December 11, 20:42 turret retest

The `clean-v34-breakaway-retune` trial caused jitter on the robot and is rolled
back. Current defaults are position P=0.032, velocity D=0.003, and static friction
power=0.025 under `clean-v33-motion-aware-center-aim`. The rejected trial used
P=0.040 and static friction power=0.080. Aim scale, camera geometry, prediction,
encoder limits, readiness thresholds, and the near-target stall cutoff retain
their existing settings.

The 86.19-second run contains 5,646 samples, including 71.19 seconds of auto aim.
Near-target stall holds account for 11.63 seconds, while READY accounts for about
0.58 seconds. At 36.4-36.8 s, the turret remains roughly 2.25 ticks short with
about 0.097 power. At 40.3-40.6 s it remains about 2.15 ticks short at 0.094 power
in the opposite direction. At 75.3-75.6 s it remains about 4.3 ticks short at
0.163 power with zero reported velocity; stall protection then holds it through
the end of auto aim. This supports increasing small-correction torque before
adding prediction or changing geometric aim bias.

At zero target/measured velocity, the rejected settings requested about 0.170 power for
a 2.25-tick error and 0.252 for a 4.3-tick error, compared with roughly 0.097 and
0.163 in the log. Increasing P and breakaway together proved too aggressive;
the run did not establish the cause of jitter separately for each change.
The cutoff still stops a persistent near-target stall after 500 ms. Repeated
stalls after this retest call for inspecting belt drag, cable loading, and motor
gearing before increasing torque further.

The largest errors include 12 target changes of roughly 618-628 ticks near the
encoder travel boundaries, mostly during chassis turns around 300 deg/s. These
are approximately one-revolution unwinds with ongoing target motion, rather than
small settling errors. Gain changes do not remove the limited-travel unwind.

Deploy the rollback and verify the v33 profile. Dashboard changes made during
the trial must also be restored. Establish the previous behavior with the shooter
off before another change. Inspect belt drag and cable loading at the sticking
angles, then change one parameter at a time and save loop/config/events files.

# Shooter RPM tuning

The December 12 spike-rejection trial enables only
`shooterSubsystem.SPIKE_REJECTION_ENABLED`. Set it to `false` to restore the
previous velocity-control behavior. Gains, the RPM table, recovery boost,
readiness thresholds, first-shot targeting, and turret control retain their
existing values.

Before the velocity filter, recovery logic, and readiness checks, an upward RPM
step larger than `15000 * dtSeconds + 43` reuses the last accepted sample.
Downward steps pass through. After three consecutive rejections the next sample
is accepted to avoid holding an old speed indefinitely. A longer disturbance
can therefore still reach the controller; this bounded filter needs robot
testing. The first sample after enabling or resetting PID also passes through.

`shoot_actual_rpm` and `getActualRpm()` still report the raw hardware reading.
Compare them with `shoot_accepted_rpm` and `shoot_control_rpm`. New columns
`shoot_accepted_valid`, `shoot_spike_rejected`,
`shoot_spike_rejections_consecutive`, and `shoot_spike_rejections_total` show
filter state. The total counts rejections over the subsystem instance's lifetime;
PID resets clear the accepted baseline and consecutive count. Configuration
snapshots include the feature flag, rise limit, quantum allowance, and rejection
limit.

Test this feature alone in `Shooter RPM Tester`: normal spin-up, single shots,
then complete bursts. Check that upward glitches are rejected and real shot
drops remain visible in accepted RPM. Save the loop/config files before changing
gains or adding first-shot compensation. Compile and simulated checks do not
validate behavior on the robot.

Software checks for this trial passed 40 controller assertions covering upward
spikes, encoder quantization, plausible rises, shot drops, readiness, the
three-rejection limit, and resets. With the flag disabled, all original recorder
channels matched the pre-change controller across 2,000 deterministic samples.
Replaying the December 11 22:14 log rejected 70 samples and passed all 7,930
checked downward/non-increasing samples. There were 18 bounded acceptances after
three rejections, confirming that the filter does not eliminate every sustained
bad reading. Replay supplies recorded velocities rather than a physical flywheel
model and cannot predict shot outcomes or closed-loop motor response.

The December 11 retest defaults are P=0.0018, I=0.00010, D=0, F=0.000405.
These are a conservative adjustment from the 20:39:06 shooter RPM log, pending
a robot retest. `Shooter RPM Tester` inherits these defaults, as do competition
TeleOp and autonomous through the shared shooter controller.

Run `Shooter RPM Tester` with the robot stationary. LT toggles the flywheel,
D-pad Up/Down changes its target by 25 RPM, and holding A feeds at the selected
transfer RPM. The tester uses the shared competition shooter controller.

The December 10 baseline is P=0.0015, I=0.00010, D=0, F=0.000414. Gains use
encoder ticks/second, with F referenced to 12 V and compensated for battery voltage.
These are starting values for a robot retest, not a verified final tune.
During continuous feeding, each RPM drop can engage fast recovery. Extra power
scales with the raw RPM deficit: it reaches 0.15 at a 250 RPM deficit and tapers
to zero at a 30 RPM deficit. Recovery continues after transfer release until
speed returns, and no integral accumulates during recovery. The exit sample
uses raw RPM so stale filtered speed cannot prolong the recovery correction.
Dashboard exposes `ShooterRpmTester.SHOOTER_KP/KI/KD/KF` for live adjustments;
accepted changes reset the controller and are recorded in the events/config files.
Copy successful gains into `shooterSubsystem.DEFAULT_KP/KI/KD/KF` for competition.

1. Hold 3000 RPM without feeding for at least 5 seconds. Adjust F in 0.000005
   steps only if the settled RPM stays above or below target.
2. Load several balls and hold A through the entire burst at the competition
   transfer setting. Check each RPM dip and recovery, including the last ball.
   There is no need to release A or wait for READY between balls.
   The tester defaults to 1500 transfer RPM; competition TeleOp uses full transfer
   power. Match the actual feed rate and confirm the final tune in competition
   TeleOp. A tune tested only at 1500 RPM may not handle the competition burst.
3. If later shots sag without a rebound, increase `FEED_RECOVERY_POWER_BOOST`
   in 0.02 steps; reduce it if recovery rebounds. Use individual shots to isolate
   a problem, then repeat complete bursts at another battery charge. Adjust P in
   0.0001 steps only if holding and recovery both need correction; leave D at zero
   initially. Compare raw RPM, control RPM, output power, and readiness. If output
   stays at 1.0 while RPM keeps falling, reduce feed rate or address the available
   motor power; a larger gain cannot provide more than full output.
4. Once RPM is repeatable, check shots at each calibrated distance. If RPM tracks
   its target but pieces still travel too far, lower the relevant `SHOT_RPM`
   calibration points in 25 RPM steps and retest.

Logs remain in `/sdcard/FIRST/biobuzz_logs/`. Use `shoot_kp_micro`,
`shoot_ki_micro`, `shoot_kd_micro`, and `shoot_kf_micro` divided by 1,000,000
to recover precise gains from CSV; the older gain columns round small gains.
`shoot_batt_v`, `shoot_voltage_scale`, and `shoot_ready_ms` capture compensation
and the 160 ms readiness hold. Raw RPM must also be within 50 RPM to report ready.

## December 11, 20:39 shooter log findings

The supplied 52.16-second run contains 4,212 samples and uses P=0.0015,
I=0.00010, D=0, F=0.000414 throughout. Time-weighted settled windows average
3027.9 RPM at a 3000 target (7-10 s), 2973.4 at 2950 (17-18.5 s), and 2986.8
at 2975 (46-50.3 s). The earlier two windows never hold READY. Their positive
speed bias supports a small reduction in feedforward. P increases by 20% to
respond earlier to shot deficits; I, D, and the 0.15 recovery boost stay at the
logged values. D remains zero because the log contains abrupt velocity anomalies.

The 31.63-second burst reaches 2442.9 RPM against a 2900 target, spending about
0.21 seconds at full shooter power. The 41.27-second burst reaches 2528.6 RPM
against 2975, spending about 0.43 seconds at full power. Each spends about
1.14 seconds more than 100 RPM below target. Higher gains cannot supply more
than full output, so retest complete bursts and inspect feed rate and mechanical
load if later shots still sag.

Every feeding sample reports zero transfer encoder RPM and a transfer command
of 1.0. The tester therefore operated at full transfer power despite its 1500
RPM target; this run cannot confirm controlled transfer speed. Check the transfer
encoder before relying on that tester setting to limit feed rate. At 26.30 s,
reported shooter speed jumps from roughly 2850 to 4243 RPM, then returns below
target within about 60 ms. Investigate the encoder/readout before interpreting
that as real flywheel overshoot. The final row also reports zero shooter speed
alongside an odometry BAD_READ event; it is excluded from settled-speed findings.

Retest at 2900, 2950, and 3000 RPM with 5 seconds of settled no-feed data, followed
by single shots and full bursts. Compare steady error, READY time, shot deficits,
power saturation, and rebound. Preserve the current distance/RPM table until shot
outcomes at measured ranges support a table adjustment; the log alone does not
identify successful shot RPMs.
