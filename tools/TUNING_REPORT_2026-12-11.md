# BIOBUZZ tuning data and code — December 11, 2026

## Scope

This report collects the supplied shooter and turret log findings, tuning decisions,
current settings, original configuration files, and complete current Java source
snapshots. It includes summarized CSV data; the full loop CSVs and event logs remain
in the Downloads directory listed below.

The source snapshots describe the workspace when this report was generated.
Recorded configurations describe the robot when each run was captured. They are
different snapshots and should not be treated as interchangeable.

## Current workspace settings

### Shooter

| Setting | Current value |
| --- | --- |
| P | 0.0018 |
| I | 0.00010 |
| D | 0 |
| F | 0.000405 |
| Feedforward reference voltage | 12 V |
| Recovery boost maximum | 0.15 |
| Deficit for maximum recovery boost | 250 RPM |
| Recovery entry / exit deficits | 75 / 30 RPM |
| Filtered / raw ready tolerances | 32 / 50 RPM |
| Required stable time | 0.16 seconds |
| Competition fallback RPM | 3000 |

The controller calculates PIDF using encoder ticks per second. Its feedforward
is compensated for battery voltage. The shooter uses RUN_WITHOUT_ENCODER and
software velocity control.

Current distance table:

| Distance to opening (inches) | Requested RPM |
| --- | --- |
| 40 | 2925 |
| 60 | 2950 |
| 80 | 3000 |

The table interpolates linearly, holds its endpoint RPM outside the calibrated
range, and uses distance bucketing/hysteresis. These are the current source values;
earlier reports and runs used different distance tables.

### Turret

| Setting | Current value |
| --- | --- |
| Profile | clean-v33-motion-aware-center-aim |
| Position P | 0.032 |
| Velocity D | 0.0030 |
| Static friction / breakaway power | 0.025 |
| Aim angle scale | 1.01 |
| Aim offset | 0 degrees |
| Encoder ticks per degree | 1.77 |
| Minimum / maximum ticks | -115 / 600 |
| Maximum motor power | 0.90 |
| Camera upside down | false |
| Manual turret power | 0.60 |

Manual power is 0.60 in competition TeleOp, manual fallback TeleOp, and turret
testing. The turret controller has no integral term.

The attempted P=0.040 / breakaway=0.080 retune caused jitter, according to the
robot test reported by the user. It was rolled back to the values above.
The 22:14 shooter configuration still records the v34 turret trial; that file
does not demonstrate deployment of the later turret rollback.

## Input data

Input directory: `C:/Users/edwar/Downloads/`.

| Run prefix | CSV rows | Last timestamp (seconds) |
| --- | ---: | ---: |
| 20261211_203906_shooter_rpm_test | 4212 | 52.16 |
| 20261211_204204_testteleop | 5646 | 86.19 |
| 20261211_221447_shooter_rpm_test | 10601 | 130.01 |

For each prefix, the analyzed files are:

- `<prefix>_loop.csv`: per-loop measurements and commands.
- `<prefix>_config.txt`: deployed configuration, reproduced in Appendix A.
- `<prefix>_events.log`: companion recorder events used for context.

Elapsed sample spans are approximately 52.10, 86.11, and 129.91 seconds,
respectively. The last-timestamp column includes the delay before the first row.

### Analysis method and limits

Rows were parsed by CSV column name. Means, RMS errors, READY percentages, and
saturation durations cited as time-weighted use `tur_dt_ms / 1000` as the sample
weight. Percentiles use sample counts. Values are rounded for presentation.

The latest steady-speed analysis selects shooter-enabled samples at least four
seconds after an enable or target change and at least 1.5 seconds after feeding.
These filters exclude startup and immediate recovery; they do not describe
performance during ball contact.

The CSVs do not label individual ball exit times, shot height, successful scores,
or the first shot that the user observed flying high. Feeding intervals are
commands, not independent confirmation that a ball exited the shooter.
Reported velocity spikes require validation against the mechanism/encoder.
The logs alone cannot establish a new successful distance/RPM table.

## Shooter run at 20:39

Logged gains: P=0.0015, I=0.00010, D=0, F=0.000414 throughout.

Selected settled no-feed windows:

| Window (seconds) | Target RPM | Mean measured RPM | RMS error (RPM) | READY time |
| --- | ---: | ---: | ---: | ---: |
| 7–10 | 3000 | 3027.9 | 37.3 | 0% |
| 17–18.5 | 2950 | 2973.4 | 32.7 | 0% |
| 29–31.5 | 2900 | 2912.9 | 35.8 | 23.1% |
| 35–38 | 2900 | 2905.3 | 26.1 | 60.0% |
| 46–50.3 | 2975 | 2986.8 | 23.9 | 88.1% |

The early settled windows show a small positive speed bias.

Selected feeding intervals:

| Burst starts (seconds) | Target RPM | Minimum reported RPM | Time at full power | Time over 100 RPM below target |
| --- | ---: | ---: | ---: | ---: |
| 12.27 | 3000 | 2742.9 | 0 s | 0.437 s |
| 19.67 | 2950 | 2700.0 | 0 s | 0.156 s |
| 31.63 | 2900 | 2442.9 | 0.209 s | 1.137 s |
| 41.27 | 2975 | 2528.6 | 0.434 s | 1.137 s |

The run also reports a sudden speed excursion near 26.30 seconds, peaking at
4242.9 RPM, followed by a rapid return below target. This was not established
as real physical overspeed. The final row reports zero shooter velocity beside
an odometry BAD_READ event and was not used in the selected settled windows.

### Change made after this run

P increased from 0.0015 to 0.0018. F decreased from 0.000414 to 0.000405.
I, D, and recovery boost remained unchanged. This was a conservative retest
adjustment intended to reduce steady bias and increase response to shot deficits.
The later run provides the subsequent measured behavior.

## Turret run at 20:42

Logged configuration: v33, P=0.032, D=0.003, static friction power=0.025,
aim angle scale=1.02, and zero fixed aim offset.

| Measurement | Result |
| --- | ---: |
| Auto-aim samples | 4542 |
| Auto-aim time | 71.19 seconds |
| Near-target stall-hold time | 11.63 seconds |
| READY time | 0.58 seconds |
| Saturated auto-aim time | 10.60 seconds |
| Median absolute position error, all auto samples | 6.85 ticks |
| 90th percentile absolute error, all auto samples | 116.34 ticks |

Large errors include full-turn travel/unwind events and should not be treated
as stationary PID settling errors.

Observed stalls:

| Approximate time | Position error | Applied power magnitude | Observation |
| --- | ---: | ---: | --- |
| 36.4–36.8 s | 2.25 ticks | 0.097 | No sustained motion; stall hold follows |
| 40.3–40.6 s | 2.15 ticks | 0.094 | Opposite-direction correction stalls |
| 75.3–75.6 s | 4.3 ticks | 0.163 | Reported velocity zero; stall hold persists |

There were 12 control-target jumps exceeding 300 ticks, approximately 618–628
ticks each, mostly near encoder travel boundaries during fast chassis turns.
A turret revolution is 637.2 ticks at the configured gearing. These jumps are
consistent with changing reachable revolution representations while the target
continues moving.

### Trial and rollback

A trial changed P to 0.040 and static friction power to 0.080, retaining D=0.003.
The user reported increased jitter. Both changes were rolled back. The data
does not isolate how much of the jitter came from P versus breakaway power.
Future tuning should change one parameter at a time and check belt/cable drag
at the sticking angles before increasing torque.

Aim scale later became 1.01 in the workspace. That geometric calibration is
separate from the rolled-back motor-controller trial.

## Shooter run at 22:14

Logged gains: P=0.0018, I=0.00010, D=0, F=0.000405 throughout.
There are no logged gain changes during the run.

Selected steady no-feed results:

| Target RPM | Selected time | Mean measured RPM | Mean error, target minus actual | RMS error | 5th–95th percentile RPM | READY time |
| --- | ---: | ---: | ---: | ---: | --- | ---: |
| 2975 | 10.79 s | 2974.0 | +1.0 | 23.4 | 2957.1–3000.0 | 86.5% |
| 3025 | 17.56 s | 3022.9 | +2.1 | 33.0 | 3000.0–3042.9 | 58.8% |
| 3050 | 12.16 s | 3050.9 | -0.9 | 25.4 | 3042.9–3085.7 | 81.2% |

Mean steady speed is close to the requested value across these tested targets.
This does not establish equal wheel speed for every ball in a burst.

The 3075 RPM selection included an invalid-looking zero-velocity final row and
too little settled data for a useful clean comparison. It is omitted from this
table. No inference is made about successful shot height from these averages.

### Remaining feeding problems

At about 70.03–70.10 seconds, reported speed reaches 2185.7 RPM against a
3025 RPM target while shooter power is already 1.0. The 66.24–71.42 second
feeding interval contains approximately 0.827 seconds at full shooter power.
Additional PID gain cannot produce output above 100%.

Reported high-speed excursions also remain:

| Time (seconds) | Target RPM | Reported RPM | Controller power |
| --- | ---: | ---: | ---: |
| 59.444 | 3025 | 4757.1 | 0 |
| 100.035 | 3050 | 4371.4 | 0.207 |
| 100.047 | 3050 | 4285.7 | 0 |
| 120.523 | 3050 | 4500.0 | 0 |

Some rises exceed 500 RPM within 8–20 ms. These may involve velocity feedback
or mechanical effects; the supplied data does not prove their cause. The
controller reacts to high reported velocity by reducing or cutting output.
Increasing gains or adding D before checking those readings risks stronger
responses to the same anomalies.

The final row at 130.012 seconds reports zero raw velocity, followed by recorder
shutdown. It should not be treated as a normal settled-speed measurement.

### Transfer encoder and feed control

All 3122 feeding samples report:

- Transfer target: 1500 RPM.
- Transfer measured speed: 0 RPM.
- Transfer motor command: 1.0.

The earlier shooter run has the same pattern in all 828 feeding samples.
Consequently, the tester did not demonstrate regulation of transfer speed.

The tester uses 28 ticks/revolution, transfer P=0.0020 and F=0.000435.
A 1500 RPM target is 700 ticks/second. With zero measured velocity:

`requested power = 0.0020 * 700 + 0.000435 * 700 = 1.7045`

The clamp makes that 1.0. Changing the tester's transfer RPM target is not a
reliable way to set actual feed speed until the zero reading is understood.

### PID decision

The latest run does not justify another PIDF gain change. The current gains
remain P=0.0018, I=0.00010, D=0, F=0.000405. Steady error is small; the remaining
issues include feeding load/output saturation and unusual velocity readings.

## First shot sometimes flies high

User observation: the first shot is sometimes too high while later shots are
acceptable. No precise shot labels were supplied for matching this observation
to CSV rows.

A plausible explanation is a fully recovered flywheel for the first ball and
lower wheel speed under the load of subsequent balls. This can produce different
shot heights without substantial initial PID overshoot. It remains a hypothesis,
not a confirmed diagnosis.

Selected latest-run feeding windows demonstrate the available speed difference:

| Feed starts (seconds) | Target RPM | Mean RPM before feeding, previous 0.4 s | First 0.25 s | Next 0.5 s | Following 0.5 s |
| --- | ---: | ---: | ---: | ---: | ---: |
| 6.84 | 2950 | 2959 | 2960 | 2863 | 2826 |
| 48.33 | 3025 | 3018 | 3034 | 2942 | 2966 |
| 55.08 | 3025 | 3025 | 3011 | 2876 | 2920 |
| 109.36 | 3050 | 3049 | 3032 | 2946 | 2939 |

These are time windows after a transfer command, not measured ball exit times.
They support investigating burst consistency and do not prove which ball flew high.

### Next controlled test

1. Hold distance, aim, balls, and feed setup consistent.
2. Fire five individual shots, allowing five seconds at speed between shots.
3. Record actual RPM immediately before contact and each shot's result.
4. If fully recovered individual shots consistently fly high, lower the matching
   table point by 25 RPM and retest. An occasional high shot alone does not
   establish that the table value is too high.
5. Compare the resulting single-shot behavior with a continuous burst.
6. If the issue occurs mainly immediately after spin-up, investigate readiness
   and settling timing instead of assuming a steady-state calibration error.
7. Inspect the transfer encoder/feed load and verify the reported shooter spikes
   before further PID changes.

## Other current code behavior

- Limelight pipeline 1 is requested once at turret startup. A fresh matching
  frame confirms startup, and confirmation remains latched. There are no periodic
  switch retries. Current-frame pipeline checks still reject wrong-pipeline
  vision results.
- Pollen Flight Capture can select pipeline 6 for its dedicated test.
- The attempted autonomous RPM rewrite was undone. Current TwoTip code uses
  the distance table when range is available and COMPETITION_RPM as fallback.
- Existing TwoTip shooting waits race readiness against a timeout, then feed
  unconditionally; the shotSkipped flag is diagnostic in this sequence.
  The report reproduces that behavior without changing it.
- Shooter gain changes affect the shared controller used by tester, TeleOp,
  and autonomous. The source snapshots preserve current behavior.

## Validation history

The shooter gain retune and the turret trial compiled with
`./gradlew.bat :TeamCode:compileDebugJavaWithJavac --offline --no-daemon`.
The turret trial was subsequently rejected on the robot and rolled back.
Rollback and manual-power edits passed whitespace checks. Compiling a change
does not validate its physical tuning.

No gains or application behavior are changed by generating this report.

## Appendix A — Original recorded configurations

These are recorded configurations, not replacements for the current settings
shown at the start of this report.

### 20261211_203906_shooter_rpm_test_config.txt

```text
turret.TUNE_VERSION = clean-v33-motion-aware-center-aim
turret.APRILTAG_PIPELINE = 1
turret.TICKS_PER_DEGREE = 1.77
turret.MIN_TURRET_TICKS = -115
turret.MAX_TURRET_TICKS = 600
turret.AIM_ANGLE_SCALE = 1.02
turret.AIM_OFFSET_DEG = 0.0
turret.CAMERA_HEIGHT_IN = 15.0
turret.CAMERA_UP_ANGLE_DEG = 35.0
turret.CAMERA_UPSIDE_DOWN = false
turret.CAMERA_LEFT_OF_SHOOTER_IN = 0.0
turret.DEFAULT_TAG_HEIGHT_IN = 50.9
turret.BANK_AIM_CENTER_OFFSET_IN = 0.0
turret.BANK_AIM_MAX_OFFSET_IN = 0.0
turret.BANK_AIM_FULL_SIDE_IN = 3.0
turret.BANK_AIM_SWITCH_HYSTERESIS_IN = 3.0
turret.BANK_AIM_SWITCH_HOLD_MS = 750.0
turret.POSITION_KP = 0.032
turret.VELOCITY_KD = 0.003
turret.STATIC_FRICTION_POWER = 0.025
turret.MOTOR_VELOCITY_FILTER_ALPHA = 0.35
turret.FIELD_TARGET_FILTER_ALPHA = 0.2
turret.FUSION_RATE_FILTER_ALPHA = 0.65
turret.VISUAL_READY_MAX_AGE_MS = 250.0
turret.ODOMETRY_FUSION_ENABLED = true
turret.POSITION_TOLERANCE_TICKS = 2.0
turret.TX_MEDIAN_WINDOW = 1
turret.LANDMARK_ASSIST_ENABLED = true
turret.LANDMARK_ROLL_MATCH_DEG = 12.0
turret.LANDMARK_MAX_LINK_AGE_MS = 30000.0
turret.VELOCITY_PREDICTION_ENABLED = true
turret.VELOCITY_PREDICTION_LOOKAHEAD_MS = 80.0
turret.VELOCITY_PREDICTION_MAX_LEAD_DEG = 6.0
turret.MAX_TARGET_RATE_DEG_PER_SEC = 450.0
turret.DISTANCE_RESEED_CONFIRM_FRAMES = 3
turret.DISTANCE_RESEED_MATCH_IN = 10.0
turret.ODOMETRY_FORWARD_SIGN = 1.0
turret.ODOMETRY_LEFT_SIGN = 1.0
turret.ODOMETRY_HEADING_SIGN = 1.0
turret.ODOMETRY_BEARING_SIGN = -1.0
shooter.kp = 0.0015
shooter.ki = 1.0E-4
shooter.kd = 0.0
shooter.kf = 4.14E-4
shooter.feedforward_reference_volts = 12.0
shooter.velocity_filter_alpha = 0.65
shooter.velocity_filter_period_seconds = 0.02
shooter.recovery_boost = 0.15
shooter.recovery_full_error_rpm = 250.0
shooter.recovery_entry_error_rpm = 75.0
shooter.recovery_exit_error_rpm = 30.0
shooter.ready_tolerance_rpm = 32.0
shooter.ready_raw_tolerance_rpm = 50.0
shooter.ready_stable_seconds = 0.16
opmode = ShooterRpmTester
shooter_rpm_step = 25.0
transfer_rpm_step = 100.0
```

### 20261211_204204_testteleop_config.txt

```text
turret.TUNE_VERSION = clean-v33-motion-aware-center-aim
turret.APRILTAG_PIPELINE = 1
turret.TICKS_PER_DEGREE = 1.77
turret.MIN_TURRET_TICKS = -115
turret.MAX_TURRET_TICKS = 600
turret.AIM_ANGLE_SCALE = 1.02
turret.AIM_OFFSET_DEG = 0.0
turret.CAMERA_HEIGHT_IN = 15.0
turret.CAMERA_UP_ANGLE_DEG = 35.0
turret.CAMERA_UPSIDE_DOWN = false
turret.CAMERA_LEFT_OF_SHOOTER_IN = 0.0
turret.DEFAULT_TAG_HEIGHT_IN = 50.9
turret.BANK_AIM_CENTER_OFFSET_IN = 0.0
turret.BANK_AIM_MAX_OFFSET_IN = 0.0
turret.BANK_AIM_FULL_SIDE_IN = 3.0
turret.BANK_AIM_SWITCH_HYSTERESIS_IN = 3.0
turret.BANK_AIM_SWITCH_HOLD_MS = 750.0
turret.POSITION_KP = 0.032
turret.VELOCITY_KD = 0.003
turret.STATIC_FRICTION_POWER = 0.025
turret.MOTOR_VELOCITY_FILTER_ALPHA = 0.35
turret.FIELD_TARGET_FILTER_ALPHA = 0.2
turret.FUSION_RATE_FILTER_ALPHA = 0.65
turret.VISUAL_READY_MAX_AGE_MS = 250.0
turret.ODOMETRY_FUSION_ENABLED = true
turret.POSITION_TOLERANCE_TICKS = 2.0
turret.TX_MEDIAN_WINDOW = 1
turret.LANDMARK_ASSIST_ENABLED = true
turret.LANDMARK_ROLL_MATCH_DEG = 12.0
turret.LANDMARK_MAX_LINK_AGE_MS = 30000.0
turret.VELOCITY_PREDICTION_ENABLED = true
turret.VELOCITY_PREDICTION_LOOKAHEAD_MS = 80.0
turret.VELOCITY_PREDICTION_MAX_LEAD_DEG = 6.0
turret.MAX_TARGET_RATE_DEG_PER_SEC = 450.0
turret.DISTANCE_RESEED_CONFIRM_FRAMES = 3
turret.DISTANCE_RESEED_MATCH_IN = 10.0
turret.ODOMETRY_FORWARD_SIGN = 1.0
turret.ODOMETRY_LEFT_SIGN = 1.0
turret.ODOMETRY_HEADING_SIGN = 1.0
turret.ODOMETRY_BEARING_SIGN = -1.0
opmode = turret_biobuzzTestTeleOp
tune_version = clean-v33-motion-aware-center-aim
shooter.kp = 0.0015
shooter.ki = 1.0E-4
shooter.kd = 0.0
shooter.kf = 4.14E-4
shooter.feedforward_reference_volts = 12.0
shooter.velocity_filter_alpha = 0.65
shooter.velocity_filter_period_seconds = 0.02
shooter.recovery_boost = 0.15
shooter.recovery_full_error_rpm = 250.0
shooter.recovery_entry_error_rpm = 75.0
shooter.recovery_exit_error_rpm = 30.0
shooter.ready_tolerance_rpm = 32.0
shooter.ready_raw_tolerance_rpm = 50.0
shooter.ready_stable_seconds = 0.16
```

### 20261211_221447_shooter_rpm_test_config.txt

```text
turret.TUNE_VERSION = clean-v34-breakaway-retune
turret.APRILTAG_PIPELINE = 1
turret.TICKS_PER_DEGREE = 1.77
turret.MIN_TURRET_TICKS = -115
turret.MAX_TURRET_TICKS = 600
turret.AIM_ANGLE_SCALE = 1.01
turret.AIM_OFFSET_DEG = 0.0
turret.CAMERA_HEIGHT_IN = 15.0
turret.CAMERA_UP_ANGLE_DEG = 35.0
turret.CAMERA_UPSIDE_DOWN = false
turret.CAMERA_LEFT_OF_SHOOTER_IN = 0.0
turret.DEFAULT_TAG_HEIGHT_IN = 50.9
turret.BANK_AIM_CENTER_OFFSET_IN = 0.0
turret.BANK_AIM_MAX_OFFSET_IN = 0.0
turret.BANK_AIM_FULL_SIDE_IN = 3.0
turret.BANK_AIM_SWITCH_HYSTERESIS_IN = 3.0
turret.BANK_AIM_SWITCH_HOLD_MS = 750.0
turret.POSITION_KP = 0.04
turret.VELOCITY_KD = 0.003
turret.STATIC_FRICTION_POWER = 0.08
turret.MOTOR_VELOCITY_FILTER_ALPHA = 0.35
turret.FIELD_TARGET_FILTER_ALPHA = 0.2
turret.FUSION_RATE_FILTER_ALPHA = 0.65
turret.VISUAL_READY_MAX_AGE_MS = 250.0
turret.ODOMETRY_FUSION_ENABLED = true
turret.POSITION_TOLERANCE_TICKS = 2.0
turret.TX_MEDIAN_WINDOW = 1
turret.LANDMARK_ASSIST_ENABLED = true
turret.LANDMARK_ROLL_MATCH_DEG = 12.0
turret.LANDMARK_MAX_LINK_AGE_MS = 30000.0
turret.VELOCITY_PREDICTION_ENABLED = true
turret.VELOCITY_PREDICTION_LOOKAHEAD_MS = 80.0
turret.VELOCITY_PREDICTION_MAX_LEAD_DEG = 6.0
turret.MAX_TARGET_RATE_DEG_PER_SEC = 450.0
turret.DISTANCE_RESEED_CONFIRM_FRAMES = 3
turret.DISTANCE_RESEED_MATCH_IN = 10.0
turret.ODOMETRY_FORWARD_SIGN = 1.0
turret.ODOMETRY_LEFT_SIGN = 1.0
turret.ODOMETRY_HEADING_SIGN = 1.0
turret.ODOMETRY_BEARING_SIGN = -1.0
shooter.kp = 0.0018
shooter.ki = 1.0E-4
shooter.kd = 0.0
shooter.kf = 4.05E-4
shooter.feedforward_reference_volts = 12.0
shooter.velocity_filter_alpha = 0.65
shooter.velocity_filter_period_seconds = 0.02
shooter.recovery_boost = 0.15
shooter.recovery_full_error_rpm = 250.0
shooter.recovery_entry_error_rpm = 75.0
shooter.recovery_exit_error_rpm = 30.0
shooter.ready_tolerance_rpm = 32.0
shooter.ready_raw_tolerance_rpm = 50.0
shooter.ready_stable_seconds = 0.16
opmode = ShooterRpmTester
shooter_rpm_step = 25.0
transfer_rpm_step = 100.0
```

## Appendix B — Complete current source snapshots

These copies are for sharing and review. Edit the actual Java files when changing
behavior; this Markdown file is a dated snapshot.

### shooterSubsystem.java

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/shooterSubsystem.java`.

```java
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.hardware.Hardware;

/** Controls flywheel RPM using software PIDF in RUN_WITHOUT_ENCODER mode. */
public class shooterSubsystem {

    // ========================= VALUES TO CALIBRATE =========================

    /** Encoder ticks per motor revolution. Common bare goBILDA/REV encoder value is 28. */
    public static final double MOTOR_TICKS_PER_REVOLUTION = 28.0;

    /** Motor revolutions per OUTTAKE revolution. Use 1.0 for a direct drive. */
    public static final double MOTOR_REVS_PER_OUTTAKE_REV = 1.0;

    /** Normal field baseline used as a reference for the calibrated table below. */
    public static final double COMPETITION_RPM = 3000;//2900

    /**
     * Exponential-like calibration: RPM rises gently through normal shooting
     * positions, then the slope increases toward the far corners. Linear interpolation
     * between these points approximates the curve without adding another tuning model.
     */
    public static final double[] SHOT_DISTANCE_IN = {
            40, 60, 80
    };
    public static final double[]
            SHOT_RPM = {
            2925, 2950, 3000
    };

    // Competition PIDF defaults (RUN_WITHOUT_ENCODER motor mode).
    public static final double DEFAULT_KP = 0.0018;
    /** Small trim only; a larger integral caused a +100 RPM rebound after each shot. */
    public static final double DEFAULT_KI = 0.00010;
    public static final double DEFAULT_KD = 0.0; // 0.0001
    public static final double DEFAULT_KF = 0.000405;
    public static final double FEEDFORWARD_REFERENCE_VOLTS = 12.0;
    public static final double BATTERY_SAMPLE_SECONDS = 0.25;
    public static final double VELOCITY_FILTER_ALPHA = 0.65;
    public static final double VELOCITY_FILTER_PERIOD_SECONDS = 0.020;
    /** Integral only corrects small steady errors; it must not build during spin-up. */
    public static final double INTEGRAL_ZONE_RPM = 60.0;
    private static final double MAX_INTEGRAL_SUM = 150.0;

    public static final double FEED_RECOVERY_POWER_BOOST = 0.15;
    public static final double FEED_RECOVERY_FULL_ERROR_RPM = 250.0;
    /** Avoid entering fast recovery for ordinary encoder quantization near the setpoint. */
    public static final double FEED_RECOVERY_MIN_ERROR_RPM = 75.0;
    /** Hysteresis prevents fast recovery from switching off until the wheel is nearly back. */
    public static final double FEED_RECOVERY_EXIT_ERROR_RPM = 30.0;

    /** Maximum allowed request and how quickly the commanded RPM may change. */
    public static final double MAX_RPM = 3700.0;
    public static final double SPIN_UP_RPM_PER_SECOND = 15000.0;
    public static final double SPIN_DOWN_RPM_PER_SECOND = 10000.0;

    public static final double READY_TOLERANCE_RPM = 32.0;
    public static final double READY_RAW_TOLERANCE_RPM = 50.0;
    public static final double READY_STABLE_SECONDS = 0.16;

    /** Prevents tiny distance changes from constantly changing the requested RPM. */
    public static final double DISTANCE_BUCKET_IN = 2.0;
    public static final double DISTANCE_HYSTERESIS_IN = 1.5;

    // ========================= STATE =========================

    private final Hardware robot;
    private boolean enabled;
    private double targetRpm = COMPETITION_RPM;
    private double commandedRpm;
    private double distanceBucketIn = Double.NaN;
    private double readySeconds;
    private boolean atSpeed;

    private double integralSum = 0.0;
    private double lastError = 0.0;
    private double filteredActualTps;
    private boolean velocityFilterInitialized;
    private boolean fastRecoveryActive;
    private double kP = DEFAULT_KP;
    private double kI = DEFAULT_KI;
    private double kD = DEFAULT_KD;
    private double kF = DEFAULT_KF;

    private double pTerm;
    private double iTerm;
    private double dTerm;
    private double fTerm;
    private double recoveryBoostPower;
    private double appliedPower;
    private double batteryVolts = Double.NaN;
    private double batterySampleSeconds = BATTERY_SAMPLE_SECONDS;
    private double voltageScale = 1.0;
    public shooterSubsystem(Hardware robot) {
        if (SHOT_DISTANCE_IN.length != SHOT_RPM.length || SHOT_DISTANCE_IN.length == 0) {
            throw new IllegalStateException("SHOT_DISTANCE_IN and SHOT_RPM must have equal lengths");
        }

        this.robot = robot;
        robot.outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stopFlywheel();
    }

    public void setShooterEnabled(boolean enabled) {
        if (this.enabled == enabled) return;
        this.enabled = enabled;

        if (!enabled) {
            commandedRpm = 0;
            readySeconds = 0;
            atSpeed = false;
            stopFlywheel();
        }
    }

    public boolean isEnabled() {
        return enabled;
    }

    /** Uses the calibration table to select an RPM for a measured/predicted distance. */
    public void setTargetForDistance(double distanceIn) {
        if (!Double.isFinite(distanceIn) || distanceIn <= 0) {
            distanceBucketIn = Double.NaN;
            setTargetRpm(COMPETITION_RPM);
            return;
        }

        if (!Double.isFinite(distanceBucketIn)
                || Math.abs(distanceIn - distanceBucketIn) > DISTANCE_HYSTERESIS_IN) {
            distanceBucketIn = Math.round(distanceIn / DISTANCE_BUCKET_IN)
                    * DISTANCE_BUCKET_IN;
        }
        setTargetRpm(rpmForDistance(distanceBucketIn));
    }

    /** Useful for test tuning without the camera. */
    public void setTargetRpm(double rpm) {
        double requestedRpm = Double.isFinite(rpm) ? clamp(rpm, 0, MAX_RPM) : 0;
        if (Math.abs(requestedRpm - targetRpm) > 0.001) {
            readySeconds = 0;
            atSpeed = false;
            integralSum = 0;
        }
        targetRpm = requestedRpm;
    }

    /** Linear interpolation between measured points in SHOT_DISTANCE_IN/SHOT_RPM. */
    public double rpmForDistance(double distanceIn) {
        int last = SHOT_DISTANCE_IN.length - 1;
        if (distanceIn <= SHOT_DISTANCE_IN[0]) return SHOT_RPM[0];
        if (distanceIn >= SHOT_DISTANCE_IN[last]) return SHOT_RPM[last];

        for (int i = 0; i < last; i++) {
            double nearDistance = SHOT_DISTANCE_IN[i];
            double farDistance = SHOT_DISTANCE_IN[i + 1];
            if (distanceIn >= nearDistance && distanceIn <= farDistance) {
                double fraction = (distanceIn - nearDistance)
                        / (farDistance - nearDistance);
                return SHOT_RPM[i] + fraction * (SHOT_RPM[i + 1] - SHOT_RPM[i]);
            }
        }
        return SHOT_RPM[last];
    }

    /** Call once per OpMode loop. */
    public void update(double dtSeconds) {
        if (!enabled) {
            return;
        }

        if (targetRpm <= 0) {
            commandedRpm = 0;
            stopFlywheel();
            return;
        }

        double dt = clamp(dtSeconds, 0.001, 0.100);
        batterySampleSeconds += dt;
        if (batterySampleSeconds >= BATTERY_SAMPLE_SECONDS) {
            batterySampleSeconds = 0;
            double measuredVolts = robot.readBatteryVolts();
            if (Double.isFinite(measuredVolts) && measuredVolts >= 9.0 && measuredVolts <= 15.0) {
                batteryVolts = measuredVolts;
            }
        }
        voltageScale = Double.isFinite(batteryVolts)
                ? FEEDFORWARD_REFERENCE_VOLTS / batteryVolts : 1.0;
        double slewRate = targetRpm >= commandedRpm
                ? SPIN_UP_RPM_PER_SECOND : SPIN_DOWN_RPM_PER_SECOND;
        double maxChange = slewRate * dt;
        commandedRpm += clamp(targetRpm - commandedRpm, -maxChange, maxChange);

        double targetTPS = rpmToTicksPerSecond(commandedRpm);
        double actualTPS = robot.outtake.getVelocity();
        double rawErrorRpm = ticksPerSecondToRpm(targetTPS - actualTPS);
        boolean transferFeeding = robot.transfer.getPower() > 0.05;
        boolean commandAtRequestedSpeed = Math.abs(commandedRpm - targetRpm)
                <= FEED_RECOVERY_MIN_ERROR_RPM;
        boolean wasFastRecoveryActive = fastRecoveryActive;

        // A shot is a fast downward velocity step. Use the raw encoder velocity
        // immediately for that event, then keep doing so after the transfer stops
        // until RPM is nearly restored. Normal holding remains filtered.
        if (!fastRecoveryActive
                && transferFeeding
                && commandAtRequestedSpeed
                && rawErrorRpm >= FEED_RECOVERY_MIN_ERROR_RPM) {
            fastRecoveryActive = true;
        } else if (fastRecoveryActive
                && rawErrorRpm <= FEED_RECOVERY_EXIT_ERROR_RPM) {
            fastRecoveryActive = false;
        }

        if (!velocityFilterInitialized || fastRecoveryActive || wasFastRecoveryActive) {
            filteredActualTps = actualTPS;
            velocityFilterInitialized = true;
        } else {
            double filterAlpha = 1.0 - Math.pow(1.0 - VELOCITY_FILTER_ALPHA,
                    dt / VELOCITY_FILTER_PERIOD_SECONDS);
            filteredActualTps += filterAlpha * (actualTPS - filteredActualTps);
        }
        double errorTPS = targetTPS - filteredActualTps;
        double errorRpm = ticksPerSecondToRpm(errorTPS);

        // Do not carry positive recovery torque past the setpoint. Flywheel inertia
        // already continues accelerating briefly after the error changes sign.
        if (errorTPS * lastError < 0.0) {
            integralSum = 0.0;
        }

        pTerm = kP * errorTPS;
        double derivative = (errorTPS - lastError) / dt;
        dTerm = kD * derivative;
        fTerm = kF * targetTPS * voltageScale;

        // Reset stored torque outside the narrow steady-state zone. Inside the
        // zone, accept integration only when it does not push farther into a
        // saturated output. This removes the slow +RPM settle after spin-up.
        if (fastRecoveryActive || Math.abs(errorRpm) > INTEGRAL_ZONE_RPM) {
            integralSum = 0.0;
        } else {
            double candidateIntegralSum = clamp(
                    integralSum + errorTPS * dt,
                    -MAX_INTEGRAL_SUM, MAX_INTEGRAL_SUM);
            double candidateITerm = kI * candidateIntegralSum;
            double candidatePower = pTerm + candidateITerm + dTerm + fTerm;
            boolean pushesHighSaturation = candidatePower > 1.0 && errorTPS > 0;
            boolean pushesLowSaturation = candidatePower < 0.0 && errorTPS < 0;
            if (!pushesHighSaturation && !pushesLowSaturation) {
                integralSum = candidateIntegralSum;
            }
        }
        iTerm = kI * integralSum;

        double recoveryFraction = clamp(
                (rawErrorRpm - FEED_RECOVERY_EXIT_ERROR_RPM)
                        / (FEED_RECOVERY_FULL_ERROR_RPM - FEED_RECOVERY_EXIT_ERROR_RPM),
                0.0, 1.0);
        recoveryBoostPower = fastRecoveryActive
                ? FEED_RECOVERY_POWER_BOOST * recoveryFraction : 0.0;
        double motorPower = pTerm + iTerm + dTerm + fTerm + recoveryBoostPower;
        // A flywheel only needs forward power. Negative PID output would actively brake it.
        appliedPower = clamp(motorPower, 0.0, 1.0);
        robot.outtake.setPower(appliedPower);
        lastError = errorTPS;

        double actualRpm = ticksPerSecondToRpm(filteredActualTps);
        if (Math.abs(commandedRpm - targetRpm) <= 0.001
                && Math.abs(actualRpm - targetRpm) <= READY_TOLERANCE_RPM
                && Math.abs(ticksPerSecondToRpm(actualTPS) - targetRpm)
                <= READY_RAW_TOLERANCE_RPM) {
            readySeconds += dt;
        } else {
            readySeconds = 0;
        }
        atSpeed = readySeconds >= READY_STABLE_SECONDS;
    }

    public boolean isAtSpeed() {
        return atSpeed;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getCommandedRpm() {
        return commandedRpm;
    }

    public double getActualRpm() {
        return ticksPerSecondToRpm(robot.outtake.getVelocity());
    }

    public double getDistanceBucketIn() {
        return distanceBucketIn;
    }

    /** Changes this instance's gains immediately; intended for the temporary tuning OpMode. */
    public void setPidfGains(double kP, double kI, double kD, double kF) {
        this.kP = nonNegativeFinite(kP);
        this.kI = nonNegativeFinite(kI);
        this.kD = nonNegativeFinite(kD);
        this.kF = nonNegativeFinite(kF);
        resetPID();
    }

    public void resetPidfGains() {
        setPidfGains(DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, DEFAULT_KF);
    }

    public double getKp() {
        return kP;
    }

    public double getKi() {
        return kI;
    }

    public double getKd() {
        return kD;
    }

    public double getKf() {
        return kF;
    }

    public double getPTerm() {
        return pTerm;
    }

    public double getITerm() {
        return iTerm;
    }

    public double getDTerm() {
        return dTerm;
    }

    public double getFTerm() {
        return fTerm;
    }

    public double getRecoveryBoostPower() {
        return recoveryBoostPower;
    }

    public boolean isFastRecoveryActive() {
        return fastRecoveryActive;
    }

    public double getAppliedPower() {
        return appliedPower;
    }

    public java.util.Map<String, String> configSnapshot() {
        java.util.Map<String, String> config = new java.util.LinkedHashMap<>();
        config.put("shooter.kp", String.valueOf(kP));
        config.put("shooter.ki", String.valueOf(kI));
        config.put("shooter.kd", String.valueOf(kD));
        config.put("shooter.kf", String.valueOf(kF));
        config.put("shooter.feedforward_reference_volts", String.valueOf(FEEDFORWARD_REFERENCE_VOLTS));
        config.put("shooter.velocity_filter_alpha", String.valueOf(VELOCITY_FILTER_ALPHA));
        config.put("shooter.velocity_filter_period_seconds", String.valueOf(VELOCITY_FILTER_PERIOD_SECONDS));
        config.put("shooter.recovery_boost", String.valueOf(FEED_RECOVERY_POWER_BOOST));
        config.put("shooter.recovery_full_error_rpm", String.valueOf(FEED_RECOVERY_FULL_ERROR_RPM));
        config.put("shooter.recovery_entry_error_rpm", String.valueOf(FEED_RECOVERY_MIN_ERROR_RPM));
        config.put("shooter.recovery_exit_error_rpm", String.valueOf(FEED_RECOVERY_EXIT_ERROR_RPM));
        config.put("shooter.ready_tolerance_rpm", String.valueOf(READY_TOLERANCE_RPM));
        config.put("shooter.ready_raw_tolerance_rpm", String.valueOf(READY_RAW_TOLERANCE_RPM));
        config.put("shooter.ready_stable_seconds", String.valueOf(READY_STABLE_SECONDS));
        return config;
    }

    /** Adds the complete controller state to a flight-recorder row for PIDF tuning. */
    public void logTo(FlightRecorder recorder) {
        double actualRpm = getActualRpm();
        recorder.put("shoot_enabled", enabled);
        recorder.put("shoot_target_rpm", targetRpm);
        recorder.put("shoot_distance_bucket_in", distanceBucketIn);
        recorder.put("shoot_cmd_rpm", commandedRpm);
        recorder.put("shoot_actual_rpm", actualRpm);
        recorder.put("shoot_control_rpm", ticksPerSecondToRpm(filteredActualTps));
        recorder.put("shoot_error_rpm", targetRpm - actualRpm);
        recorder.put("shoot_at_speed", atSpeed);
        recorder.put("shoot_power", appliedPower);
        recorder.put("shoot_p", pTerm);
        recorder.put("shoot_i", iTerm);
        recorder.put("shoot_d", dTerm);
        recorder.put("shoot_f", fTerm);
        recorder.put("shoot_fast_recovery", fastRecoveryActive);
        recorder.put("shoot_recovery_boost", recoveryBoostPower);
        recorder.put("shoot_kp", kP);
        recorder.put("shoot_ki", kI);
        recorder.put("shoot_kd", kD);
        recorder.put("shoot_kf", kF);
        recorder.put("shoot_kp_micro", kP * 1e6);
        recorder.put("shoot_ki_micro", kI * 1e6);
        recorder.put("shoot_kd_micro", kD * 1e6);
        recorder.put("shoot_kf_micro", kF * 1e6);
        recorder.put("shoot_batt_v", batteryVolts);
        recorder.put("shoot_voltage_scale", voltageScale);
        recorder.put("shoot_ready_ms", readySeconds * 1000.0);
    }

    public void stop() {
        enabled = false;
        commandedRpm = 0;
        readySeconds = 0;
        atSpeed = false;
        stopFlywheel();
    }

    private void stopFlywheel() {
        robot.outtake.setPower(0);
        pTerm = 0;
        iTerm = 0;
        dTerm = 0;
        fTerm = 0;
        recoveryBoostPower = 0;
        fastRecoveryActive = false;
        appliedPower = 0;
        batterySampleSeconds = BATTERY_SAMPLE_SECONDS;
        voltageScale = 1.0;
        resetPID();
    }

    private void resetPID() {
        integralSum = 0.0;
        lastError = 0.0;
        filteredActualTps = 0.0;
        velocityFilterInitialized = false;
        fastRecoveryActive = false;
        readySeconds = 0;
        atSpeed = false;
    }

    private double rpmToTicksPerSecond(double rpm) {
        return rpm * MOTOR_REVS_PER_OUTTAKE_REV
                * MOTOR_TICKS_PER_REVOLUTION / 60.0;
    }

    private double ticksPerSecondToRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0
                / (MOTOR_TICKS_PER_REVOLUTION * MOTOR_REVS_PER_OUTTAKE_REV);
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private double nonNegativeFinite(double value) {
        return Double.isFinite(value) ? Math.max(0, value) : 0;
    }

}
```

### TurretPositionController.java

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/TurretPositionController.java`.

```java
package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Pure turret motor controller. Target selection, vision, odometry, limits,
 * and hardware writes deliberately live outside this class.
 */
final class TurretPositionController {

    static final class Output {
        final double proportional;
        final double damping;
        final double staticFriction;
        final double power;

        Output(double proportional, double damping, double staticFriction, double power) {
            this.proportional = proportional;
            this.damping = damping;
            this.staticFriction = staticFriction;
            this.power = power;
        }
    }

    Output calculate(
            double positionErrorTicks,
            double targetVelocityTicksPerSecond,
            double measuredVelocityTicksPerSecond,
            double positionKp,
            double velocityKd,
            double staticFrictionPower,
            double positionToleranceTicks) {
        boolean withinPositionTolerance = Math.abs(positionErrorTicks)
                <= Math.max(0, positionToleranceTicks);
        if (withinPositionTolerance && Math.abs(targetVelocityTicksPerSecond) < 2.0
                && Math.abs(measuredVelocityTicksPerSecond) < 2.0) {
            return new Output(0, 0, 0, 0);
        }

        double proportional = withinPositionTolerance ? 0 : positionKp * positionErrorTicks;
        // Damping relative to the requested velocity both damps overshoot while stopped
        // and supplies the velocity feedforward needed to follow a moving target.
        double damping = velocityKd
                * (targetVelocityTicksPerSecond - measuredVelocityTicksPerSecond);
        double motionDemand = proportional + damping;
        double staticFriction = staticFrictionPower == 0 || motionDemand == 0 ? 0
                : Math.copySign(Math.abs(staticFrictionPower), motionDemand);
        return new Output(
                proportional,
                damping,
                staticFriction,
                proportional + damping + staticFriction);
    }
}
```

### turretSubsystem.java

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/subsystems/turretSubsystem.java`.

```java
package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.hardware.OdometryConfig;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Deque;
import java.util.List;

/** Owns AprilTag/odometry hive tracking and turret motor control. */
@Config
public class turretSubsystem {

    // ========================= VALUES TO CALIBRATE =========================

    /** Displayed by the test TeleOp so the deployed tuning profile is verifiable. */
    public static final String TUNE_VERSION = "clean-v33-motion-aware-center-aim";

    /** Limelight AprilTag pipeline number. */
    public static final int APRILTAG_PIPELINE = 1;

    public enum Alliance { RED, BLUE }

    /** The one authoritative source currently allowed to command the turret. */
    public enum TrackingState {
        MANUAL,
        VISION,
        LANDMARK,
        ODOMETRY,
        HOLD,
        FAULT
    }

    /** First AprilTag ID in each four-tag CELL cluster. */
    public static final int RED_SCORING_CLUSTER_FIRST_ID = 30;
    public static final int RED_AUDIENCE_CLUSTER_FIRST_ID = 34;
    public static final int BLUE_AUDIENCE_CLUSTER_FIRST_ID = 38;
    public static final int BLUE_SCORING_CLUSTER_FIRST_ID = 42;

    /**
     * Mirrored aim bias about robot-forward. Above 1.0 aims farther left/right;
     * below 1.0 aims inward. Matches bearing scaling through +/-90 degrees,
     * then tapers the bias to zero at the rear for continuous full-turn wrapping.
     * Encoder gearing remains calibrated separately with TICKS_PER_DEGREE.
     */
    public static double AIM_ANGLE_SCALE = 1.01;

    /**
     * Constant left/right calibration applied after AIM_ANGLE_SCALE.
     * Positive values move the requested target toward increasing turret ticks.
     * Use the turret test OpMode's live trim to find this value, then copy the
     * resulting total offset here for competition.
     */
    public static double AIM_OFFSET_DEG = 0.0;

    /** Optional per-tag heights, in the same order. Empty uses DEFAULT_TAG_HEIGHT_IN. */
    public static final double[] TAG_HEIGHTS_IN = {};

    /** Encoder ticks per degree (System 1 calibrated value). */
    public static final double TICKS_PER_DEGREE = 1.77;

    /** Flip this sign if the turret corrects away from the target. */
    public static final double AIM_DIRECTION_SIGN = 1.0;

    /** Flip this sign if motor power and encoder tick direction disagree. */
    public static final double MOTOR_DIRECTION_SIGN = 1.0;

    /** Encoder safety limits. */
    public static final int MIN_TURRET_TICKS = -115;
    public static final int MAX_TURRET_TICKS = 600;
    /** A true relative-position overrun stops all power until the turret is safely re-zeroed. */
    public static final int HARD_LIMIT_OVERRUN_TICKS = 25;
    public static final double MAX_TURRET_POWER = 0.90;
    /** One physical turret revolution, used to choose a reachable equivalent angle. */
    public static final double TURRET_TICKS_PER_REVOLUTION = 360.0 * TICKS_PER_DEGREE;

    /**
     * Camera geometry for calculating horizontal floor distance. These are deliberately
     * non-final so they can be calibrated from FTC Dashboard while normal TeleOp runs.
     * Pitch is positive UP from horizontal; it is the Limelight mount angle, not the
     * 30-degree HIVE tag-plane angle.
     */
    public static double CAMERA_HEIGHT_IN = 15.0;
    public static double DEFAULT_TAG_HEIGHT_IN = 50.9;
    public static double CAMERA_UP_ANGLE_DEG = 35;
    /**
     * True when the Limelight is rolled 180 degrees around its optical axis.
     * Limelight stream rotation is display-only, so the 2D tx and ty values must be
     * corrected in targeting code. The 3D target pose already supplies the roll used
     * to distinguish the two BIOBUZZ CELL directions and must not be rotated again.
     * The physical upward pitch above remains positive and does not change sign.
     */
    public static boolean CAMERA_UPSIDE_DOWN = false;

    /**
     * Physical horizontal separation between the parallel camera and shooter axes.
     * Positive means the Limelight is to the shooter's left when looking forward.
     */
    public static double CAMERA_LEFT_OF_SHOOTER_IN = 0; // CHANGED TO 0 FOR NEW TURRET DESIGN, WAS 3.5

    /**
     * Symmetric bank aim used to reduce backspin. A shooter on the right aims
     * left of center; a shooter on the left aims right. Even at center the aim
     * stays BANK_AIM_CENTER_OFFSET_IN to one side. The chosen side is latched
     * until the shooter crosses the opposite hysteresis boundary and the hold
     * timer has expired, preventing noisy center measurements from side-chattering.
     */
    public static double BANK_AIM_CENTER_OFFSET_IN = 0.0;
    public static double BANK_AIM_MAX_OFFSET_IN = 0.0;
    public static double BANK_AIM_FULL_SIDE_IN = 3.0;//
    public static double BANK_AIM_SWITCH_HYSTERESIS_IN = 3.0;
    public static double BANK_AIM_SWITCH_HOLD_MS = 750.0;
    /** One filter for side-position geometry; the bank command itself is not filtered again. */
    private static final double SIDE_AIM_FILTER_ALPHA = 0.25;

    /**
     * Official BIOBUZZ tag X positions relative to the CELL opening. Camera-to-shooter
     * displacement is applied separately so its correction changes correctly with range.
     */
    public static final double[] CLUSTER_TAG_X_OFFSETS_IN = {
            -6.50, -2.75, 2.75, 6.50
    };
    public static final double CLUSTER_AIM_POINT_FORWARD_OF_TAGS_IN = 7.1874;
    /** Official SDK Z offset: tag centers are this far below the opening origin. */
    public static final double CLUSTER_AIM_POINT_ABOVE_TAGS_IN = 5.622;

    /**
     * The complete motor tuning surface: position P, target-relative velocity
     * control, and breakaway power. There is intentionally no integral term.
     */
    public static double POSITION_KP = 0.032;
    public static double VELOCITY_KD = 0.0030;
    /** Small breakaway assist for the rebuilt belt drive. */
    public static double STATIC_FRICTION_POWER = 0.025;
    private static final double POSITION_TOLERANCE_TICKS = 2.0;
    public static final double MOTOR_VELOCITY_FILTER_ALPHA = 0.35;
    /**
     * If the turret cannot move near the target, stop driving it instead of
     * heating the motor indefinitely. A moved setpoint automatically retries.
     */
    private static final double NEAR_TARGET_STALL_WINDOW_TICKS = 8.0;
    private static final double NEAR_TARGET_STALL_MAX_VELOCITY_TPS = 3.0;
    private static final double NEAR_TARGET_STALL_TIMEOUT_MS = 500.0;
    private static final double NEAR_TARGET_STALL_RETRY_DELTA_TICKS = 3.0;

    /** Ready = vision error small for N frames AND turret physically settled. */
    public static final double AIM_TOLERANCE_DEG = 0.90;
    public static final int AIM_STABLE_FRAMES = 2;
    public static final double READY_POSITION_TOL_TICKS = 2.0;
    public static final double READY_MAX_VELOCITY_TPS = 60.0;

    /** Match the image correction to its own capture-time encoder sample. */
    private static final int TX_MEDIAN_WINDOW = 1;

    /**
     * Uses the encoder position at the moment the camera frame was captured,
     * so a moving turret does not over-correct from a stale image. This is what
     * allows the higher vision gains above without oscillation.
     */
    public static final boolean LATENCY_COMPENSATION_ENABLED = true;

    /**
     * Store the observed hive as one field-space point. Vision corrects that
     * point; odometry converts it back to a live robot-relative bearing every
     * loop, including while the tag is hidden or the robot crosses the field.
     */
    public static boolean ODOMETRY_FUSION_ENABLED = true;
    /** One fixed filter for the saved field target. Live vision itself remains authoritative. */
    private static final double FIELD_TARGET_FILTER_ALPHA = 0.20;
    /** Large target jumps must agree for several frames before replacing hive memory. */
    public static final double FUSION_REJECT_DEG = 5.0;
    public static final double FUSION_REJECT_IN = 10.0;
    public static final int FUSION_RESEED_CONFIRM_FRAMES = 3;
    public static final double FUSION_CONFIRM_MATCH_IN = 8.0;
    public static final double FUSION_CONFIRM_MAX_GAP_MS = 200.0;
    /** Likewise, do not switch to the other hive cluster from one incorrect tag frame. */
    public static final int CLUSTER_SWITCH_CONFIRM_FRAMES = 3;
    /**
     * A non-target cluster may correct the remembered target only after it was
     * seen in the same frame as that target. BIOBUZZ clusters move, so this is
     * a learned relative landmark, not absolute AprilTag field localization.
     */
    public static final boolean LANDMARK_ASSIST_ENABLED = true;
    public static final double LANDMARK_ROLL_MATCH_DEG = 12.0;
    public static final double LANDMARK_MAX_LINK_AGE_MS = 30000.0;
    public static final int LANDMARK_STABLE_FRAMES = 2;
    /**
     * Predict target bearing through the turret's mechanical response delay.
     * Capture latency is already removed by capture-time pose/encoder history.
     */
    public static boolean VELOCITY_PREDICTION_ENABLED = true;
    public static double VELOCITY_PREDICTION_LOOKAHEAD_MS = 80.0;
    public static double VELOCITY_PREDICTION_MAX_LEAD_DEG = 6.0;
    private static final double FUSION_RATE_FILTER_ALPHA = 0.65;
    private static final double POSE_HISTORY_MS = 600.0;
    /**
     * Odometry sample guards (v5 calibration log: the X pod reported
     * FAULT_X_POD_NOT_DETECTED and caught up in 5-10 in jumps, plus BAD_READ blips).
     * A sample is rejected when the Pinpoint status is not READY, or the pose jumps
     * farther than physically possible between reads.
     */
    private static final double ODO_MAX_SPEED_IN_PER_S = 80.0;
    private static final double ODO_JUMP_SLACK_IN = 1.5;
    private static final double ODO_MAX_HEADING_DEG_PER_S = 720.0;
    private static final double ODO_HEADING_JUMP_SLACK_DEG = 5.0;
    private static final int ODO_RESYNC_AFTER_JUMPS = 3;
    /** Pose is declared invalid when no good sample arrived for this long. */
    private static final double ODO_STALE_MS = 300.0;

    /** Robot counts as "stopped" below both of these (used for stop->ready timing). */
    public static final double STOPPED_SPEED_IN_PER_S = 2.0;
    public static final double STOPPED_HEADING_DEG_PER_S = 5.0;
    /** Must exceed these to count as moving again (hysteresis), and hold for the debounce time. */
    public static final double MOVING_SPEED_IN_PER_S = 5.0;
    public static final double MOVING_HEADING_DEG_PER_S = 12.0;
    public static final double STOP_DEBOUNCE_MS = 80.0;

    /**
     * Pinpoint I2C costs ~5 ms per read (measured), the biggest loop item.
     * Reading every Nth loop keeps odometry fresh enough (<~30 ms old) while
     * freeing ~3 ms/loop on average.
     */
    public static final int ODOMETRY_READ_EVERY_N_LOOPS = 2;

    /** Odometry sign settings. */
    public static final double ODOMETRY_FORWARD_SIGN = 1.0;
    public static final double ODOMETRY_LEFT_SIGN = 1.0;
    public static final double ODOMETRY_HEADING_SIGN = 1.0;
    public static final double ODOMETRY_BEARING_SIGN = -1.0;
    // ========================= NORMAL CONSTANTS =========================

    private static final long MAX_RESULT_AGE_MS = 120;
    /**
     * Odometry may bridge a short dropped frame, but aim-ready requires a recent
     * direct target or learned-landmark correction. This does not gate the feeder.
     */
    public static double VISUAL_READY_MAX_AGE_MS = 250.0;
    private static final long HOLD_AFTER_TARGET_LOSS_MS = 350;
    private static final double MIN_DISTANCE_ANGLE_DEG = 2.0;
    /** Includes the roughly 204-inch diagonal of the 12-foot field, plus measurement margin. */
    private static final double MAX_DISTANCE_IN = 230.0;
    private static final double DISTANCE_FILTER_ALPHA = 0.25;
    /** Hold the last trusted range while a ball/transfer can shake or block the camera. */
    private static final double DISTANCE_SHOT_FREEZE_MS = 300.0;
    /**
     * Ty range is responsive enough for RPM but too noisy to recompute horizontal
     * camera parallax directly every frame. Filter only the depth used for aiming.
     */
    private static final double AIM_DEPTH_FILTER_ALPHA_STILL = 0.12;
    private static final double AIM_DEPTH_FILTER_ALPHA_MOVING = 0.65;
    private static final double AIM_DEPTH_RESEED_DELTA_IN = 36.0;
    /** A stationary robot cannot physically change range this far between vision frames. */
    private static final double STATIONARY_DISTANCE_OUTLIER_IN = 12.0;
    /** Even at full drive speed, a larger frame-to-frame jump is a bad edge-tag reading. */
    private static final double MOVING_DISTANCE_OUTLIER_IN = 40.0;
    /** A persistent new target-tag range replaces a stale protected RPM range. */
    public static final int DISTANCE_RESEED_CONFIRM_FRAMES = 3;
    public static final double DISTANCE_RESEED_MATCH_IN = 10.0;
    public static double MAX_TARGET_RATE_DEG_PER_SEC = 450.0;
    private static final double EXTRA_LATENCY_MS = 10.0;
    private static final double ENCODER_HISTORY_MS = 400.0;
    /**
     * goBILDA RGB Indicator Light solid colors with Hardware's 600-2400 us range.
     * Every value is deliberately inside the approximately 1100-1900 us color
     * band rather than on an OFF boundary.
     *
     * Blue   = manual aim
     * Red    = auto aim is not settled
     * Yellow = settled using saved odometry target; no live Limelight confidence
     * Green  = settled with a stable live Limelight target
     */
    public static final double LED_MANUAL_POSITION = 0.611;       // ~1700 us: blue
    private static final double LED_ALIGNING_POSITION = 0.300;    // ~1140 us: red
    private static final double LED_ODOMETRY_POSITION = 0.389;    // ~1300 us: yellow
    private static final double LED_VISION_LOCK_POSITION = 0.500; // 1500 us: green
    private static final double LED_MIN_POSITION_CHANGE = 0.004;

    private final Hardware robot;
    private final DcMotorEx turretMotor;
    private final TurretPositionController positionController = new TurretPositionController();
    private final ElapsedTime clock = new ElapsedTime();
    private final Deque<double[]> encoderHistory = new ArrayDeque<>();
    private final double[] txHistory = new double[TX_MEDIAN_WINDOW];
    private final double[] distanceHistory = new double[5];

    private boolean autoAimEnabled;
    private double manualPower;
    /** Test-only trim owned by this subsystem instance; a new OpMode starts at zero. */
    private double runtimeAimTrimDeg;
    private int selectedTagId = -1;
    private Alliance alliance = Alliance.BLUE;
    private int selectedClusterFirstId = -1;
    private double selectedClusterRollDeg = Double.NaN;
    private double cameraSideOfClusterIn = Double.NaN;
    private double shooterSideOfClusterIn = Double.NaN;
    private double bankAimOffsetIn;
    /** -1 aims left of the hive, +1 aims right, 0 means not selected yet. */
    private int bankAimTargetSideSign;
    private double lastBankAimSideSwitchMs = Double.NEGATIVE_INFINITY;
    /** Current angular correction applied after center-of-hive odometry fusion. */
    private double bankAimCorrectionDeg;
    private String visibleTagIds = "none";
    private int visibleTagCount;
    private int allVisibleTagCount;
    private int visibleTagMask;
    private int visibleClusterCount;
    private boolean clusterGeometryValid;
    private double lastClusterTagPlaneDepthIn = Double.NaN;
    private double lastFrameTimestamp = -1;
    private double lastTargetSeenMs = -1;

    private int txHistoryCount;
    private int distanceHistoryCount;
    private double filteredTxDeg;
    private double filteredDistanceIn;
    private double pendingDistanceIn = Double.NaN;
    private int pendingDistanceFrames;
    private double rawDistanceIn = Double.NaN;
    private boolean distanceInitialized;
    private double lastTransferFeedMs = -1;
    private boolean distanceFrozenAfterShot;

    private double robotForwardVelocityInPerSec;
    private double robotLeftVelocityInPerSec;
    private double robotHeadingRateRadPerSec;
    private double robotFieldXIn;
    private double robotFieldYIn;
    private double robotFieldHeadingRad;
    private double lastRobotBearingDeg = Double.NaN;
    private boolean odometryRateValid;
    private boolean odometryPoseValid;

    /** True while a saved field-space hive is driving aim without live vision. */
    private boolean odometryTrackingActive;
    private TrackingState trackingState = TrackingState.MANUAL;
    private TrackingState lastTrackingStateForEvents = TrackingState.MANUAL;
    private String trackingStateReason = "manual control";

    private boolean targetVisible;
    /** Direct frame and fused field target currently agree, so prediction is safe. */
    private boolean directVisionFusionTrusted;
    private boolean aimReady;
    private int stableAimFrames;
    private double lastVisionErrorDeg;
    private double lastLatencyMs;

    private double targetTicks;
    /** Latest complete vision solution, kept separate from the active command source. */
    private double visionTargetTicks = Double.NaN;
    private double visionSolutionTimeMs = -1;
    private double visionSolutionBearingDeg = Double.NaN;
    /** Reachable encoder representation of targetTicks, after wrapping/clamping. */
    private double controlTargetTicks;
    private double targetVelocityTicksPerSecond;
    private boolean targetTicksInitialized;
    private double appliedPower;
    private double filteredMotorVelocityTicksPerSecond;
    private boolean motorVelocityInitialized;
    private double nearTargetStallSinceMs = -1;
    private double nearTargetStallSetpointTicks = Double.NaN;
    private boolean nearTargetStallHolding;

    // ---- diagnostics (read by logTo / events)
    private FlightRecorder rec;
    private int lastTicks;
    private double rawMotorVelocityTps;
    private long loopCount;
    private double dbgDtMs;
    private double dbgOdoUs, dbgVisionUs, dbgControlUs, dbgUpdateUs;
    private boolean newFrameThisLoop;
    private boolean odometryEverRead;
    private final java.util.ArrayDeque<double[]> poseHistory = new java.util.ArrayDeque<>();
    private double odoReadUs;
    private int odoStatusOrdinal;
    private long odoStatusRejects, odoJumpRejects;
    private int odoConsecutiveJumps;
    private double lastGoodOdoMs = -1;
    private double lastGoodX = Double.NaN, lastGoodY = Double.NaN;
    private double lastGoodHeadingRad = Double.NaN, lastGoodReadMs;
    private int lastOdoStatusForEvents = 1;
    private long poseHistoryMisses;
    // fusion
    private boolean fusValid;
    private double fusX, fusY;
    private int fusFrames;
    private double fusMeasX = Double.NaN, fusMeasY = Double.NaN;
    private double fusResidDeg = Double.NaN, fusResidIn = Double.NaN;
    private double fusBearingDeg = Double.NaN, fusDistanceIn = Double.NaN;
    private double fusTargetTicks = Double.NaN;
    private double fusRateDps;
    private double fusPrevBearingMs = -1;
    private long fusReseeds;
    private double fusPendingX = Double.NaN, fusPendingY = Double.NaN;
    private double fusPendingLastMs = -1;
    private int fusPendingFrames;
    private String fusPendingSource = "";
    private double fusMinusMeasTicks = Double.NaN;
    private double lastOdoReadMs;
    private double lastWrittenPower = Double.NaN;
    private double stopCandidateSinceMs = -1, moveCandidateSinceMs = -1;
    private boolean targetClamped;
    private boolean targetWrapped;
    /** Stop selected while the requested bearing crosses the turret's unreachable sector. */
    private double blindSectorHoldTicks = Double.NaN;
    /** Selected soft-stop exit while the target is inside the unreachable rear sector. */
    private int pendingClusterFirstId = -1;
    private int pendingClusterFrames;
    private double pendingClusterLastFrameTimestamp = Double.NaN;
    private static final int CLUSTER_SLOT_COUNT = 4;
    private final boolean[] landmarkLinkValid = new boolean[CLUSTER_SLOT_COUNT];
    private final double[] landmarkToTargetXIn = new double[CLUSTER_SLOT_COUNT];
    private final double[] landmarkToTargetYIn = new double[CLUSTER_SLOT_COUNT];
    private final double[] landmarkReferenceRollDeg = new double[CLUSTER_SLOT_COUNT];
    private final double[] landmarkLinkLearnedMs = new double[CLUSTER_SLOT_COUNT];
    private int landmarkLinksTargetClusterFirstId = -1;
    private boolean landmarkVisionActive;
    private int landmarkSourceClusterFirstId = -1;
    private int landmarkStableFrames;
    private double lastLandmarkAssistMs = -1;
    private double predictionLeadDeg;
    private long framesTotal;
    private double lastFrameWallMs = -1;
    private double frameIntervalMs;
    private double dbgStaleness, dbgCaptureLat, dbgTargetingLat, dbgPipelineLat;
    private double dbgRawTxDeg, dbgTicksAtCapture, dbgTurretMoveDeg, dbgGain, dbgMeasuredTargetTicks;
    private double dbgRobotMoveDeg;
    private double dbgVisionMotionDeltaDeg;
    private double dbgRawBearingDeg, dbgCalibratedBearingDeg;
    private double dbgRequestedTargetTicks;
    private double dbgP, dbgD, dbgStiction, dbgScale, dbgRawPower;
    private double dbgDesiredPower;
    private boolean dbgSaturated;
    private double robotSpeedInPerSec;
    private boolean robotStopped = true;
    private double stoppedSinceMs = -1;
    private double autoAimOnMs = -1;
    private double readyAfterStopMs = Double.NaN;
    private double readyAfterEnableMs = Double.NaN;
    /** Last time a direct or landmark source had enough stable frames for readiness. */
    private double lastStableVisualMs = -1;
    private boolean readyReported;
    private boolean lastTargetVisibleForEvents;
    private boolean lastAtLimitForEvents;
    private boolean lastClampedForEvents;
    private boolean lastWrappedForEvents;
    private boolean hardLimitFault;
    private boolean lastHardLimitFaultForEvents;
    private double lastBatteryV = Double.NaN;
    private double lastCurrentA = Double.NaN;
    private double lastSlowSampleMs = -1000;
    private double lastBatterySampleMs = -1000;
    private double indicatorPosition = Double.NaN;
    private int reportedVisionPipeline = -1;
    private boolean visionPipelineReady;
    private boolean lastPipelineSwitchSucceeded;

    public turretSubsystem(Hardware robot) {
        this.robot = robot;
        turretMotor = robot.turret;
        // Never carry a stale command into this subsystem's initialization.
        turretMotor.setPower(0);
        clock.reset();
        lastPipelineSwitchSucceeded = robot.limelight.pipelineSwitch(APRILTAG_PIPELINE);
        robot.limelight.setPollRateHz(100);
        robot.limelight.start();
        writeIndicatorPosition(LED_MANUAL_POSITION);
    }

    public void refreshVisionPipeline() {
        if (visionPipelineReady) return;
        checkVisionPipeline(robot.limelight.getLatestResult());
    }

    private void checkVisionPipeline(LLResult result) {
        if (visionPipelineReady) return;
        reportedVisionPipeline = result == null ? -1 : result.getPipelineIndex();
        visionPipelineReady = result != null
                && result.getStaleness() >= 0
                && result.getStaleness() < MAX_RESULT_AGE_MS
                && reportedVisionPipeline == APRILTAG_PIPELINE;
        if (visionPipelineReady) {
            event("LIMELIGHT_PIPELINE_CONFIRMED pipeline=" + reportedVisionPipeline
                    + " switchAccepted=" + lastPipelineSwitchSucceeded);
        }
    }

    public String getVisionPipelineStatus() {
        if (visionPipelineReady) return "OK: pipeline " + APRILTAG_PIPELINE + " (startup confirmed)";
        return "WAITING: expected " + APRILTAG_PIPELINE
                + ", reported " + (reportedVisionPipeline < 0 ? "unknown"
                        : String.valueOf(reportedVisionPipeline))
                + "; switch " + (lastPipelineSwitchSucceeded ? "accepted; awaiting fresh frame"
                        : "FAILED; re-INIT to retry");
    }

    public void setAutoAimEnabled(boolean enabled) {
        if (autoAimEnabled == enabled) return;
        autoAimEnabled = enabled;
        autoAimOnMs = enabled ? clock.milliseconds() : -1;
        readyAfterEnableMs = Double.NaN;
        readyAfterStopMs = Double.NaN;
        readyReported = false;
        event("AUTOAIM " + (enabled ? "ON" : "OFF") + " ticks=" + lastTicks
                + " visible=" + targetVisible + " robotStopped=" + robotStopped);
        targetTicksInitialized = false;
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        stableAimFrames = 0;
        aimReady = false;
        resetMeasurementHistory(true);
    }

    public void setManualPower(double power) {
        manualPower = clamp(power, -MAX_TURRET_POWER, MAX_TURRET_POWER);
    }

    public void setAlliance(Alliance alliance) {
        if (alliance == null || this.alliance == alliance) return;
        this.alliance = alliance;
        selectedClusterFirstId = -1;
        selectedClusterRollDeg = Double.NaN;
        resetSideAim();
        selectedTagId = -1;
        targetVisible = false;
        directVisionFusionTrusted = false;
        targetTicksInitialized = false;
        fusValid = false;
        clearLandmarkLinks();
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        clearFusionPending();
        clearPendingCluster();
        resetMeasurementHistory(false);
    }

    /**
     * Convenience entry point for adding the turret to another TeleOp. This
     * also updates Pinpoint odometry and Limelight tracking internally.
     */
    public void update(double dtSeconds, boolean autoAimEnabled, double manualPower) {
        setAutoAimEnabled(autoAimEnabled);
        setManualPower(manualPower);
        update(dtSeconds);
    }

    /**
     * Defines the current physical angle as the center of the software limits.
     * Call only when the turret is at its intended forward/center position.
     */
    public void zeroAtCurrentPosition() {
        turretMotor.setPower(0);
        lastWrittenPower = 0;
        robot.setTurretCurrentPositionAsZero();
        // The saved hive is a field-space point, independent of encoder zero.
        // Reprocess vision immediately so no target from the old tick frame survives.
        hardLimitFault = false;
        targetTicks = 0;
        controlTargetTicks = 0;
        targetVelocityTicksPerSecond = 0;
        targetTicksInitialized = false;
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        appliedPower = 0;
        manualPower = 0;
        encoderHistory.clear();
        motorVelocityInitialized = false;
        clearLandmarkLinks();
        resetMeasurementHistory(true);
    }

    /** Call once per OpMode loop. */
    public void update(double dtSeconds) {
        long updateStartNs = System.nanoTime();
        loopCount++;
        dbgDtMs = dtSeconds * 1000.0;
        double dt = clamp(dtSeconds, 0.001, 0.100);
        double nowMs = clock.milliseconds();
        if (robot.transfer.getPower() > 0.05) lastTransferFeedMs = nowMs;
        distanceFrozenAfterShot = lastTransferFeedMs >= 0
                && nowMs - lastTransferFeedMs < DISTANCE_SHOT_FREEZE_MS;
        int currentTicks = robot.getTurretPositionTicks();
        lastTicks = currentTicks;
        hardLimitFault = currentTicks < MIN_TURRET_TICKS - HARD_LIMIT_OVERRUN_TICKS
                || currentTicks > MAX_TURRET_TICKS + HARD_LIMIT_OVERRUN_TICKS;
        updateFilteredMotorVelocity();

        long t0 = System.nanoTime();
        updateOdometry();
        if (lastGoodOdoMs < 0 || nowMs - lastGoodOdoMs > ODO_STALE_MS) {
            odometryPoseValid = false;
            odometryRateValid = false;
        }
        long t1 = System.nanoTime();
        updateStoppedState(nowMs);
        saveEncoderSample(nowMs, currentTicks);
        newFrameThisLoop = false;
        updateVision(nowMs, currentTicks);
        updateFusionPrediction();
        updateTrackingState(nowMs);
        long t2 = System.nanoTime();

        if (autoAimEnabled) {
            applyAutomaticControl(nowMs, currentTicks);
        } else {
            applyManualControl(currentTicks);
        }
        updateReadyState(nowMs, currentTicks);
        updateIndicator();
        emitTransitionEvents(nowMs, currentTicks);
        long t3 = System.nanoTime();

        dbgOdoUs = (t1 - t0) / 1000.0;
        dbgVisionUs = (t2 - t1) / 1000.0;
        dbgControlUs = (t3 - t2) / 1000.0;
        dbgUpdateUs = (t3 - updateStartNs) / 1000.0;
    }

    /**
     * Selects exactly one command source. Vision always wins while visible.
     * A very short dropout holds the last vision setpoint so a single missed
     * camera frame cannot make the command chatter between vision and odometry.
     * A real loss then falls back to the saved field target through odometry.
     */
    private void updateTrackingState(double nowMs) {
        if (hardLimitFault) {
            trackingState = TrackingState.FAULT;
            trackingStateReason = "encoder outside hard limit";
        } else if (!autoAimEnabled) {
            trackingState = TrackingState.MANUAL;
            trackingStateReason = "driver control";
        } else if (targetVisible) {
            trackingState = TrackingState.VISION;
            trackingStateReason = "fresh allowed AprilTag";
        } else if (pendingClusterFrames > 0) {
            trackingState = TrackingState.HOLD;
            trackingStateReason = "confirming upward CELL switch";
        } else if (ODOMETRY_FUSION_ENABLED
                && landmarkVisionActive
                && lastLandmarkAssistMs >= 0
                && nowMs - lastLandmarkAssistMs <= MAX_RESULT_AGE_MS
                && fusValid && odometryPoseValid && Double.isFinite(fusTargetTicks)) {
            trackingState = TrackingState.LANDMARK;
            trackingStateReason = "non-target tag correcting saved CELL";
        } else if (lastTargetSeenMs >= 0
                && nowMs - lastTargetSeenMs <= MAX_RESULT_AGE_MS
                && !isOdometryMotionActive()) {
            trackingState = TrackingState.HOLD;
            trackingStateReason = "brief vision dropout";
        } else if (ODOMETRY_FUSION_ENABLED
                && fusValid
                && odometryPoseValid && Double.isFinite(fusTargetTicks)) {
            trackingState = TrackingState.ODOMETRY;
            trackingStateReason = "reacquiring saved hive with odometry";
        } else {
            trackingState = TrackingState.HOLD;
            if (!fusValid) {
                trackingStateReason = "no saved hive";
            } else if (!odometryPoseValid) {
                trackingStateReason = "odometry unavailable";
            } else {
                trackingStateReason = "fallback disabled or invalid";
            }
        }
        odometryTrackingActive = trackingState == TrackingState.ODOMETRY;
    }

    /** Stopped/moving state from Pinpoint with hysteresis + debounce, used to time "stop -> ready". */
    private void updateStoppedState(double nowMs) {
        if (!odometryRateValid) return;
        robotSpeedInPerSec = Math.hypot(robotForwardVelocityInPerSec, robotLeftVelocityInPerSec);
        double hr = Math.abs(Math.toDegrees(robotHeadingRateRadPerSec));
        boolean stillNow = robotSpeedInPerSec < STOPPED_SPEED_IN_PER_S && hr < STOPPED_HEADING_DEG_PER_S;
        boolean movingNow = robotSpeedInPerSec > MOVING_SPEED_IN_PER_S || hr > MOVING_HEADING_DEG_PER_S;

        stopCandidateSinceMs = stillNow ? (stopCandidateSinceMs < 0 ? nowMs : stopCandidateSinceMs) : -1;
        moveCandidateSinceMs = movingNow ? (moveCandidateSinceMs < 0 ? nowMs : moveCandidateSinceMs) : -1;

        if (!robotStopped && stopCandidateSinceMs >= 0
                && nowMs - stopCandidateSinceMs >= STOP_DEBOUNCE_MS) {
            robotStopped = true;
            // Credit the stop to when it really began, not after the debounce.
            stoppedSinceMs = stopCandidateSinceMs;
            readyAfterStopMs = Double.NaN;
            readyReported = false;
            event(String.format(java.util.Locale.US,
                    "ROBOT_STOPPED ticks=%d visible=%s ready=%s visErr=%+.2f",
                    lastTicks, targetVisible, aimReady, lastVisionErrorDeg));
        } else if (robotStopped && moveCandidateSinceMs >= 0
                && nowMs - moveCandidateSinceMs >= STOP_DEBOUNCE_MS) {
            robotStopped = false;
            stoppedSinceMs = -1;
            event(String.format(java.util.Locale.US,
                    "ROBOT_MOVING speed=%.1f in/s hdgRate=%.1f", robotSpeedInPerSec, hr));
        }
    }

    /**
     * Ready needs a recent visual correction, a stable source, and a settled
     * turret. Odometry keeps aiming through longer dropouts but is not allowed
     * to advertise shot readiness indefinitely. The feeder remains driver-owned.
     */
    private void updateReadyState(double nowMs, int currentTicks) {
        boolean briefVisionDropout = trackingState == TrackingState.HOLD
                && pendingClusterFrames == 0
                && lastTargetSeenMs >= 0
                && nowMs - lastTargetSeenMs <= MAX_RESULT_AGE_MS;
        boolean targetKnown = trackingState == TrackingState.VISION
                || trackingState == TrackingState.LANDMARK
                || trackingState == TrackingState.ODOMETRY
                || briefVisionDropout;
        boolean currentVisualStable = (trackingState == TrackingState.LANDMARK
                && landmarkStableFrames >= LANDMARK_STABLE_FRAMES)
                || (trackingState == TrackingState.VISION
                && stableAimFrames >= AIM_STABLE_FRAMES);
        if (currentVisualStable) lastStableVisualMs = nowMs;
        boolean stableVisualRecent = lastStableVisualMs >= 0
                && nowMs - lastStableVisualMs <= Math.max(0, VISUAL_READY_MAX_AGE_MS);
        boolean sourceStable = currentVisualStable
                || ((trackingState == TrackingState.ODOMETRY || briefVisionDropout)
                && stableVisualRecent);
        boolean settled = !autoAimEnabled
                || (Math.abs(controlTargetTicks - currentTicks) <= READY_POSITION_TOL_TICKS
                && Math.abs(filteredMotorVelocityTicksPerSecond) <= READY_MAX_VELOCITY_TPS);
        double lastVisualCorrectionMs = Math.max(lastTargetSeenMs, lastLandmarkAssistMs);
        boolean visualCorrectionRecent = lastVisualCorrectionMs >= 0
                && nowMs - lastVisualCorrectionMs <= Math.max(0, VISUAL_READY_MAX_AGE_MS);
        boolean wasReady = aimReady;
        // Reaching a cable-safe soft stop is not the same as reaching the hive.
        // The transfer remains driver-owned, but the LED/telemetry must not claim
        // that an unreachable target is ready to shoot.
        aimReady = targetKnown && sourceStable && settled && visualCorrectionRecent
                && !targetClamped;
        if (aimReady && !wasReady && autoAimEnabled) {
            if (autoAimOnMs >= 0 && Double.isNaN(readyAfterEnableMs)) {
                readyAfterEnableMs = nowMs - autoAimOnMs;
            }
            if (robotStopped && stoppedSinceMs >= 0 && Double.isNaN(readyAfterStopMs)) {
                readyAfterStopMs = nowMs - stoppedSinceMs;
            }
            if (!readyReported) {
                readyReported = true;
                event(String.format(java.util.Locale.US,
                        "AIM_READY sinceEnable=%.0fms afterStop=%.0fms ticks=%d err=%+.2fdeg dist=%.1f",
                        autoAimOnMs >= 0 ? nowMs - autoAimOnMs : Double.NaN, readyAfterStopMs, currentTicks,
                        lastVisionErrorDeg, filteredDistanceIn));
            }
        } else if (!aimReady && wasReady) {
            event(String.format(java.util.Locale.US,
                    "AIM_LOST visible=%s visErr=%+.2f posErr=%+.1f vel=%+.0f",
                    targetVisible, lastVisionErrorDeg, controlTargetTicks - currentTicks,
                    filteredMotorVelocityTicksPerSecond));
        }
    }

    private void emitTransitionEvents(double nowMs, int currentTicks) {
        if (targetVisible != lastTargetVisibleForEvents) {
            lastTargetVisibleForEvents = targetVisible;
            event("TARGET_" + (targetVisible ? "ACQUIRED tags=" + visibleTagIds : "LOST"));
        }
        if (trackingState != lastTrackingStateForEvents) {
            event("TRACKING_STATE " + lastTrackingStateForEvents + " -> "
                    + trackingState + " (" + trackingStateReason + ")");
            lastTrackingStateForEvents = trackingState;
        }
        if (targetClamped != lastClampedForEvents) {
            lastClampedForEvents = targetClamped;
            double eventBearingDeg = Double.isFinite(fusBearingDeg)
                    ? fusBearingDeg : lastRobotBearingDeg;
            double firstLimitDeg = MIN_TURRET_TICKS
                    / (AIM_DIRECTION_SIGN * TICKS_PER_DEGREE);
            double secondLimitDeg = MAX_TURRET_TICKS
                    / (AIM_DIRECTION_SIGN * TICKS_PER_DEGREE);
            event(targetClamped ? String.format(java.util.Locale.US,
                    "TARGET_OUT_OF_RANGE bearing=%.1f deg reachable=[%.1f, %.1f] deg; turn robot toward hive",
                    eventBearingDeg,
                    Math.min(firstLimitDeg, secondLimitDeg),
                    Math.max(firstLimitDeg, secondLimitDeg))
                    : "TARGET_IN_RANGE");
        }
        if (targetWrapped != lastWrappedForEvents) {
            lastWrappedForEvents = targetWrapped;
            if (targetWrapped) {
                event(String.format(java.util.Locale.US,
                        "TARGET_WRAPPED requested=%+.1f ticks resolved=%+.1f ticks",
                        dbgRequestedTargetTicks, controlTargetTicks));
            }
        }
        boolean atLimit = currentTicks <= MIN_TURRET_TICKS || currentTicks >= MAX_TURRET_TICKS;
        if (atLimit != lastAtLimitForEvents) {
            lastAtLimitForEvents = atLimit;
            event("SOFT_LIMIT " + (atLimit ? "HIT ticks=" + currentTicks : "CLEARED"));
        }
        if (hardLimitFault != lastHardLimitFaultForEvents) {
            lastHardLimitFaultForEvents = hardLimitFault;
            event(hardLimitFault
                    ? "HARD_LIMIT_FAULT ticks=" + currentTicks + " AUTO_BLOCKED_MANUAL_INWARD_ONLY"
                    : "HARD_LIMIT_FAULT_CLEARED");
        }
        if (nowMs - lastSlowSampleMs >= 100) {
            lastSlowSampleMs = nowMs;
            try {
                lastCurrentA = robot.readTurretCurrentAmps();
                if (nowMs - lastBatterySampleMs >= 500) {
                    lastBatterySampleMs = nowMs;
                    lastBatteryV = robot.readBatteryVolts();
                }
            } catch (Throwable ignored) { }
        }
    }

    public void setRecorder(FlightRecorder recorder) {
        this.rec = recorder;
    }

    private void event(String message) {
        if (rec != null) rec.event(message);
    }

    /** Snapshot of intentional calibration/controller values, excluding internal guards. */
    public static java.util.Map<String, String> configSnapshot() {
        java.util.Map<String, String> m = new java.util.LinkedHashMap<>();
        m.put("turret.TUNE_VERSION", TUNE_VERSION);
        m.put("turret.APRILTAG_PIPELINE", String.valueOf(APRILTAG_PIPELINE));
        m.put("turret.TICKS_PER_DEGREE", String.valueOf(TICKS_PER_DEGREE));
        m.put("turret.MIN_TURRET_TICKS", String.valueOf(MIN_TURRET_TICKS));
        m.put("turret.MAX_TURRET_TICKS", String.valueOf(MAX_TURRET_TICKS));
        m.put("turret.AIM_ANGLE_SCALE", String.valueOf(AIM_ANGLE_SCALE));
        m.put("turret.AIM_OFFSET_DEG", String.valueOf(AIM_OFFSET_DEG));
        m.put("turret.CAMERA_HEIGHT_IN", String.valueOf(CAMERA_HEIGHT_IN));
        m.put("turret.CAMERA_UP_ANGLE_DEG", String.valueOf(CAMERA_UP_ANGLE_DEG));
        m.put("turret.CAMERA_UPSIDE_DOWN", String.valueOf(CAMERA_UPSIDE_DOWN));
        m.put("turret.CAMERA_LEFT_OF_SHOOTER_IN", String.valueOf(CAMERA_LEFT_OF_SHOOTER_IN));
        m.put("turret.DEFAULT_TAG_HEIGHT_IN", String.valueOf(DEFAULT_TAG_HEIGHT_IN));
        m.put("turret.BANK_AIM_CENTER_OFFSET_IN", String.valueOf(BANK_AIM_CENTER_OFFSET_IN));
        m.put("turret.BANK_AIM_MAX_OFFSET_IN", String.valueOf(BANK_AIM_MAX_OFFSET_IN));
        m.put("turret.BANK_AIM_FULL_SIDE_IN", String.valueOf(BANK_AIM_FULL_SIDE_IN));
        m.put("turret.BANK_AIM_SWITCH_HYSTERESIS_IN",
                String.valueOf(BANK_AIM_SWITCH_HYSTERESIS_IN));
        m.put("turret.BANK_AIM_SWITCH_HOLD_MS", String.valueOf(BANK_AIM_SWITCH_HOLD_MS));
        m.put("turret.POSITION_KP", String.valueOf(POSITION_KP));
        m.put("turret.VELOCITY_KD", String.valueOf(VELOCITY_KD));
        m.put("turret.STATIC_FRICTION_POWER", String.valueOf(STATIC_FRICTION_POWER));
        m.put("turret.MOTOR_VELOCITY_FILTER_ALPHA",
                String.valueOf(MOTOR_VELOCITY_FILTER_ALPHA));
        m.put("turret.FIELD_TARGET_FILTER_ALPHA",
                String.valueOf(FIELD_TARGET_FILTER_ALPHA));
        m.put("turret.FUSION_RATE_FILTER_ALPHA",
                String.valueOf(FUSION_RATE_FILTER_ALPHA));
        m.put("turret.VISUAL_READY_MAX_AGE_MS", String.valueOf(VISUAL_READY_MAX_AGE_MS));
        m.put("turret.ODOMETRY_FUSION_ENABLED", String.valueOf(ODOMETRY_FUSION_ENABLED));
        m.put("turret.POSITION_TOLERANCE_TICKS", String.valueOf(POSITION_TOLERANCE_TICKS));
        m.put("turret.TX_MEDIAN_WINDOW", String.valueOf(TX_MEDIAN_WINDOW));
        m.put("turret.LANDMARK_ASSIST_ENABLED", String.valueOf(LANDMARK_ASSIST_ENABLED));
        m.put("turret.LANDMARK_ROLL_MATCH_DEG", String.valueOf(LANDMARK_ROLL_MATCH_DEG));
        m.put("turret.LANDMARK_MAX_LINK_AGE_MS", String.valueOf(LANDMARK_MAX_LINK_AGE_MS));
        m.put("turret.VELOCITY_PREDICTION_ENABLED",
                String.valueOf(VELOCITY_PREDICTION_ENABLED));
        m.put("turret.VELOCITY_PREDICTION_LOOKAHEAD_MS",
                String.valueOf(VELOCITY_PREDICTION_LOOKAHEAD_MS));
        m.put("turret.VELOCITY_PREDICTION_MAX_LEAD_DEG",
                String.valueOf(VELOCITY_PREDICTION_MAX_LEAD_DEG));
        m.put("turret.MAX_TARGET_RATE_DEG_PER_SEC", String.valueOf(MAX_TARGET_RATE_DEG_PER_SEC));
        m.put("turret.DISTANCE_RESEED_CONFIRM_FRAMES",
                String.valueOf(DISTANCE_RESEED_CONFIRM_FRAMES));
        m.put("turret.DISTANCE_RESEED_MATCH_IN",
                String.valueOf(DISTANCE_RESEED_MATCH_IN));
        m.put("turret.ODOMETRY_FORWARD_SIGN", String.valueOf(ODOMETRY_FORWARD_SIGN));
        m.put("turret.ODOMETRY_LEFT_SIGN", String.valueOf(ODOMETRY_LEFT_SIGN));
        m.put("turret.ODOMETRY_HEADING_SIGN", String.valueOf(ODOMETRY_HEADING_SIGN));
        m.put("turret.ODOMETRY_BEARING_SIGN", String.valueOf(ODOMETRY_BEARING_SIGN));
        return m;
    }

    /** Adds every turret diagnostic column to the current recorder row. */
    public void logTo(FlightRecorder r) {
        r.put("tur_loop", loopCount);
        r.put("tur_dt_ms", dbgDtMs);
        r.put("tur_upd_us", dbgUpdateUs);
        r.put("tur_odo_us", dbgOdoUs);
        r.put("tur_vision_us", dbgVisionUs);
        r.put("tur_ctrl_us", dbgControlUs);

        r.put("tur_auto", autoAimEnabled);
        r.put("tur_ticks", lastTicks);
        r.put("tur_raw_encoder_ticks", robot.getTurretRawEncoderTicks());
        r.put("tur_zero_offset_ticks", robot.getTurretEncoderZeroTicks());
        r.put("tur_target_ticks", targetTicks);
        r.put("tur_control_target_ticks", controlTargetTicks);
        r.put("tur_requested_target_ticks", dbgRequestedTargetTicks);
        r.put("tur_target_wrapped", targetWrapped);
        r.put("tur_pos_err", controlTargetTicks - lastTicks);
        r.put("tur_vel_filt", filteredMotorVelocityTicksPerSecond);
        r.put("tur_vel_raw", rawMotorVelocityTps);
        r.put("tur_tgt_vel", targetVelocityTicksPerSecond);
        r.put("tur_power", appliedPower);
        r.put("tur_manual_power", manualPower);
        r.put("tur_p", dbgP);
        r.put("tur_d", dbgD);
        // Retained as zero-valued columns so older log-analysis sheets still import.
        r.put("tur_kv", 0);
        r.put("tur_i", 0);
        r.put("tur_stiction", dbgStiction);
        r.put("tur_near_stall_hold", nearTargetStallHolding);
        r.put("tur_prox_scale", dbgScale);
        r.put("tur_raw_power", dbgRawPower);
        r.put("tur_desired_power", dbgDesiredPower);
        r.put("tur_saturated", dbgSaturated);
        r.put("tur_current_a", lastCurrentA);
        r.put("batt_v", lastBatteryV);
        r.put("tur_led_enabled", robot.isShooterIndicatorEnabled());
        r.put("tur_led_position", indicatorPosition);

        r.put("vis_pipeline", reportedVisionPipeline);
        r.put("vis_pipeline_ready", visionPipelineReady);
        r.put("vis_pipeline_switch_ok", lastPipelineSwitchSucceeded);
        r.put("vis_visible", targetVisible);
        r.put("vis_fusion_trusted", directVisionFusionTrusted);
        r.put("vis_tags", visibleTagCount);
        r.put("vis_all_tags", allVisibleTagCount);
        r.put("vis_biobuzz_tag_mask", visibleTagMask);
        r.put("vis_selected_tag_mask", selectedClusterFirstId >= 30 && selectedClusterFirstId <= 42
                ? visibleTagMask & (15 << (selectedClusterFirstId - 30)) : 0);
        r.put("vis_candidate_clusters", visibleClusterCount);
        r.put("vis_selected_tag_id", selectedTagId);
        r.put("vis_selected_cluster_id", selectedClusterFirstId);
        r.put("vis_cluster_roll_deg", selectedClusterRollDeg);
        r.put("vis_new_frame", newFrameThisLoop);
        r.put("vis_frames_total", framesTotal);
        r.put("vis_frame_interval_ms", frameIntervalMs);
        r.put("vis_staleness_ms", dbgStaleness);
        r.put("vis_capture_lat_ms", dbgCaptureLat);
        r.put("vis_targeting_lat_ms", dbgTargetingLat);
        r.put("vis_total_lat_ms", lastLatencyMs);
        r.put("vis_raw_tx", dbgRawTxDeg);
        r.put("vis_filt_tx", filteredTxDeg);
        r.put("vis_err_deg", lastVisionErrorDeg);
        r.put("vis_ticks_at_capture", dbgTicksAtCapture);
        r.put("vis_turret_move_deg", dbgTurretMoveDeg);
        r.put("vis_robot_move_deg", dbgRobotMoveDeg);
        r.put("vis_motion_delta_deg", dbgVisionMotionDeltaDeg);
        r.put("vis_gain", dbgGain);
        r.put("vis_measured_target_ticks", dbgMeasuredTargetTicks);
        r.put("aim_raw_bearing_deg", dbgRawBearingDeg);
        r.put("aim_calibrated_bearing_deg", dbgCalibratedBearingDeg);
        r.put("aim_base_offset_deg", AIM_OFFSET_DEG);
        r.put("aim_runtime_trim_deg", runtimeAimTrimDeg);
        r.put("aim_total_offset_deg", getTotalAimOffsetDeg());
        r.put("aim_angle_scale", AIM_ANGLE_SCALE);
        r.put("aim_camera_side_in", cameraSideOfClusterIn);
        r.put("aim_shooter_side_in", shooterSideOfClusterIn);
        r.put("aim_bank_offset_in", bankAimOffsetIn);
        r.put("aim_bank_correction_deg", bankAimCorrectionDeg);
        r.put("aim_bank_side_sign", bankAimTargetSideSign);
        r.put("aim_bank_switch_remaining_ms", getBankAimSwitchRemainingMs());
        r.put("vis_stable_frames", stableAimFrames);
        r.put("vis_geometry_ok", clusterGeometryValid);
        r.put("vis_dist_raw_in", rawDistanceIn);
        r.put("vis_dist_in", filteredDistanceIn);
        r.put("vis_dist_pending_in", pendingDistanceIn);
        r.put("vis_dist_pending_frames", pendingDistanceFrames);
        r.put("vis_dist_frozen_for_shot", distanceFrozenAfterShot);
        r.put("vis_fused_range_disagreement_in", getRangeDisagreementIn());
        r.put("vis_target_age_ms", Math.min(getTargetAgeMs(), 99999));
        r.put("vis_correction_age_ms", Math.min(getVisualCorrectionAgeMs(), 99999));

        r.put("aim_ready", aimReady);
        r.put("aim_source", trackingState.ordinal());
        r.put("aim_ready_after_stop_ms", readyAfterStopMs);
        r.put("aim_ready_after_enable_ms", readyAfterEnableMs);

        r.put("odo_valid", odometryRateValid);
        r.put("odo_age_ms", clock.milliseconds() - lastOdoReadMs);
        r.put("odo_read_us", odoReadUs);
        r.put("odo_status", odoStatusOrdinal);
        r.put("odo_status_rejects", odoStatusRejects);
        r.put("odo_jump_rejects", odoJumpRejects);
        r.put("odo_hist_miss", poseHistoryMisses);
        r.put("fus_enabled", ODOMETRY_FUSION_ENABLED);
        r.put("fus_valid", fusValid);
        r.put("fus_frames", fusFrames);
        r.put("fus_reseeds", fusReseeds);
        r.put("fus_pending_frames", fusPendingFrames);
        r.put("cluster_pending_id", pendingClusterFirstId);
        r.put("cluster_pending_frames", pendingClusterFrames);
        r.put("fus_x", fusValid ? fusX : Double.NaN);
        r.put("fus_y", fusValid ? fusY : Double.NaN);
        r.put("fus_meas_x", fusMeasX);
        r.put("fus_meas_y", fusMeasY);
        r.put("fus_resid_deg", newFrameThisLoop ? fusResidDeg : Double.NaN);
        r.put("fus_resid_in", newFrameThisLoop ? fusResidIn : Double.NaN);
        r.put("fus_bearing_deg", fusBearingDeg);
        r.put("fus_dist_in", fusDistanceIn);
        r.put("fus_target_ticks", fusTargetTicks);
        r.put("fus_minus_meas_ticks", newFrameThisLoop ? fusMinusMeasTicks : Double.NaN);
        r.put("fus_minus_setpoint_ticks", fusValid ? fusTargetTicks - targetTicks : Double.NaN);
        r.put("fus_rate_dps", fusRateDps);
        r.put("fus_prediction_lead_deg", predictionLeadDeg);
        r.put("landmark_active", landmarkVisionActive);
        r.put("landmark_source_cluster", landmarkSourceClusterFirstId);
        r.put("landmark_stable_frames", landmarkStableFrames);
        r.put("landmark_link_count", getLandmarkLinkCount());
        r.put("tur_target_clamped", targetClamped);
        r.put("tur_hard_limit_fault", hardLimitFault);
        r.put("odo_x_in", robotFieldXIn);
        r.put("odo_y_in", robotFieldYIn);
        r.put("odo_heading_deg", Math.toDegrees(robotFieldHeadingRad));
        r.put("odo_vfwd", robotForwardVelocityInPerSec);
        r.put("odo_vleft", robotLeftVelocityInPerSec);
        r.put("odo_heading_rate", Math.toDegrees(robotHeadingRateRadPerSec));
        r.put("odo_speed", robotSpeedInPerSec);
        r.put("robot_stopped", robotStopped);
        // Keep bearing_deg useful during vision loss: it is the current bearing
        // to the saved field point. Preserve the last raw vision bearing in its
        // own column so the two values cannot be mistaken for each other.
        r.put("bearing_deg", Double.isFinite(fusBearingDeg)
                ? fusBearingDeg : lastRobotBearingDeg);
        r.put("vision_bearing_deg", lastRobotBearingDeg);
        r.put("odo_tracking", odometryTrackingActive);
    }

    private void updateVision(double nowMs, int currentTicks) {
        double targetAgeBeforeFrameMs = lastTargetSeenMs < 0
                ? Double.POSITIVE_INFINITY : nowMs - lastTargetSeenMs;
        LLResult result = robot.limelight.getLatestResult();
        checkVisionPipeline(result);
        boolean fresh = result != null && result.isValid()
                && result.getStaleness() >= 0
                && result.getStaleness() < MAX_RESULT_AGE_MS
                && result.getPipelineIndex() == APRILTAG_PIPELINE;

        List<LLResultTypes.FiducialResult> tags = fresh ? result.getFiducialResults() : null;
        updateVisibleTagText(tags);
        double resultTimestamp = result == null ? Double.NaN : result.getTimestamp();
        List<ClusterCandidate> candidates = createClusterCandidates(tags);
        visibleClusterCount = candidates.size();
        List<LLResultTypes.FiducialResult> clusterTags = selectTargetClusterTags(
                candidates, resultTimestamp);
        targetVisible = !clusterTags.isEmpty();
        visibleTagCount = clusterTags.size();

        if (result != null) {
            dbgStaleness = result.getStaleness();
            dbgCaptureLat = result.getCaptureLatency();
            dbgTargetingLat = result.getTargetingLatency();
        }
        if (!fresh || result == null) {
            directVisionFusionTrusted = false;
            clusterGeometryValid = false;
            stableAimFrames = 0;
            if (lastLandmarkAssistMs < 0
                    || nowMs - lastLandmarkAssistMs > MAX_RESULT_AGE_MS) {
                landmarkVisionActive = false;
                landmarkStableFrames = 0;
            }
            return;
        }

        double frameTimestamp = resultTimestamp;
        if (frameTimestamp == lastFrameTimestamp) {
            targetVisible = targetVisible && clusterGeometryValid;
            if (!targetVisible) visibleTagCount = 0;
            return;
        }
        lastFrameTimestamp = frameTimestamp;
        newFrameThisLoop = true;
        framesTotal++;
        if (lastFrameWallMs >= 0) frameIntervalMs = nowMs - lastFrameWallMs;
        lastFrameWallMs = nowMs;

        lastLatencyMs = result.getStaleness() + result.getCaptureLatency()
                + result.getTargetingLatency() + EXTRA_LATENCY_MS;
        double captureTimeMs = nowMs - lastLatencyMs;
        double ticksAtCapture = encoderTicksAt(captureTimeMs);
        dbgTicksAtCapture = ticksAtCapture;

        if (!targetVisible) {
            directVisionFusionTrusted = false;
            clusterGeometryValid = false;
            stableAimFrames = 0;
            if (pendingClusterFrames == 0) {
                updateFusionFromLandmarks(
                        nowMs, captureTimeMs, ticksAtCapture, candidates);
            } else {
                landmarkVisionActive = false;
                landmarkStableFrames = 0;
            }
            return;
        }

        landmarkVisionActive = false;
        landmarkStableFrames = 0;
        landmarkSourceClusterFirstId = -1;
        ClusterAim clusterAim = calculateClusterAim(clusterTags);
        if (!Double.isFinite(clusterAim.txDeg)) {
            targetVisible = false;
            visibleTagCount = 0;
            directVisionFusionTrusted = false;
            stableAimFrames = 0;
            return;
        }
        lastTargetSeenMs = nowMs;
        dbgRawTxDeg = clusterAim.txDeg;
        filteredTxDeg = addAndMedian(txHistory, txHistoryCount, clusterAim.txDeg);
        txHistoryCount = Math.min(txHistoryCount + 1, txHistory.length);
        updateDistance(clusterAim.averageTyDeg, selectedTagId,
                clusterAim.horizontalDistanceIn, targetAgeBeforeFrameMs);

        // A positive turret movement reduces a same-direction image error.
        double turretMovementDeg = LATENCY_COMPENSATION_ENABLED
                ? -(currentTicks - ticksAtCapture)
                  / (AIM_DIRECTION_SIGN * TICKS_PER_DEGREE) : 0;
        dbgTurretMoveDeg = turretMovementDeg;
        double horizontalErrorDeg = filteredTxDeg;

        // Robot-relative bearing = camera error + physical turret bearing.
        double bearingAtCaptureDeg = horizontalErrorDeg
                + ticksAtCapture / (AIM_DIRECTION_SIGN * TICKS_PER_DEGREE);
        dbgRobotMoveDeg = 0;
        double[] capturePose = poseAt(captureTimeMs);
        if (ODOMETRY_FUSION_ENABLED && LATENCY_COMPENSATION_ENABLED
                && odometryPoseValid && capturePose != null) {
            dbgRobotMoveDeg = -ODOMETRY_BEARING_SIGN * wrapDeg(
                    Math.toDegrees(robotFieldHeadingRad - capturePose[2]));
        }
        // Field tracking and shooter RPM deliberately use different filtering.
        // Fusion receives the current selected target-tag range, then applies its
        // own field-space residual + multi-frame confirmation. Reusing the heavily
        // protected RPM range here once left the anchor at 214 in while the live
        // target was 40-80 in away, so crossing the hive did not turn the turret
        // toward the same physical point. RPM still uses filteredDistanceIn only.
        double fusionDistanceIn = rawDistanceIn;
        bankAimCorrectionDeg = bankAimCorrectionForDistance(filteredDistanceIn);
        double calibratedBearingNowDeg = calibratedAimBearingDeg(
                bearingAtCaptureDeg + dbgRobotMoveDeg)
                + bankAimCorrectionDeg;
        dbgRawBearingDeg = bearingAtCaptureDeg;
        dbgCalibratedBearingDeg = calibratedBearingNowDeg;
        lastRobotBearingDeg = bearingAtCaptureDeg;
        // Fusion must remember the physical hive center, not whichever edge is
        // currently selected for the shot. The edge correction is added later.
        // A feeding ball can briefly shake the camera or cover part of a tag.
        // Keep predicting from the last trusted field point during that window.
        if (!distanceFrozenAfterShot) {
            double[] targetMeasurement = fieldMeasurementFromFrame(
                    captureTimeMs, bearingAtCaptureDeg, fusionDistanceIn);
            boolean accepted = updateFusionFromFieldMeasurement(
                    nowMs, targetMeasurement, "target");
            directVisionFusionTrusted = accepted;
            if (accepted) {
                learnLandmarkLinks(nowMs, captureTimeMs, ticksAtCapture,
                        targetMeasurement, candidates);
            }
        } else {
            // A feed can shake/occlude the image; keep using the last trusted
            // field target rather than accepting the disturbed direct frame.
            directVisionFusionTrusted = fusValid && odometryPoseValid;
        }

        // Convert the raw target bearing into the calibrated shooter bearing. Expressing
        // the error against the CURRENT turret position also performs latency compensation:
        // at scale 1.0 this is exactly horizontalError + turretMovement.
        double physicalTurretBearingNowDeg = currentTicks
                / (AIM_DIRECTION_SIGN * TICKS_PER_DEGREE);
        lastVisionErrorDeg = wrapDeg(calibratedBearingNowDeg
                - physicalTurretBearingNowDeg);
        stableAimFrames = Math.abs(lastVisionErrorDeg) <= AIM_TOLERANCE_DEG
                ? stableAimFrames + 1 : 0;

        double measuredTargetTicks = currentTicks
                + AIM_DIRECTION_SIGN * lastVisionErrorDeg * TICKS_PER_DEGREE;
        dbgMeasuredTargetTicks = measuredTargetTicks;
        fusMinusMeasTicks = Double.isNaN(fusTargetTicks)
                ? Double.NaN : fusTargetTicks - measuredTargetTicks;
        // Live vision commands the motor directly; the saved field point is
        // reserved for a short visual dropout.
        visionTargetTicks = measuredTargetTicks;
        visionSolutionTimeMs = nowMs;
        visionSolutionBearingDeg = bearingAtCaptureDeg + dbgRobotMoveDeg;
        dbgGain = 1.0;
    }

    private void updateDistance(
            double targetYDegrees, int tagId, double clusterDistanceIn,
            double targetAgeBeforeFrameMs) {
        double measuredDistanceIn = clusterDistanceIn;
        if (!Double.isFinite(measuredDistanceIn)) {
            measuredDistanceIn = estimateTagFloorForwardFromTy(
                    targetYDegrees, tagId, selectedClusterFirstId);
        }
        rawDistanceIn = measuredDistanceIn;
        if (measuredDistanceIn <= 0 || measuredDistanceIn >= MAX_DISTANCE_IN) {
            clearDistancePending();
            return;
        }

        // Do not allow shot vibration or a ball crossing the image to change RPM.
        // The existing median history is preserved and resumes after the short hold.
        if (distanceFrozenAfterShot) {
            clearDistancePending();
            return;
        }

        // If vision was absent while the robot crossed the field, the old close
        // samples are no longer relevant. Re-seed from the newly reacquired CELL
        // instead of letting the stationary outlier guard lock in the old 2900-RPM range.
        if (targetAgeBeforeFrameMs > HOLD_AFTER_TARGET_LOSS_MS) {
            distanceHistoryCount = 0;
            distanceInitialized = false;
            clearDistancePending();
        }

        // Reject a bad pose/vertical-angle result before it contaminates the median history.
        // Cluster switches reset distanceInitialized, so a real jump to the other CELL still
        // seeds immediately instead of being compared with the previous CELL's range.
        double distanceOutlierLimitIn = robotStopped
                ? STATIONARY_DISTANCE_OUTLIER_IN : MOVING_DISTANCE_OUTLIER_IN;
        if (distanceInitialized
                && Math.abs(measuredDistanceIn - filteredDistanceIn) > distanceOutlierLimitIn) {
            boolean matchesPending = Double.isFinite(pendingDistanceIn)
                    && Math.abs(measuredDistanceIn - pendingDistanceIn)
                    <= Math.max(0, DISTANCE_RESEED_MATCH_IN);
            if (!matchesPending) {
                pendingDistanceIn = measuredDistanceIn;
                pendingDistanceFrames = 1;
            } else {
                pendingDistanceFrames++;
                double gain = 1.0 / pendingDistanceFrames;
                pendingDistanceIn += gain * (measuredDistanceIn - pendingDistanceIn);
            }
            if (pendingDistanceFrames < Math.max(1, DISTANCE_RESEED_CONFIRM_FRAMES)) {
                return;
            }

            double previousDistanceIn = filteredDistanceIn;
            filteredDistanceIn = pendingDistanceIn;
            distanceHistoryCount = 1;
            distanceHistory[0] = filteredDistanceIn;
            distanceInitialized = true;
            clearDistancePending();
            event(String.format(java.util.Locale.US,
                    "DISTANCE_RESEED_CONFIRMED old=%.1f new=%.1f",
                    previousDistanceIn, filteredDistanceIn));
            return;
        }

        clearDistancePending();

        double medianDistance = addAndMedian(
                distanceHistory, distanceHistoryCount, measuredDistanceIn);
        distanceHistoryCount = Math.min(distanceHistoryCount + 1, distanceHistory.length);

        if (!distanceInitialized) {
            filteredDistanceIn = medianDistance;
            distanceInitialized = true;
        } else {
            filteredDistanceIn += DISTANCE_FILTER_ALPHA
                    * (medianDistance - filteredDistanceIn);
        }
    }

    private void clearDistancePending() {
        pendingDistanceIn = Double.NaN;
        pendingDistanceFrames = 0;
    }

    /** Reads and owns the odometry state used by turret prediction/tracking. */
    private void updateOdometry() {
        if (robot.odo == null) return;
        if (odometryEverRead && (loopCount % ODOMETRY_READ_EVERY_N_LOOPS) != 0) return;
        odometryEverRead = true;
        double readStartMs = clock.milliseconds();
        lastOdoReadMs = readStartMs;
        robot.odo.update();
        odoReadUs = (clock.milliseconds() - readStartMs) * 1000.0;

        GoBildaPinpointDriver.DeviceStatus status = robot.odo.getDeviceStatus();
        odoStatusOrdinal = status.ordinal();
        if (odoStatusOrdinal != lastOdoStatusForEvents) {
            lastOdoStatusForEvents = odoStatusOrdinal;
            event("ODO_STATUS " + status);
        }
        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
            odoStatusRejects++;
            return;                       // keep the last good pose; staleness is checked in update()
        }
        double rawX = robot.odo.getPosX(DistanceUnit.INCH);
        double rawY = robot.odo.getPosY(DistanceUnit.INCH);
        double rawHeadingRad = robot.odo.getHeading(AngleUnit.RADIANS);
        if (!Double.isNaN(lastGoodX) && Double.isFinite(rawX) && Double.isFinite(rawY)) {
            double gapS = Math.max((readStartMs - lastGoodReadMs) / 1000.0, 0.001);
            double allowed = ODO_JUMP_SLACK_IN + ODO_MAX_SPEED_IN_PER_S * gapS;
            double jump = Math.hypot(rawX - lastGoodX, rawY - lastGoodY);
            double headingJumpDeg = Double.isFinite(rawHeadingRad)
                    && Double.isFinite(lastGoodHeadingRad)
                    ? Math.abs(Math.toDegrees(Math.atan2(
                    Math.sin(rawHeadingRad - lastGoodHeadingRad),
                    Math.cos(rawHeadingRad - lastGoodHeadingRad)))) : 0;
            double allowedHeadingDeg = ODO_HEADING_JUMP_SLACK_DEG
                    + ODO_MAX_HEADING_DEG_PER_S * gapS;
            if ((jump > allowed || headingJumpDeg > allowedHeadingDeg)
                    && odoConsecutiveJumps < ODO_RESYNC_AFTER_JUMPS) {
                odoConsecutiveJumps++;
                odoJumpRejects++;
                if (odoJumpRejects <= 25) {
                    event(String.format(java.util.Locale.US,
                            "ODO_JUMP_REJECTED pos=%.1f/%.1fin heading=%.1f/%.1fdeg gap=%.0fms",
                            jump, allowed, headingJumpDeg, allowedHeadingDeg, gapS * 1000));
                }
                return;
            }
        }
        if (odoConsecutiveJumps >= ODO_RESYNC_AFTER_JUMPS) {
            // A forced pose resync changes the coordinate frame underneath the
            // saved field point, so discard it instead of steering to stale coordinates.
            fusValid = false;
            clearLandmarkLinks();
            event("ODO_RESYNC_FIELD_TARGET_CLEARED");
        }
        odoConsecutiveJumps = 0;
        lastGoodX = rawX;
        lastGoodY = rawY;
        lastGoodHeadingRad = rawHeadingRad;
        lastGoodReadMs = readStartMs;
        lastGoodOdoMs = readStartMs;

        double forwardVelocity = robot.odo.getVelX(DistanceUnit.INCH);
        double leftVelocity = robot.odo.getVelY(DistanceUnit.INCH);
        double headingRateDegPerSec = robot.odo.getHeadingVelocity(
                UnnormalizedAngleUnit.DEGREES);
        double fieldX = robot.odo.getPosX(DistanceUnit.INCH);
        double fieldY = robot.odo.getPosY(DistanceUnit.INCH);
        double headingRad = rawHeadingRad;

        odometryRateValid = Double.isFinite(forwardVelocity)
                && Double.isFinite(leftVelocity)
                && Double.isFinite(headingRateDegPerSec);
        odometryPoseValid = Double.isFinite(fieldX)
                && Double.isFinite(fieldY)
                && Double.isFinite(headingRad);
        if (odometryPoseValid) {
            robotFieldXIn = fieldX;
            robotFieldYIn = fieldY;
            robotFieldHeadingRad = headingRad;
            double sampleMs = readStartMs + (clock.milliseconds() - readStartMs) / 2.0;
            poseHistory.addLast(new double[]{sampleMs, fieldX, fieldY, headingRad});
            while (!poseHistory.isEmpty()
                    && sampleMs - poseHistory.peekFirst()[0] > POSE_HISTORY_MS) {
                poseHistory.removeFirst();
            }
        }
        if (!odometryRateValid) return;

        // Pinpoint X/Y velocity is already robot-relative: X forward, Y left.
        robotForwardVelocityInPerSec = ODOMETRY_FORWARD_SIGN * forwardVelocity;
        robotLeftVelocityInPerSec = ODOMETRY_LEFT_SIGN * leftVelocity;
        robotHeadingRateRadPerSec = ODOMETRY_HEADING_SIGN
                * Math.toRadians(headingRateDegPerSec);
    }

    /** Interpolated Pinpoint pose {x, y, heading} at a past time, or null if not covered. */
    private double[] poseAt(double timeMs) {
        double[] prev = null;
        for (double[] s : poseHistory) {
            if (s[0] >= timeMs) {
                if (prev == null) return null;      // older than our history
                double span = Math.max(s[0] - prev[0], 0.001);
                double f = (timeMs - prev[0]) / span;
                double dh = Math.atan2(Math.sin(s[3] - prev[3]), Math.cos(s[3] - prev[3]));
                return new double[]{prev[1] + f * (s[1] - prev[1]),
                        prev[2] + f * (s[2] - prev[2]), prev[3] + f * dh};
            }
            prev = s;
        }
        if (prev != null && timeMs - prev[0] < 40) {   // newer than the last sample: hold it
            return new double[]{prev[1], prev[2], prev[3]};
        }
        return null;
    }

    /** Field position of the turret axis for a given robot pose. */
    private static double[] pivotOf(double[] pose) {
        double c = Math.cos(pose[2]), s = Math.sin(pose[2]);
        return new double[]{
                pose[0] + OdometryConfig.TURRET_PIVOT_FORWARD_IN * c - OdometryConfig.TURRET_PIVOT_LEFT_IN * s,
                pose[1] + OdometryConfig.TURRET_PIVOT_FORWARD_IN * s + OdometryConfig.TURRET_PIVOT_LEFT_IN * c,
                pose[2]};
    }

    /** Field point seen from a pose at this camera bearing (code convention) and range. */
    private static double[] fieldPointFromBearing(double[] pose, double bearingDeg, double distIn) {
        double[] p = pivotOf(pose);
        double m = Math.toRadians(ODOMETRY_BEARING_SIGN * bearingDeg);
        double fwd = distIn * Math.cos(m), left = distIn * Math.sin(m);
        double c = Math.cos(p[2]), s = Math.sin(p[2]);
        return new double[]{p[0] + fwd * c - left * s, p[1] + fwd * s + left * c};
    }

    /** {bearingDeg, distanceIn} from a pose to a field point (inverse of the above). */
    private static double[] bearingDistanceTo(double[] pose, double tx, double ty) {
        double[] p = pivotOf(pose);
        double dx = tx - p[0], dy = ty - p[1];
        double c = Math.cos(p[2]), s = Math.sin(p[2]);
        double fwd = dx * c + dy * s, left = -dx * s + dy * c;
        return new double[]{ODOMETRY_BEARING_SIGN * Math.toDegrees(Math.atan2(left, fwd)),
                Math.hypot(fwd, left)};
    }

    /** Restores the normal robot-view image axes for a camera rolled 180 degrees. */
    private static double correctedTargetXDegrees(LLResultTypes.FiducialResult tag) {
        double txDeg = tag.getTargetXDegrees();
        return CAMERA_UPSIDE_DOWN ? -txDeg : txDeg;
    }

    /** Restores positive-up target elevation for a camera rolled 180 degrees. */
    private static double correctedTargetYDegrees(LLResultTypes.FiducialResult tag) {
        double tyDeg = tag.getTargetYDegrees();
        return CAMERA_UPSIDE_DOWN ? -tyDeg : tyDeg;
    }

    private static double wrapDeg(double d) {
        return ((d + 540.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    /**
     * Equal-and-opposite aim correction for mirrored bearings. Folding the bias
     * back toward zero behind +/-90 degrees preserves full-turn equivalence.
     */
    private double calibratedAimBearingDeg(double rawBearingDeg) {
        double wrappedBearingDeg = wrapDeg(rawBearingDeg);
        double mirroredAngleDeg = Math.copySign(
                Math.min(Math.abs(wrappedBearingDeg),
                        180.0 - Math.abs(wrappedBearingDeg)),
                wrappedBearingDeg);
        return rawBearingDeg + (AIM_ANGLE_SCALE - 1.0) * mirroredAngleDeg
                + getTotalAimOffsetDeg();
    }

    /** Field-space measurement made from the latency-aligned robot pose. */
    private double[] fieldMeasurementFromFrame(
            double captureTimeMs, double bearingDeg, double distIn) {
        double[] pose = poseAt(captureTimeMs);
        if (pose == null || !odometryPoseValid || !Double.isFinite(distIn)
                || distIn < 1.0 || distIn > MAX_DISTANCE_IN) {
            poseHistoryMisses++;
            return null;
        }
        return fieldPointFromBearing(pose, bearingDeg, distIn);
    }

    /** Refines the field-anchored target with one field-space observation. */
    private boolean updateFusionFromFieldMeasurement(
            double nowMs, double[] meas, String source) {
        if (meas == null || meas.length < 2
                || !Double.isFinite(meas[0]) || !Double.isFinite(meas[1])) {
            return false;
        }
        fusMeasX = meas[0];
        fusMeasY = meas[1];
        if (fusValid) {
            double[] currentPose = new double[]{
                    robotFieldXIn, robotFieldYIn, robotFieldHeadingRad};
            double[] predicted = bearingDistanceTo(currentPose, fusX, fusY);
            double[] measured = bearingDistanceTo(currentPose, meas[0], meas[1]);
            fusResidDeg = wrapDeg(measured[0] - predicted[0]);
            fusResidIn = Math.hypot(meas[0] - fusX, meas[1] - fusY);
            if (Math.abs(fusResidDeg) > FUSION_REJECT_DEG || fusResidIn > FUSION_REJECT_IN) {
                boolean pendingExpired = fusPendingLastMs < 0
                        || nowMs - fusPendingLastMs > FUSION_CONFIRM_MAX_GAP_MS;
                boolean matchesPending = !pendingExpired
                        && source.equals(fusPendingSource)
                        && Double.isFinite(fusPendingX) && Double.isFinite(fusPendingY)
                        && Math.hypot(meas[0] - fusPendingX, meas[1] - fusPendingY)
                        <= FUSION_CONFIRM_MATCH_IN;
                if (!matchesPending) {
                    fusPendingX = meas[0];
                    fusPendingY = meas[1];
                    fusPendingFrames = 1;
                    fusPendingSource = source;
                } else {
                    fusPendingFrames++;
                    double pendingGain = 1.0 / fusPendingFrames;
                    fusPendingX += pendingGain * (meas[0] - fusPendingX);
                    fusPendingY += pendingGain * (meas[1] - fusPendingY);
                }
                fusPendingLastMs = nowMs;
                if (fusPendingFrames < FUSION_RESEED_CONFIRM_FRAMES) {
                    if (fusPendingFrames == 1) {
                        event(String.format(java.util.Locale.US,
                                "FUSION_OUTLIER_HELD source=%s residDeg=%+.1f residIn=%.1f",
                                source, fusResidDeg, fusResidIn));
                    }
                    return false;
                }
                fusReseeds++;
                event(String.format(java.util.Locale.US,
                        "FUSION_RESEED_CONFIRMED source=%s residDeg=%+.1f residIn=%.1f frames=%d speed=%.1f hdgRate=%.1f",
                        source, fusResidDeg, fusResidIn, fusPendingFrames, robotSpeedInPerSec,
                        Math.toDegrees(robotHeadingRateRadPerSec)));
                fusX = fusPendingX;
                fusY = fusPendingY;
                fusFrames = 1;
                clearFusionPending();
            } else {
                clearFusionPending();
                fusX += FIELD_TARGET_FILTER_ALPHA * (meas[0] - fusX);
                fusY += FIELD_TARGET_FILTER_ALPHA * (meas[1] - fusY);
                fusFrames++;
            }
        } else {
            fusX = meas[0];
            fusY = meas[1];
            fusFrames = 1;
            fusValid = true;
            fusResidDeg = Double.NaN;
            fusResidIn = Double.NaN;
            clearFusionPending();
            event(String.format(java.util.Locale.US,
                    "FUSION_SEED source=%s field=(%.1f, %.1f)", source, fusX, fusY));
        }
        return true;
    }

    /** Refines the target directly from the selected CELL at capture time. */
    private boolean updateFusionFromFrame(
            double nowMs, double captureTimeMs, double bearingDeg, double distIn) {
        return updateFusionFromFieldMeasurement(nowMs,
                fieldMeasurementFromFrame(captureTimeMs, bearingDeg, distIn),
                "target");
    }

    private void clearFusionPending() {
        fusPendingX = Double.NaN;
        fusPendingY = Double.NaN;
        fusPendingLastMs = -1;
        fusPendingFrames = 0;
        fusPendingSource = "";
    }

    private boolean isOdometryMotionActive() {
        return ODOMETRY_FUSION_ENABLED && odometryPoseValid && odometryRateValid
                && (Math.hypot(robotForwardVelocityInPerSec, robotLeftVelocityInPerSec)
                > STOPPED_SPEED_IN_PER_S
                || Math.abs(Math.toDegrees(robotHeadingRateRadPerSec))
                > STOPPED_HEADING_DEG_PER_S);
    }

    private double odometryBearingRateDegPerSec() {
        if (!isOdometryMotionActive() || !Double.isFinite(fusBearingDeg)
                || !Double.isFinite(fusDistanceIn) || fusDistanceIn < 1.0) {
            return 0;
        }
        double bearingRad = Math.toRadians(ODOMETRY_BEARING_SIGN * fusBearingDeg);
        double pivotForwardVelocity = robotForwardVelocityInPerSec
                - robotHeadingRateRadPerSec * OdometryConfig.TURRET_PIVOT_LEFT_IN;
        double pivotLeftVelocity = robotLeftVelocityInPerSec
                + robotHeadingRateRadPerSec * OdometryConfig.TURRET_PIVOT_FORWARD_IN;
        double translationRateRadPerSec = (Math.sin(bearingRad) * pivotForwardVelocity
                - Math.cos(bearingRad) * pivotLeftVelocity) / fusDistanceIn;
        return Math.toDegrees(ODOMETRY_BEARING_SIGN
                * (translationRateRadPerSec - robotHeadingRateRadPerSec));
    }

    /** Every loop: where should the turret point RIGHT NOW according to odometry. */
    private void updateFusionPrediction() {
        predictionLeadDeg = 0;
        // A bad/stale Pinpoint sample must pause field tracking, not erase the
        // field point. Tracking resumes automatically when odometry recovers.
        if (!fusValid || !odometryPoseValid) {
            fusBearingDeg = fusDistanceIn = fusTargetTicks = Double.NaN;
            fusPrevBearingMs = -1;
            fusRateDps = 0;
            fusMinusMeasTicks = Double.NaN;
            return;
        }
        double[] bd = bearingDistanceTo(
                new double[]{robotFieldXIn, robotFieldYIn, robotFieldHeadingRad}, fusX, fusY);
        fusBearingDeg = bd[0];
        fusDistanceIn = bd[1];
        if (!Double.isFinite(fusDistanceIn)
                || fusDistanceIn < 1.0 || fusDistanceIn > MAX_DISTANCE_IN) {
            // Preserve the field anchor in case odometry becomes sane again.
            fusBearingDeg = fusDistanceIn = fusTargetTicks = Double.NaN;
            fusPrevBearingMs = -1;
            fusRateDps = 0;
            return;
        }
        bankAimCorrectionDeg = bankAimCorrectionForDistance(fusDistanceIn);

        boolean odometryMotionActive = isOdometryMotionActive();
        if (!odometryMotionActive) {
            fusRateDps = 0;
            fusPrevBearingMs = lastOdoReadMs;
        } else if (fusPrevBearingMs < 0 || lastOdoReadMs > fusPrevBearingMs) {
            double rate = clamp(odometryBearingRateDegPerSec(),
                    -MAX_TARGET_RATE_DEG_PER_SEC, MAX_TARGET_RATE_DEG_PER_SEC);
            fusRateDps = fusPrevBearingMs < 0 ? rate
                    : fusRateDps + FUSION_RATE_FILTER_ALPHA * (rate - fusRateDps);
            fusPrevBearingMs = lastOdoReadMs;
        }

        predictionLeadDeg = 0;
        if (VELOCITY_PREDICTION_ENABLED && odometryMotionActive) {
            double lookaheadS = Math.max(0, VELOCITY_PREDICTION_LOOKAHEAD_MS) / 1000.0;
            predictionLeadDeg = clamp(
                    fusRateDps * lookaheadS,
                    -Math.abs(VELOCITY_PREDICTION_MAX_LEAD_DEG),
                    Math.abs(VELOCITY_PREDICTION_MAX_LEAD_DEG));
        }
        fusTargetTicks = AIM_DIRECTION_SIGN
                * (calibratedAimBearingDeg(fusBearingDeg + predictionLeadDeg)
                + bankAimCorrectionDeg)
                * TICKS_PER_DEGREE;

    }

    private void applyAutomaticControl(double nowMs, int currentTicks) {
        if (!targetTicksInitialized) targetTicks = currentTicks;
        dbgVisionMotionDeltaDeg = 0;

        if (trackingState == TrackingState.FAULT) {
            targetTicks = currentTicks;
            targetTicksInitialized = true;
            targetVelocityTicksPerSecond = 0;
            controlTargetTicks = currentTicks;
            appliedPower = 0;
            writePower(0);
            return;
        }

        if (trackingState == TrackingState.VISION
                && Double.isFinite(visionTargetTicks)) {
            targetTicks = visionTargetTicks;
            targetTicksInitialized = true;
            targetVelocityTicksPerSecond = 0;
            if (directVisionFusionTrusted && isOdometryMotionActive()
                    && visionSolutionTimeMs >= 0 && Double.isFinite(visionSolutionBearingDeg)) {
                double solutionAgeSeconds = clamp((nowMs - visionSolutionTimeMs) / 1000.0,
                        0, MAX_RESULT_AGE_MS / 1000.0);
                dbgVisionMotionDeltaDeg = fusRateDps * solutionAgeSeconds + predictionLeadDeg;
                targetTicks += AIM_DIRECTION_SIGN * TICKS_PER_DEGREE
                        * (calibratedAimBearingDeg(visionSolutionBearingDeg + dbgVisionMotionDeltaDeg)
                        - calibratedAimBearingDeg(visionSolutionBearingDeg));
                targetVelocityTicksPerSecond = AIM_DIRECTION_SIGN
                        * clamp(fusRateDps, -MAX_TARGET_RATE_DEG_PER_SEC, MAX_TARGET_RATE_DEG_PER_SEC)
                        * TICKS_PER_DEGREE;
            }
        } else if (ODOMETRY_FUSION_ENABLED
                && (trackingState == TrackingState.LANDMARK
                || trackingState == TrackingState.ODOMETRY)
                && Double.isFinite(fusTargetTicks)) {
            targetTicks = fusTargetTicks;
            double lastVisualMs = Math.max(lastTargetSeenMs, lastLandmarkAssistMs);
            boolean recentVisualCorrection = lastVisualMs >= 0
                    && nowMs - lastVisualMs <= Math.max(0, VISUAL_READY_MAX_AGE_MS);
            if (trackingState == TrackingState.ODOMETRY && !recentVisualCorrection) {
                targetTicks = AIM_DIRECTION_SIGN * fusBearingDeg * TICKS_PER_DEGREE;
            }
            targetTicksInitialized = true;
            targetVelocityTicksPerSecond = !isOdometryMotionActive() ? 0 : AIM_DIRECTION_SIGN
                    * clamp(fusRateDps,
                    -MAX_TARGET_RATE_DEG_PER_SEC, MAX_TARGET_RATE_DEG_PER_SEC)
                    * TICKS_PER_DEGREE;
        } else {
            targetVelocityTicksPerSecond = 0;
        }

        dbgRequestedTargetTicks = targetTicks;
        controlTargetTicks = resolveTargetTicksWithinLimits(
                dbgRequestedTargetTicks, currentTicks);
        targetWrapped = isEquivalentRevolution(
                dbgRequestedTargetTicks, controlTargetTicks)
                && Math.abs(controlTargetTicks - dbgRequestedTargetTicks) > 1e-6;
        targetClamped = !targetWrapped
                && Math.abs(controlTargetTicks - dbgRequestedTargetTicks) > 1e-6;
        if (targetClamped) targetVelocityTicksPerSecond = 0;
        double positionError = controlTargetTicks - currentTicks;

        dbgP = dbgD = dbgStiction = dbgRawPower = dbgDesiredPower = 0;
        dbgScale = 1;
        dbgSaturated = false;
        boolean stallSafetyHolding = updateNearTargetStallSafety(positionError, nowMs);
        if (stallSafetyHolding) {
            appliedPower = 0;
        } else {
            TurretPositionController.Output output = positionController.calculate(
                    positionError,
                    targetVelocityTicksPerSecond,
                    filteredMotorVelocityTicksPerSecond,
                    POSITION_KP,
                    VELOCITY_KD,
                    STATIC_FRICTION_POWER,
                    POSITION_TOLERANCE_TICKS);
            dbgP = output.proportional;
            dbgD = output.damping;
            dbgStiction = output.staticFriction;
            dbgRawPower = output.power;
            appliedPower = MOTOR_DIRECTION_SIGN * output.power;
        }
        dbgDesiredPower = appliedPower;
        dbgSaturated = Math.abs(appliedPower) > MAX_TURRET_POWER;
        appliedPower = limitAtSoftStops(
                clamp(appliedPower, -MAX_TURRET_POWER, MAX_TURRET_POWER), currentTicks);
        writePower(appliedPower);
    }

    /** Stops a near-target mechanical stall, but retries when the requested aim moves. */
    private boolean updateNearTargetStallSafety(double positionError, double nowMs) {
        double absError = Math.abs(positionError);
        if (nearTargetStallHolding) {
            boolean setpointMoved = Math.abs(
                    controlTargetTicks - nearTargetStallSetpointTicks)
                    >= NEAR_TARGET_STALL_RETRY_DELTA_TICKS;
            if (!setpointMoved && absError > POSITION_TOLERANCE_TICKS
                    && absError <= NEAR_TARGET_STALL_WINDOW_TICKS) {
                return true;
            }
            resetNearTargetStallSafety();
        }

        boolean nearlyStalled = absError > POSITION_TOLERANCE_TICKS
                && absError <= NEAR_TARGET_STALL_WINDOW_TICKS
                && Math.abs(targetVelocityTicksPerSecond) < 2.0
                && Math.abs(filteredMotorVelocityTicksPerSecond)
                <= NEAR_TARGET_STALL_MAX_VELOCITY_TPS;
        if (!nearlyStalled) {
            nearTargetStallSinceMs = -1;
            nearTargetStallSetpointTicks = Double.NaN;
            return false;
        }
        if (nearTargetStallSinceMs < 0
                || Math.abs(controlTargetTicks - nearTargetStallSetpointTicks)
                >= NEAR_TARGET_STALL_RETRY_DELTA_TICKS) {
            nearTargetStallSinceMs = nowMs;
            nearTargetStallSetpointTicks = controlTargetTicks;
            return false;
        }
        if (nowMs - nearTargetStallSinceMs < NEAR_TARGET_STALL_TIMEOUT_MS) {
            return false;
        }

        nearTargetStallHolding = true;
        event(String.format(java.util.Locale.US,
                "NEAR_TARGET_STALL_HOLD error=%+.1f target=%.1f ticks=%d",
                positionError, controlTargetTicks, lastTicks));
        return true;
    }

    private void resetNearTargetStallSafety() {
        nearTargetStallSinceMs = -1;
        nearTargetStallSetpointTicks = Double.NaN;
        nearTargetStallHolding = false;
    }

    private void updateFilteredMotorVelocity() {
        double rawVelocity = turretMotor.getVelocity();
        rawMotorVelocityTps = rawVelocity;
        if (!motorVelocityInitialized) {
            filteredMotorVelocityTicksPerSecond = rawVelocity;
            motorVelocityInitialized = true;
            return;
        }
        filteredMotorVelocityTicksPerSecond += MOTOR_VELOCITY_FILTER_ALPHA
                * (rawVelocity - filteredMotorVelocityTicksPerSecond);
    }

    private void applyManualControl(int currentTicks) {
        dbgVisionMotionDeltaDeg = 0;
        targetTicksInitialized = false;
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        dbgP = dbgD = dbgStiction = dbgRawPower = 0;
        dbgDesiredPower = manualPower;
        dbgScale = 1;
        appliedPower = limitAtSoftStops(manualPower, currentTicks);
        targetClamped = false;
        targetWrapped = false;
        dbgRequestedTargetTicks = currentTicks;
        controlTargetTicks = currentTicks;
        writePower(appliedPower);
    }

    /** Every setPower is a ~1-2 ms hub command; skip it when nothing meaningful changed. */
    private void writePower(double power) {
        if (Double.isNaN(lastWrittenPower)
                || Math.abs(power - lastWrittenPower) > 0.004
                || (power == 0) != (lastWrittenPower == 0)) {
            turretMotor.setPower(power);
            lastWrittenPower = power;
        }
    }

    private void updateIndicator() {
        double position;
        if (!autoAimEnabled) {
            position = LED_MANUAL_POSITION;
        } else if (aimReady && trackingState == TrackingState.VISION) {
            // Green is reserved for a stable, currently visible Limelight target.
            position = LED_VISION_LOCK_POSITION;
        } else if (aimReady && (trackingState == TrackingState.LANDMARK
                || trackingState == TrackingState.ODOMETRY)) {
            // Settled from saved target state without direct target-tag confidence.
            position = LED_ODOMETRY_POSITION;
        } else {
            position = LED_ALIGNING_POSITION;
        }
        writeIndicatorPosition(position);
    }

    private void writeIndicatorPosition(double position) {
        indicatorPosition = position;
        if (!robot.isShooterIndicatorEnabled()) {
            if (robot.shooterLed.isPwmEnabled()) robot.shooterLed.setPwmDisable();
            return;
        }
        boolean pwmEnabled = robot.shooterLed.isPwmEnabled();
        if (pwmEnabled
                && Double.isFinite(indicatorPosition)
                && Math.abs(position - robot.shooterLed.getPosition()) < LED_MIN_POSITION_CHANGE) {
            return;
        }
        if (!pwmEnabled) robot.shooterLed.setPwmEnable();
        robot.shooterLed.setPosition(position);
    }

    private double limitAtSoftStops(double power, int currentTicks) {
        double tickDirection = MOTOR_DIRECTION_SIGN * power;
        // Beyond a hard limit, block outward power but still allow a slow manual
        // recovery toward the legal range. Automatic control remains disabled.
        if (currentTicks < MIN_TURRET_TICKS - HARD_LIMIT_OVERRUN_TICKS) {
            return tickDirection > 0 ? power : 0;
        }
        if (currentTicks > MAX_TURRET_TICKS + HARD_LIMIT_OVERRUN_TICKS) {
            return tickDirection < 0 ? power : 0;
        }
        if (currentTicks >= MAX_TURRET_TICKS && tickDirection > 0) return 0;
        if (currentTicks <= MIN_TURRET_TICKS && tickDirection < 0) return 0;
        return power;
    }

    /**
     * Maps an angular target to the closest equivalent encoder target inside
     * the physical soft stops. If no equivalent revolution is reachable, clamp
     * to the nearest numeric stop. This is intentionally simple: a target just
     * past -100 must become -100, never the opposite +400 stop.
     */
    private double resolveTargetTicksWithinLimits(
            double requestedTicks, double currentTicks) {
        if (!Double.isFinite(requestedTicks)) {
            blindSectorHoldTicks = Double.NaN;
            return clampStatic(currentTicks, MIN_TURRET_TICKS, MAX_TURRET_TICKS);
        }
        double revolution = Math.abs(TURRET_TICKS_PER_REVOLUTION);
        if (revolution < 1e-6) {
            blindSectorHoldTicks = Double.NaN;
            return clampStatic(requestedTicks, MIN_TURRET_TICKS, MAX_TURRET_TICKS);
        }

        long firstTurn = (long) Math.ceil(
                (MIN_TURRET_TICKS - requestedTicks) / revolution);
        long lastTurn = (long) Math.floor(
                (MAX_TURRET_TICKS - requestedTicks) / revolution);
        if (firstTurn <= lastTurn) {
            blindSectorHoldTicks = Double.NaN;
            double best = requestedTicks + firstTurn * revolution;
            double bestTravel = Math.abs(best - currentTicks);
            for (long turn = firstTurn + 1; turn <= lastTurn; turn++) {
                double candidate = requestedTicks + turn * revolution;
                double travel = Math.abs(candidate - currentTicks);
                if (travel < bestTravel) {
                    best = candidate;
                    bestTravel = travel;
                }
            }
            return best;
        }

        // No equivalent angle is physically reachable: the target is behind
        // the turret's cable-safe sector. Select the nearest numeric stop once
        // and hold it through the bearing's +/-360 representation change. This
        // prevents +MAX <-> MIN command flips while retaining full odometry
        // tracking as soon as the target re-enters the reachable sector.
        if (!Double.isFinite(blindSectorHoldTicks)) {
            blindSectorHoldTicks = clampStatic(
                    requestedTicks, MIN_TURRET_TICKS, MAX_TURRET_TICKS);
        }
        return blindSectorHoldTicks;
    }

    private static boolean isEquivalentRevolution(double firstTicks, double secondTicks) {
        double turns = (secondTicks - firstTicks) / TURRET_TICKS_PER_REVOLUTION;
        return Double.isFinite(turns) && Math.abs(turns - Math.rint(turns)) < 1e-6;
    }

    private static double clampStatic(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    /** Builds one observation candidate for every BIOBUZZ CELL cluster in view. */
    private List<ClusterCandidate> createClusterCandidates(
            List<LLResultTypes.FiducialResult> tags) {
        List<ClusterCandidate> candidates = new ArrayList<>();
        if (tags == null || tags.isEmpty()) return candidates;

        @SuppressWarnings("unchecked")
        List<LLResultTypes.FiducialResult>[] buckets = new List[CLUSTER_SLOT_COUNT];
        for (int i = 0; i < buckets.length; i++) buckets[i] = new ArrayList<>();
        for (LLResultTypes.FiducialResult tag : tags) {
            int slot = clusterSlotForFirstId(clusterFirstIdForTag(tag.getFiducialId()));
            if (slot >= 0) buckets[slot].add(tag);
        }
        for (int slot = 0; slot < buckets.length; slot++) {
            ClusterCandidate candidate = createClusterCandidate(
                    30 + 4 * slot, buckets[slot]);
            if (candidate != null) candidates.add(candidate);
        }
        return candidates;
    }

    /** Selects only the upward CELL belonging to our alliance as a shooting target. */
    private List<LLResultTypes.FiducialResult> selectTargetClusterTags(
            List<ClusterCandidate> candidates, double frameTimestamp) {
        List<LLResultTypes.FiducialResult> empty = new ArrayList<>();
        if (candidates == null || candidates.isEmpty()) {
            selectedClusterRollDeg = Double.NaN;
            clearPendingCluster();
            return empty;
        }

        int firstClusterId = alliance == Alliance.RED
                ? RED_SCORING_CLUSTER_FIRST_ID : BLUE_AUDIENCE_CLUSTER_FIRST_ID;
        int secondClusterId = alliance == Alliance.RED
                ? RED_AUDIENCE_CLUSTER_FIRST_ID : BLUE_SCORING_CLUSTER_FIRST_ID;
        ClusterCandidate first = null;
        ClusterCandidate second = null;
        for (ClusterCandidate candidate : candidates) {
            if (candidate.firstId == firstClusterId) first = candidate;
            if (candidate.firstId == secondClusterId) second = candidate;
        }
        ClusterCandidate selected = chooseScorableCluster(first, second);
        if (selected == null) {
            selectedClusterRollDeg = Double.NaN;
            clearPendingCluster();
            return empty;
        }

        if (selectedClusterFirstId != selected.firstId) {
            int previousClusterFirstId = selectedClusterFirstId;
            if (pendingClusterFirstId != selected.firstId) {
                pendingClusterFirstId = selected.firstId;
                pendingClusterFrames = 1;
                pendingClusterLastFrameTimestamp = frameTimestamp;
            } else if (frameTimestamp != pendingClusterLastFrameTimestamp) {
                pendingClusterFrames++;
                pendingClusterLastFrameTimestamp = frameTimestamp;
            }
            if (pendingClusterFrames < CLUSTER_SWITCH_CONFIRM_FRAMES) {
                selectedClusterRollDeg = Double.NaN;
                return empty;
            }
            selectedClusterFirstId = selected.firstId;
            clearLandmarkLinks();
            resetSideAim();
            targetTicksInitialized = false;
            // Keep the previous field point until updateFusionFromFrame accepts
            // a consistent replacement. Clearing it here made the turret forget
            // the hive during the exact transition where memory matters most.
            clearFusionPending();
            resetMeasurementHistory(true);
            event(String.format(java.util.Locale.US,
                    "CELL_SWITCH old=%d new=%d memory=%s",
                    previousClusterFirstId, selected.firstId,
                    fusValid ? "PRESERVED" : "EMPTY"));
        }
        clearPendingCluster();
        selectedClusterRollDeg = selected.rollDeg;
        selectedTagId = Integer.MAX_VALUE;
        for (LLResultTypes.FiducialResult tag : selected.tags) {
            selectedTagId = Math.min(selectedTagId, tag.getFiducialId());
        }
        return selected.tags;
    }

    private void clearPendingCluster() {
        pendingClusterFirstId = -1;
        pendingClusterFrames = 0;
        pendingClusterLastFrameTimestamp = Double.NaN;
    }

    private ClusterCandidate createClusterCandidate(
            int firstId, List<LLResultTypes.FiducialResult> tags) {
        if (tags.isEmpty()) return null;

        double sinRoll = 0;
        double cosRoll = 0;
        double totalArea = 0;
        int rollSamples = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag.getTargetPoseCameraSpace() == null
                    || tag.getTargetPoseCameraSpace().getOrientation() == null) continue;
            // This 3D pose roll already has the direction needed to distinguish
            // the upward and downward BIOBUZZ CELL on our mounted camera. Unlike
            // 2D tx/ty, applying the camera's 180-degree stream roll here swaps
            // which CELL is considered scorable.
            double rollDeg = tag.getTargetPoseCameraSpace().getOrientation()
                    .getRoll(AngleUnit.DEGREES);
            if (!Double.isFinite(rollDeg)) continue;
            double rollRad = Math.toRadians(rollDeg);
            sinRoll += Math.sin(rollRad);
            cosRoll += Math.cos(rollRad);
            totalArea += Math.max(0, tag.getTargetArea());
            rollSamples++;
        }
        if (rollSamples == 0) return null;

        double averageRollDeg = Math.toDegrees(Math.atan2(sinRoll, cosRoll));
        return new ClusterCandidate(firstId, tags, averageRollDeg, totalArea);
    }

    private ClusterCandidate chooseScorableCluster(
            ClusterCandidate first, ClusterCandidate second) {
        boolean firstScorable = first != null && Math.abs(first.rollDeg) < 90.0;
        boolean secondScorable = second != null && Math.abs(second.rollDeg) < 90.0;
        if (firstScorable && !secondScorable) return first;
        if (secondScorable && !firstScorable) return second;
        if (!firstScorable) return null;

        // Both should not normally be upright. Prefer the stronger observation.
        if (first.tags.size() != second.tags.size()) {
            return first.tags.size() > second.tags.size() ? first : second;
        }
        return first.totalArea >= second.totalArea ? first : second;
    }

    private static class ClusterCandidate {
        final int firstId;
        final List<LLResultTypes.FiducialResult> tags;
        final double rollDeg;
        final double totalArea;

        ClusterCandidate(int firstId, List<LLResultTypes.FiducialResult> tags,
                         double rollDeg, double totalArea) {
            this.firstId = firstId;
            this.tags = tags;
            this.rollDeg = rollDeg;
            this.totalArea = totalArea;
        }
    }

    private static int clusterSlotForFirstId(int firstId) {
        if (firstId < 30 || firstId > 42 || ((firstId - 30) % 4) != 0) return -1;
        return (firstId - 30) / 4;
    }

    private void clearLandmarkLinks() {
        Arrays.fill(landmarkLinkValid, false);
        Arrays.fill(landmarkToTargetXIn, Double.NaN);
        Arrays.fill(landmarkToTargetYIn, Double.NaN);
        Arrays.fill(landmarkReferenceRollDeg, Double.NaN);
        Arrays.fill(landmarkLinkLearnedMs, Double.NaN);
        landmarkLinksTargetClusterFirstId = -1;
        landmarkVisionActive = false;
        landmarkSourceClusterFirstId = -1;
        landmarkStableFrames = 0;
        lastLandmarkAssistMs = -1;
    }

    /**
     * Learns where other visible moving clusters are relative to the current
     * shooting target. The relation is discarded whenever the target CELL changes.
     */
    private void learnLandmarkLinks(
            double nowMs,
            double captureTimeMs,
            double ticksAtCapture,
            double[] targetMeasurement,
            List<ClusterCandidate> candidates) {
        if (!LANDMARK_ASSIST_ENABLED || targetMeasurement == null
                || selectedClusterFirstId < 0) return;

        if (landmarkLinksTargetClusterFirstId != selectedClusterFirstId) {
            clearLandmarkLinks();
            landmarkLinksTargetClusterFirstId = selectedClusterFirstId;
        }
        for (ClusterCandidate candidate : candidates) {
            if (candidate.firstId == selectedClusterFirstId) continue;
            int slot = clusterSlotForFirstId(candidate.firstId);
            if (slot < 0) continue;
            double[] landmarkMeasurement = clusterFieldMeasurement(
                    candidate, captureTimeMs, ticksAtCapture);
            if (landmarkMeasurement == null) continue;
            landmarkToTargetXIn[slot] = targetMeasurement[0] - landmarkMeasurement[0];
            landmarkToTargetYIn[slot] = targetMeasurement[1] - landmarkMeasurement[1];
            landmarkReferenceRollDeg[slot] = candidate.rollDeg;
            landmarkLinkLearnedMs[slot] = nowMs;
            landmarkLinkValid[slot] = true;
        }
    }

    /** Uses the strongest unchanged learned cluster to correct target memory. */
    private boolean updateFusionFromLandmarks(
            double nowMs,
            double captureTimeMs,
            double ticksAtCapture,
            List<ClusterCandidate> candidates) {
        landmarkVisionActive = false;
        if (!LANDMARK_ASSIST_ENABLED || !fusValid
                || landmarkLinksTargetClusterFirstId != selectedClusterFirstId) {
            landmarkStableFrames = 0;
            landmarkSourceClusterFirstId = -1;
            return false;
        }

        ClusterCandidate best = null;
        for (ClusterCandidate candidate : candidates) {
            int slot = clusterSlotForFirstId(candidate.firstId);
            if (slot < 0 || !landmarkLinkValid[slot]) continue;
            if (nowMs - landmarkLinkLearnedMs[slot]
                    > Math.max(0, LANDMARK_MAX_LINK_AGE_MS)) continue;
            double rollDifference = Math.abs(wrapDeg(
                    candidate.rollDeg - landmarkReferenceRollDeg[slot]));
            if (rollDifference > Math.max(0, LANDMARK_ROLL_MATCH_DEG)) continue;
            if (best == null
                    || candidate.tags.size() > best.tags.size()
                    || (candidate.tags.size() == best.tags.size()
                    && candidate.totalArea > best.totalArea)) {
                best = candidate;
            }
        }
        if (best == null) {
            landmarkStableFrames = 0;
            landmarkSourceClusterFirstId = -1;
            return false;
        }

        int slot = clusterSlotForFirstId(best.firstId);
        double[] landmarkMeasurement = clusterFieldMeasurement(
                best, captureTimeMs, ticksAtCapture);
        if (landmarkMeasurement == null) {
            landmarkStableFrames = 0;
            return false;
        }
        double[] inferredTarget = new double[]{
                landmarkMeasurement[0] + landmarkToTargetXIn[slot],
                landmarkMeasurement[1] + landmarkToTargetYIn[slot]};
        boolean accepted = updateFusionFromFieldMeasurement(
                nowMs, inferredTarget, "landmark-" + best.firstId);
        if (!accepted) {
            landmarkStableFrames = 0;
            return false;
        }

        if (landmarkSourceClusterFirstId == best.firstId) {
            landmarkStableFrames++;
        } else {
            landmarkSourceClusterFirstId = best.firstId;
            landmarkStableFrames = 1;
        }
        landmarkVisionActive = true;
        lastLandmarkAssistMs = nowMs;
        return true;
    }

    /** Field-space center of any visible CELL cluster at the frame capture time. */
    private double[] clusterFieldMeasurement(
            ClusterCandidate candidate,
            double captureTimeMs,
            double ticksAtCapture) {
        ClusterAim aim = calculateClusterAim(
                candidate.tags, candidate.firstId, false);
        if (!Double.isFinite(aim.txDeg)) return null;
        double distanceIn = aim.horizontalDistanceIn;
        if (!Double.isFinite(distanceIn)) {
            int tagId = minimumTagId(candidate.tags);
            distanceIn = estimateTagFloorForwardFromTy(
                    aim.averageTyDeg, tagId, candidate.firstId);
        }
        if (!Double.isFinite(distanceIn) || distanceIn < 1.0
                || distanceIn > MAX_DISTANCE_IN) return null;
        double bearingDeg = aim.txDeg
                + ticksAtCapture / (AIM_DIRECTION_SIGN * TICKS_PER_DEGREE);
        return fieldMeasurementFromFrame(captureTimeMs, bearingDeg, distanceIn);
    }

    /** Horizontal aim to the official cluster origin, not to an individual tag. */
    private ClusterAim calculateClusterAim(
            List<LLResultTypes.FiducialResult> tags) {
        return calculateClusterAim(tags, selectedClusterFirstId, true);
    }

    /** Same geometry for a non-target cluster, without changing target/side state. */
    private ClusterAim calculateClusterAim(
            List<LLResultTypes.FiducialResult> tags,
            int clusterFirstId,
            boolean selectedTarget) {
        int count = tags.size();
        double sumTy = 0;

        if (selectedTarget) updateSideAim(tags, clusterFirstId);

        for (LLResultTypes.FiducialResult tag : tags) {
            sumTy += correctedTargetYDegrees(tag);
        }

        double averageTyDeg = sumTy / count;
        // Height + Ty gives a stable range source. Keep its raw value responsive for
        // RPM, but filter the copy used by horizontal parallax so Ty noise cannot
        // move the turret setpoint left and right while the robot is stationary.
        double measuredTagPlaneDepthIn = estimateOpticalDepthFromTy(
                averageTyDeg, minimumTagId(tags), clusterFirstId);
        if (selectedTarget && !Double.isFinite(measuredTagPlaneDepthIn)) {
            measuredTagPlaneDepthIn = lastClusterTagPlaneDepthIn;
        }

        double aimTagPlaneDepthIn = measuredTagPlaneDepthIn;
        if (selectedTarget && Double.isFinite(measuredTagPlaneDepthIn)
                && Double.isFinite(lastClusterTagPlaneDepthIn)
                && Math.abs(measuredTagPlaneDepthIn - lastClusterTagPlaneDepthIn)
                <= AIM_DEPTH_RESEED_DELTA_IN) {
            double depthGain = robotStopped
                    ? AIM_DEPTH_FILTER_ALPHA_STILL : AIM_DEPTH_FILTER_ALPHA_MOVING;
            aimTagPlaneDepthIn = lastClusterTagPlaneDepthIn
                    + depthGain * (measuredTagPlaneDepthIn - lastClusterTagPlaneDepthIn);
        }
        double aimClusterLateralIn = Double.NaN;
        double measuredClusterLateralIn = Double.NaN;

        if (Double.isFinite(aimTagPlaneDepthIn)
                && Double.isFinite(measuredTagPlaneDepthIn)
                && aimTagPlaneDepthIn > CLUSTER_AIM_POINT_FORWARD_OF_TAGS_IN
                + CLUSTER_AIM_POINT_ABOVE_TAGS_IN + 1.0
                && measuredTagPlaneDepthIn > CLUSTER_AIM_POINT_FORWARD_OF_TAGS_IN
                + CLUSTER_AIM_POINT_ABOVE_TAGS_IN + 1.0) {
            double aimLateralSum = 0;
            double measuredLateralSum = 0;
            for (LLResultTypes.FiducialResult tag : tags) {
                double correctedTxDeg = correctedTargetXDegrees(tag);
                double tanTx = Math.tan(Math.toRadians(correctedTxDeg));
                double tagXIn = clusterXForTag(tag.getFiducialId(), clusterFirstId);
                aimLateralSum += aimTagPlaneDepthIn * tanTx - tagXIn;
                measuredLateralSum += measuredTagPlaneDepthIn * tanTx - tagXIn;
            }
            aimClusterLateralIn = aimLateralSum / count;
            measuredClusterLateralIn = measuredLateralSum / count;
            if (selectedTarget) lastClusterTagPlaneDepthIn = aimTagPlaneDepthIn;
        }

        boolean geometryValid = Double.isFinite(aimClusterLateralIn)
                && Double.isFinite(measuredClusterLateralIn)
                && Double.isFinite(aimTagPlaneDepthIn)
                && Double.isFinite(measuredTagPlaneDepthIn);
        if (selectedTarget) clusterGeometryValid = geometryValid;
        double centerTxDeg;
        double horizontalDistanceIn = Double.NaN;
        if (geometryValid) {
            // SDK cluster coordinates put each tag behind and below the CELL opening
            // origin. Project that field-space offset into the upward-pitched camera.
            double cameraPitchRad = Math.toRadians(CAMERA_UP_ANGLE_DEG);
            double tagToOriginDepthIn = CLUSTER_AIM_POINT_FORWARD_OF_TAGS_IN
                    * Math.cos(cameraPitchRad)
                    - CLUSTER_AIM_POINT_ABOVE_TAGS_IN * Math.sin(cameraPitchRad);
            double aimPointDepthIn = aimTagPlaneDepthIn - tagToOriginDepthIn;
            double measuredAimPointDepthIn = measuredTagPlaneDepthIn
                    - tagToOriginDepthIn;

            // The Limelight is left of the shooter. Convert the opening's lateral
            // position from the camera origin to the shooter origin before aiming.
            // This is a distance-based parallax correction, not a fixed angle.
            double aimShooterLateralIn = aimClusterLateralIn
                    - CAMERA_LEFT_OF_SHOOTER_IN;
            centerTxDeg = Math.toDegrees(
                    Math.atan2(aimShooterLateralIn, aimPointDepthIn));

            double tagVerticalOpticalIn = measuredTagPlaneDepthIn
                    * Math.tan(Math.toRadians(averageTyDeg));
            double aimPointVerticalOpticalIn = tagVerticalOpticalIn
                    + CLUSTER_AIM_POINT_FORWARD_OF_TAGS_IN * Math.sin(cameraPitchRad)
                    + CLUSTER_AIM_POINT_ABOVE_TAGS_IN * Math.cos(cameraPitchRad);
            double aimPointForwardIn = measuredAimPointDepthIn * Math.cos(cameraPitchRad)
                    - aimPointVerticalOpticalIn * Math.sin(cameraPitchRad);
            double measuredShooterLateralIn = measuredClusterLateralIn
                    - CAMERA_LEFT_OF_SHOOTER_IN;
            horizontalDistanceIn = Math.hypot(
                    aimPointForwardIn, measuredShooterLateralIn);
        } else {
            centerTxDeg = Double.NaN;
        }
        return new ClusterAim(centerTxDeg, averageTyDeg, horizontalDistanceIn);
    }

    /** Converts the selected lateral edge into an angle without moving the saved hive. */
    private double bankAimCorrectionForDistance(double distanceIn) {
        if (!Double.isFinite(distanceIn) || distanceIn < 1.0) return 0;
        return Math.toDegrees(Math.atan2(bankAimOffsetIn, distanceIn));
    }

    /**
     * Locates the camera left/right of the complete four-tag cluster. Each pose
     * is relative to one tag, so adding that tag's cluster X offset produces a
     * common opening-centered coordinate before the observations are averaged.
     */
    private void updateSideAim(
            List<LLResultTypes.FiducialResult> tags, int clusterFirstId) {
        double cameraClusterXSumIn = 0;
        int samples = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag.getCameraPoseTargetSpace() == null
                    || tag.getCameraPoseTargetSpace().getPosition() == null) continue;
            Position cameraPosition = tag.getCameraPoseTargetSpace().getPosition();
            double cameraXIn = DistanceUnit.INCH.fromUnit(
                    cameraPosition.unit, cameraPosition.x);
            if (!Double.isFinite(cameraXIn)) continue;
            cameraClusterXSumIn += cameraXIn
                    + clusterXForTag(tag.getFiducialId(), clusterFirstId);
            samples++;
        }
        if (samples == 0) return;

        double measuredSideIn = cameraClusterXSumIn / samples;
        if (!Double.isFinite(cameraSideOfClusterIn)) {
            cameraSideOfClusterIn = measuredSideIn;
        } else {
            cameraSideOfClusterIn += SIDE_AIM_FILTER_ALPHA
                    * (measuredSideIn - cameraSideOfClusterIn);
        }

        // The Limelight is left of the shooter, so convert the camera's
        // target-space position into the shooter's position before deciding
        // which side/edge should be used.
        shooterSideOfClusterIn = cameraSideOfClusterIn + CAMERA_LEFT_OF_SHOOTER_IN;

        // Pick the opposite side of the hive, then latch it. It may only switch
        // once the shooter clearly crosses the opposite side of center AND the
        // time guard expires. This rejects frame noise and small driver motion.
        double nowMs = clock.milliseconds();
        double switchBoundaryIn = Math.max(0, Math.abs(BANK_AIM_SWITCH_HYSTERESIS_IN));
        if (bankAimTargetSideSign == 0) {
            // An exact zero is the only ambiguous point; choose left once, then latch.
            bankAimTargetSideSign = shooterSideOfClusterIn < 0 ? 1 : -1;
            lastBankAimSideSwitchMs = nowMs;
        } else {
            boolean holdExpired = nowMs - lastBankAimSideSwitchMs
                    >= Math.max(0, BANK_AIM_SWITCH_HOLD_MS);
            boolean crossedForRightAim = bankAimTargetSideSign < 0
                    && shooterSideOfClusterIn < -switchBoundaryIn;
            boolean crossedForLeftAim = bankAimTargetSideSign > 0
                    && shooterSideOfClusterIn > switchBoundaryIn;
            if (holdExpired && (crossedForRightAim || crossedForLeftAim)) {
                bankAimTargetSideSign = -bankAimTargetSideSign;
                lastBankAimSideSwitchMs = nowMs;
                event("BANK_SIDE_SWITCH target=" + getBankAimSide()
                        + " shooter_side_in=" + shooterSideOfClusterIn);
            }
        }

        // Keep a non-zero side aim at center, then grow symmetrically toward
        // the maximum as the shooter moves away from the hive centerline.
        double maxOffsetIn = Math.max(0, Math.abs(BANK_AIM_MAX_OFFSET_IN));
        double centerOffsetIn = Math.min(
                Math.max(0, Math.abs(BANK_AIM_CENTER_OFFSET_IN)), maxOffsetIn);
        double sideFraction = clamp(
                Math.abs(shooterSideOfClusterIn)
                        / Math.max(0.1, Math.abs(BANK_AIM_FULL_SIDE_IN)),
                0, 1);
        double requestedMagnitudeIn = centerOffsetIn
                + (maxOffsetIn - centerOffsetIn) * sideFraction;
        bankAimOffsetIn = bankAimTargetSideSign * requestedMagnitudeIn;
    }

    private void resetSideAim() {
        cameraSideOfClusterIn = Double.NaN;
        shooterSideOfClusterIn = Double.NaN;
        bankAimOffsetIn = 0;
        bankAimTargetSideSign = 0;
        lastBankAimSideSwitchMs = Double.NEGATIVE_INFINITY;
        bankAimCorrectionDeg = 0;
    }

    private double estimateOpticalDepthFromTy(
            double targetYDegrees, int tagId, int clusterFirstId) {
        double tagAboveCameraIn = tagHeightForId(tagId, clusterFirstId) - CAMERA_HEIGHT_IN;
        double floorForwardIn = estimateTagFloorForwardFromTy(
                targetYDegrees, tagId, clusterFirstId);
        if (!Double.isFinite(floorForwardIn)) return Double.NaN;

        // Convert the field-horizontal distance back to camera optical depth;
        // calculateClusterAim later projects the opening aim point into the field plane.
        double cameraPitchRad = Math.toRadians(CAMERA_UP_ANGLE_DEG);
        return floorForwardIn * Math.cos(cameraPitchRad)
                + tagAboveCameraIn * Math.sin(cameraPitchRad);
    }

    /** Horizontal camera-to-tag distance used only if full cluster geometry is unavailable. */
    private double estimateTagFloorForwardFromTy(
            double targetYDegrees, int tagId, int clusterFirstId) {
        double tagAboveCameraIn = tagHeightForId(tagId, clusterFirstId) - CAMERA_HEIGHT_IN;
        double elevationAngleDeg = CAMERA_UP_ANGLE_DEG + targetYDegrees;
        if (!Double.isFinite(tagAboveCameraIn) || tagAboveCameraIn <= 0
                || !Double.isFinite(elevationAngleDeg)
                || elevationAngleDeg <= MIN_DISTANCE_ANGLE_DEG
                || elevationAngleDeg >= 89.0) {
            return Double.NaN;
        }
        return tagAboveCameraIn / Math.tan(Math.toRadians(elevationAngleDeg));
    }

    private double clusterXForTag(int id, int clusterFirstId) {
        int index = indexOfTag(id, clusterFirstId);
        if (index < 0 || index >= CLUSTER_TAG_X_OFFSETS_IN.length) return 0;

        // These offsets use the Limelight Tx/image convention and are ordered by
        // increasing tag ID. Reversing the scoring-wall IDs made outer-tag-only
        // observations of the same CELL disagree by about 11 degrees.
        return CLUSTER_TAG_X_OFFSETS_IN[index];
    }

    private static class ClusterAim {
        final double txDeg;
        final double averageTyDeg;
        final double horizontalDistanceIn;

        ClusterAim(
                double txDeg, double averageTyDeg, double horizontalDistanceIn) {
            this.txDeg = txDeg;
            this.averageTyDeg = averageTyDeg;
            this.horizontalDistanceIn = horizontalDistanceIn;
        }
    }

    private int clusterFirstIdForTag(int id) {
        if (id < 30 || id > 45) return -1;
        return 30 + ((id - 30) / 4) * 4;
    }

    private int indexOfTag(int id, int clusterFirstId) {
        int index = id - clusterFirstId;
        return index >= 0 && index < 4 ? index : -1;
    }

    private double tagHeightForId(int id, int clusterFirstId) {
        int index = indexOfTag(id, clusterFirstId);
        return index >= 0 && index < TAG_HEIGHTS_IN.length
                ? TAG_HEIGHTS_IN[index] : DEFAULT_TAG_HEIGHT_IN;
    }

    private static int minimumTagId(List<LLResultTypes.FiducialResult> tags) {
        int minimum = Integer.MAX_VALUE;
        for (LLResultTypes.FiducialResult tag : tags) {
            minimum = Math.min(minimum, tag.getFiducialId());
        }
        return minimum == Integer.MAX_VALUE ? -1 : minimum;
    }

    private void updateVisibleTagText(List<LLResultTypes.FiducialResult> tags) {
        allVisibleTagCount = tags == null ? 0 : tags.size();
        visibleTagMask = 0;
        if (tags == null || tags.isEmpty()) {
            visibleTagIds = "none";
            return;
        }
        StringBuilder ids = new StringBuilder();
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag.getFiducialId() < 30 || tag.getFiducialId() > 45) continue;
            visibleTagMask |= 1 << (tag.getFiducialId() - 30);
            if (ids.length() > 0) ids.append(", ");
            ids.append(tag.getFiducialId());
        }
        visibleTagIds = ids.length() == 0 ? "none BIOBUZZ" : ids.toString();
    }

    private void saveEncoderSample(double nowMs, int ticks) {
        encoderHistory.addLast(new double[]{nowMs, ticks});
        while (!encoderHistory.isEmpty()
                && nowMs - encoderHistory.peekFirst()[0] > ENCODER_HISTORY_MS) {
            encoderHistory.removeFirst();
        }
    }

    private double encoderTicksAt(double timeMs) {
        double[] previous = null;
        for (double[] sample : encoderHistory) {
            if (sample[0] >= timeMs) {
                if (previous == null) return sample[1];
                double spanMs = Math.max(sample[0] - previous[0], 0.001);
                double fraction = (timeMs - previous[0]) / spanMs;
                return previous[1] + fraction * (sample[1] - previous[1]);
            }
            previous = sample;
        }
        return previous == null ? robot.getTurretPositionTicks() : previous[1];
    }

    private double addAndMedian(double[] history, int count, double value) {
        for (int i = history.length - 1; i > 0; i--) history[i] = history[i - 1];
        history[0] = value;
        double[] sorted = Arrays.copyOf(history, Math.min(count + 1, history.length));
        Arrays.sort(sorted);
        return sorted[sorted.length / 2];
    }

    private void resetMeasurementHistory(boolean preserveFieldTarget) {
        lastFrameTimestamp = -1;
        visionTargetTicks = Double.NaN;
        visionSolutionTimeMs = -1;
        visionSolutionBearingDeg = Double.NaN;
        txHistoryCount = 0;
        distanceHistoryCount = 0;
        distanceInitialized = false;
        clearDistancePending();
        rawDistanceIn = Double.NaN;
        lastRobotBearingDeg = Double.NaN;
        if (!preserveFieldTarget) {
            fusValid = false;
        }
        odometryTrackingActive = false;
        lastClusterTagPlaneDepthIn = Double.NaN;
        clusterGeometryValid = false;
        aimReady = false;
        stableAimFrames = 0;
        lastStableVisualMs = -1;
    }

    public boolean hasTarget() { return targetVisible; }
    /** True once the selected target CELL tags have produced a trusted range. */
    public boolean hasDistance() { return distanceInitialized; }
    public boolean hasFieldTargetMemory() { return fusValid; }
    public boolean hasHardLimitFault() { return hardLimitFault; }
    public boolean isAimReady() { return aimReady; }
    public int getSelectedTagId() { return selectedTagId; }
    public Alliance getAlliance() { return alliance; }
    public int getSelectedClusterFirstId() { return selectedClusterFirstId; }
    public double getSelectedClusterRollDeg() { return selectedClusterRollDeg; }
    public double getCameraSideOfClusterIn() { return cameraSideOfClusterIn; }
    public double getShooterSideOfClusterIn() { return shooterSideOfClusterIn; }
    public double getBankAimOffsetIn() { return bankAimOffsetIn; }
    public double getBankAimCorrectionDeg() { return bankAimCorrectionDeg; }
    public String getBankAimSide() {
        if (bankAimTargetSideSign == 0) return "UNSELECTED";
        return bankAimTargetSideSign > 0 ? "RIGHT" : "LEFT";
    }
    public double getBankAimSwitchRemainingMs() {
        if (bankAimTargetSideSign == 0 || !Double.isFinite(lastBankAimSideSwitchMs)) return 0;
        return Math.max(0, Math.max(0, BANK_AIM_SWITCH_HOLD_MS)
                - (clock.milliseconds() - lastBankAimSideSwitchMs));
    }
    public double getIndicatorPosition() { return indicatorPosition; }
    public double getIndicatorPulseUs() {
        return Hardware.SHOOTER_LED_PWM_MIN_US
                + indicatorPosition * (Hardware.SHOOTER_LED_PWM_MAX_US
                - Hardware.SHOOTER_LED_PWM_MIN_US);
    }
    /** Applies a temporary test trim without changing the competition constant. */
    public void setRuntimeAimTrimDeg(double trimDeg) {
        runtimeAimTrimDeg = Double.isFinite(trimDeg)
                ? clamp(trimDeg, -15.0, 15.0) : 0.0;
    }
    public double getRuntimeAimTrimDeg() { return runtimeAimTrimDeg; }
    public double getTotalAimOffsetDeg() { return AIM_OFFSET_DEG + runtimeAimTrimDeg; }
    /** Re-seeds vision/fusion after a camera, tag, bank, or pivot geometry change. */
    public void refreshAimCalibration() {
        targetTicksInitialized = false;
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        resetSideAim();
        clearLandmarkLinks();
        clearFusionPending();
        resetMeasurementHistory(false);
    }
    public String getSelectedClusterName() {
        switch (selectedClusterFirstId) {
            case RED_SCORING_CLUSTER_FIRST_ID: return "RED SCORING";
            case RED_AUDIENCE_CLUSTER_FIRST_ID: return "RED AUDIENCE";
            case BLUE_AUDIENCE_CLUSTER_FIRST_ID: return "BLUE AUDIENCE";
            case BLUE_SCORING_CLUSTER_FIRST_ID: return "BLUE SCORING";
            default: return "NONE";
        }
    }
    public String getVisibleTagIds() { return visibleTagIds; }
    public int getVisibleTagCount() { return visibleTagCount; }
    public boolean isLandmarkTrackingActive() {
        return trackingState == TrackingState.LANDMARK;
    }
    public int getLandmarkSourceClusterFirstId() { return landmarkSourceClusterFirstId; }
    public int getLandmarkLinkCount() {
        int count = 0;
        for (boolean valid : landmarkLinkValid) if (valid) count++;
        return count;
    }
    public double getPredictionLeadDeg() { return predictionLeadDeg; }
    public double getTargetBearingRateDegPerSec() { return fusRateDps; }
    public double getFieldTargetXIn() { return fusValid ? fusX : Double.NaN; }
    public double getFieldTargetYIn() { return fusValid ? fusY : Double.NaN; }
    public boolean isTargetClamped() { return targetClamped; }
    public boolean isTargetWrapped() { return targetWrapped; }
    public double getRequestedTargetTicks() { return dbgRequestedTargetTicks; }
    public boolean isClusterGeometryValid() { return clusterGeometryValid; }
    public double getFilteredTxDeg() { return filteredTxDeg; }
    public double getDistanceIn() { return filteredDistanceIn; }
    public double getRawDistanceIn() { return rawDistanceIn; }
    public boolean isDistanceFrozenAfterShot() { return distanceFrozenAfterShot; }
    public double getRangeDisagreementIn() {
        return distanceInitialized && Double.isFinite(fusDistanceIn)
                ? filteredDistanceIn - fusDistanceIn : Double.NaN;
    }
    public boolean hasFusedDistance() {
        return ODOMETRY_FUSION_ENABLED && fusValid
                && odometryPoseValid
                && Double.isFinite(fusDistanceIn)
                && fusDistanceIn > 0 && fusDistanceIn <= MAX_DISTANCE_IN;
    }
    public double getFusedDistanceIn() { return fusDistanceIn; }
    /**
     * Range used by the shooter RPM table. This is measured only from the selected
     * target CELL tags. Helper/landmark tags and odometry may steer the turret, but
     * they must never change shooter RPM. If the target tags disappear, retain the
     * last trusted target-tag range until those target tags return.
     */
    public double getShooterDistanceIn() {
        return filteredDistanceIn;
    }
    public double getRobotForwardVelocityInPerSec() { return robotForwardVelocityInPerSec; }
    public double getRobotLeftVelocityInPerSec() { return robotLeftVelocityInPerSec; }
    public double getRobotHeadingRateDegPerSec() {
        return Math.toDegrees(robotHeadingRateRadPerSec);
    }
    public boolean isOdometryRateValid() { return odometryRateValid; }
    public boolean isOdometryPoseValid() { return odometryPoseValid; }
    public boolean isOdometryTrackingActive() { return odometryTrackingActive; }
    public TrackingState getTrackingState() { return trackingState; }
    public String getTrackingStateReason() { return trackingStateReason; }
    public double getOdometryTrackedBearingDeg() { return fusBearingDeg; }
    public double getOdometryTrackedDistanceIn() { return fusDistanceIn; }
    public double getTargetAgeMs() {
        return lastTargetSeenMs < 0
                ? Double.POSITIVE_INFINITY : clock.milliseconds() - lastTargetSeenMs;
    }
    public double getVisualCorrectionAgeMs() {
        double lastVisualCorrectionMs = Math.max(lastTargetSeenMs, lastLandmarkAssistMs);
        return lastVisualCorrectionMs < 0
                ? Double.POSITIVE_INFINITY : clock.milliseconds() - lastVisualCorrectionMs;
    }
    public double getLastVisionErrorDeg() { return lastVisionErrorDeg; }
    public double getLastLatencyMs() { return lastLatencyMs; }
    public int getCurrentTicks() { return lastTicks; }
    public int getRawEncoderTicks() { return robot.getTurretRawEncoderTicks(); }
    public int getEncoderZeroTicks() { return robot.getTurretEncoderZeroTicks(); }
    public double getTargetTicks() { return controlTargetTicks; }
    public double getPositionErrorTicks() {
        return controlTargetTicks - lastTicks;
    }
    public double getFilteredMotorVelocityTicksPerSecond() {
        return filteredMotorVelocityTicksPerSecond;
    }
    public double getReadyAfterStopMs() { return readyAfterStopMs; }
    public double getReadyAfterEnableMs() { return readyAfterEnableMs; }
    public double getUpdateMicros() { return dbgUpdateUs; }
    public double getRobotSpeedInPerSec() { return robotSpeedInPerSec; }
    public boolean isRobotStopped() { return robotStopped; }
    public double getAppliedPower() { return appliedPower; }
    public double getBatteryVolts() { return lastBatteryV; }

    public void stop() {
        turretMotor.setPower(0);
        lastWrittenPower = 0;
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        writeIndicatorPosition(LED_MANUAL_POSITION);
        robot.limelight.stop();
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
```

### ShooterRpmTester.java

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/testing/ShooterRpmTester.java`.

```java
package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

@Config
@TeleOp(name = "Shooter RPM Tester", group = "Testing")
public class ShooterRpmTester extends LinearOpMode {

    public static double SHOOTER_KP = shooterSubsystem.DEFAULT_KP;
    public static double SHOOTER_KI = shooterSubsystem.DEFAULT_KI;
    public static double SHOOTER_KD = shooterSubsystem.DEFAULT_KD;
    public static double SHOOTER_KF = shooterSubsystem.DEFAULT_KF;

    private static final double INTAKE_POWER = 1.0;
    private static final double TICKS_PER_REV = 28.0;
    private static final double KP = 0.0020;
    private static final double KF = 0.000435;
    private static final double SHOOTER_RPM_STEP = 25.0;
    private static final double TRANSFER_RPM_STEP = 100.0;
    private static final double DASHBOARD_PERIOD_SECONDS = 0.05;

    @Override
    public void runOpMode() {
        Hardware.resetInstance();
        Hardware robot = Hardware.getInstance(hardwareMap);
        robot.enableManualBulkReads();
        shooterSubsystem shooter = new shooterSubsystem(robot);
        shooter.setPidfGains(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF);
        turretSubsystem turret = new turretSubsystem(robot);
        FtcDashboard dashboard = FtcDashboard.getInstance();
        FlightRecorder recorder = FlightRecorder.start("shooter_rpm_test");
        java.util.Map<String, String> config = turretSubsystem.configSnapshot();
        config.putAll(shooter.configSnapshot());
        config.put("opmode", "ShooterRpmTester");
        config.put("shooter_rpm_step", String.valueOf(SHOOTER_RPM_STEP));
        config.put("transfer_rpm_step", String.valueOf(TRANSFER_RPM_STEP));
        recorder.writeConfig(config);
        turret.setRecorder(recorder);
        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime dashboardTimer = new ElapsedTime();

        double targetRpm = shooterSubsystem.COMPETITION_RPM;
        double targetTransferRpm = 1500.0;
        shooter.setTargetRpm(targetRpm);

        boolean intakeOn = false;
        boolean shooterOn = false;

        boolean lastRightTrigger = false;
        boolean lastLeftTrigger = false;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;
        boolean lastDpadLeft = false;
        boolean lastDpadRight = false;

        while (!isStarted() && !isStopRequested()) {
            turret.refreshVisionPipeline();
            telemetry.addLine("Shooter & Transfer RPM Tester Ready");
            telemetry.addData("Limelight Pipeline", turret.getVisionPipelineStatus());
            telemetry.addLine("LT (tap): Toggle Shooter | RT (tap): Toggle Intake");
            telemetry.addLine("A (hold): Transfer | D-pad Up/Down: Shooter +/-25 RPM");
            telemetry.addLine("D-pad L/R: Transfer +/-100 RPM | X: RED tags | Y: BLUE tags");
            telemetry.addLine("Turret motor is disabled in this test; Limelight is distance-only.");
            telemetry.update();
            idle();
        }
        if (isStopRequested()) {
            turret.stop();
            shooter.stop();
            recorder.close();
            return;
        }

        loopTimer.reset();
        dashboardTimer.reset();

        try {
            while (opModeIsActive()) {
                robot.beginLoop();
                double dtSeconds = loopTimer.seconds();
                loopTimer.reset();

                // Distance sensing only. Auto-aim stays off and manual power is zero,
                // so this tester can never command turret motion.
                if (gamepad1.x) turret.setAlliance(turretSubsystem.Alliance.RED);
                if (gamepad1.y) turret.setAlliance(turretSubsystem.Alliance.BLUE);
                turret.update(dtSeconds, false, 0.0);

                // 1. Intake Toggle (RT)
                boolean currentRightTrigger = gamepad1.right_trigger > 0.5;
                if (currentRightTrigger && !lastRightTrigger) {
                    intakeOn = !intakeOn;
                }
                lastRightTrigger = currentRightTrigger;

                if (gamepad1.right_bumper) {
                    robot.intake.setPower(-INTAKE_POWER);
                } else {
                    robot.intake.setPower(intakeOn ? INTAKE_POWER : 0.0);
                }

                // 2. Shooter Toggle (LT)
                boolean currentLeftTrigger = gamepad1.left_trigger > 0.5;
                if (currentLeftTrigger && !lastLeftTrigger) {
                    shooterOn = !shooterOn;
                }
                lastLeftTrigger = currentLeftTrigger;

                // 3. Shooter RPM Adjustments (D-pad Up/Down +/- 25 RPM)
                boolean currentDpadUp = gamepad1.dpad_up;
                if (currentDpadUp && !lastDpadUp) {
                    targetRpm += SHOOTER_RPM_STEP;
                    shooter.setTargetRpm(targetRpm);
                }
                lastDpadUp = currentDpadUp;

                boolean currentDpadDown = gamepad1.dpad_down;
                if (currentDpadDown && !lastDpadDown) {
                    targetRpm = Math.max(0, targetRpm - SHOOTER_RPM_STEP);
                    shooter.setTargetRpm(targetRpm);
                }
                lastDpadDown = currentDpadDown;

                if (validGain(SHOOTER_KP) && validGain(SHOOTER_KI)
                        && validGain(SHOOTER_KD) && validGain(SHOOTER_KF)
                        && (shooter.getKp() != SHOOTER_KP || shooter.getKi() != SHOOTER_KI
                        || shooter.getKd() != SHOOTER_KD || shooter.getKf() != SHOOTER_KF)) {
                    shooter.setPidfGains(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF);
                    config.putAll(shooter.configSnapshot());
                    recorder.writeConfig(config);
                    recorder.event("SHOOTER_PIDF " + shooter.configSnapshot());
                }
                shooter.setShooterEnabled(shooterOn);
                shooter.update(dtSeconds);

                // 4. Transfer RPM Adjustments (D-pad Left/Right +/- 100 RPM)
                boolean currentDpadLeft = gamepad1.dpad_left;
                if (currentDpadLeft && !lastDpadLeft) {
                    targetTransferRpm = Math.max(0, targetTransferRpm - TRANSFER_RPM_STEP);
                }
                lastDpadLeft = currentDpadLeft;

                boolean currentDpadRight = gamepad1.dpad_right;
                if (currentDpadRight && !lastDpadRight) {
                    targetTransferRpm += TRANSFER_RPM_STEP;
                }
                lastDpadRight = currentDpadRight;

                // 5. Transfer Feed (A hold) with RPM PIDF
                boolean transferFeeding = gamepad1.a;
                double transferPower = 0.0;
                double actualTransferTps = robot.transfer.getVelocity();
                double actualTransferRpm = (actualTransferTps * 60.0) / TICKS_PER_REV;
                if (transferFeeding) {
                    double targetTransferTps = targetTransferRpm * TICKS_PER_REV / 60.0;
                    double errorTps = targetTransferTps - actualTransferTps;

                    transferPower = (KP * errorTps) + (KF * targetTransferTps);
                    transferPower = Math.max(-1.0, Math.min(1.0, transferPower));
                }
                robot.transfer.setPower(transferFeeding ? transferPower : 0.0);

                // Save the same numeric channels used for Dashboard graphs. The files
                // remain on the Control Hub even when Dashboard has no download button.
                turret.logTo(recorder);
                shooter.logTo(recorder);
                recorder.put("test_selected_rpm", targetRpm);
                recorder.put("test_distance_used_in",
                        turret.hasDistance() ? turret.getShooterDistanceIn() : Double.NaN);
                recorder.put("test_transfer_target_rpm", targetTransferRpm);
                recorder.put("test_transfer_actual_rpm", actualTransferRpm);
                recorder.put("test_transfer_power", transferPower);
                recorder.put("test_transfer_feeding", transferFeeding);
                recorder.endRow();

                // Telemetry
                telemetry.addData("Shooter Status", shooterOn ? (shooter.isAtSpeed() ? "READY" : "SPINNING UP") : "OFF");
                telemetry.addData("Shooter Target RPM", "%.0f", targetRpm);
                telemetry.addData("Shooter Actual RPM", "%.0f", shooter.getActualRpm());
                telemetry.addData("Shooter PIDF", "P=%.6f I=%.6f D=%.6f F=%.6f",
                        shooter.getKp(), shooter.getKi(), shooter.getKd(), shooter.getKf());
                telemetry.addData("Selected Alliance", turret.getAlliance());
                telemetry.addData("Limelight Pipeline", turret.getVisionPipelineStatus());
                telemetry.addData("Visible Tags", "%s", turret.getVisibleTagIds());
                telemetry.addData("TARGET DISTANCE", formatUsedDistance(turret));
                telemetry.addData("Raw Vision Distance", formatDistance(
                        turret.getRawDistanceIn()));
                telemetry.addData("Tracked Distance", formatDistance(
                        turret.hasDistance() ? turret.getDistanceIn() : Double.NaN));
                telemetry.addData("Fused Distance", turret.hasFusedDistance()
                        ? formatDistance(turret.getFusedDistanceIn())
                        : "N/A (vision distance is still usable)");
                telemetry.addData("Distance Status", distanceStatus(turret));
                telemetry.addData("Range Protection", "shotFreeze=%s disagreement=%+.1f in",
                        turret.isDistanceFrozenAfterShot(),
                        turret.getRangeDisagreementIn());
                telemetry.addLine();
                telemetry.addData("Transfer Status", transferFeeding ? "FEEDING" : "OFF");
                telemetry.addData("Transfer Target RPM", "%.0f", targetTransferRpm);
                telemetry.addData("Transfer Actual RPM", "%.0f", actualTransferRpm);
                telemetry.addData("Transfer Power", "%.2f", transferPower);
                telemetry.update();

                if (dashboardTimer.seconds() >= DASHBOARD_PERIOD_SECONDS) {
                    dashboardTimer.reset();
                    TelemetryPacket packet = new TelemetryPacket();
                    double actualShooterRpm = shooter.getActualRpm();
                    packet.put("shooter.target_rpm", shooter.getTargetRpm());
                    packet.put("shooter.commanded_rpm", shooter.getCommandedRpm());
                    packet.put("shooter.actual_rpm", actualShooterRpm);
                    packet.put("shooter.error_rpm", shooter.getTargetRpm() - actualShooterRpm);
                    packet.put("shooter.power", shooter.getAppliedPower());
                    packet.put("shooter.p_term", shooter.getPTerm());
                    packet.put("shooter.i_term", shooter.getITerm());
                    packet.put("shooter.d_term", shooter.getDTerm());
                    packet.put("shooter.f_term", shooter.getFTerm());
                    packet.put("shooter.recovery_boost", shooter.getRecoveryBoostPower());
                    packet.put("shooter.ready", shooter.isAtSpeed() ? 1.0 : 0.0);

                    packet.put("transfer.target_rpm", targetTransferRpm);
                    packet.put("transfer.actual_rpm", actualTransferRpm);
                    packet.put("transfer.power", transferPower);
                    packet.put("transfer.feeding", transferFeeding ? 1.0 : 0.0);

                    putIfFinite(packet, "distance.used_in",
                            turret.hasDistance() ? turret.getShooterDistanceIn() : Double.NaN);
                    putIfFinite(packet, "distance.raw_vision_in", turret.getRawDistanceIn());
                    putIfFinite(packet, "distance.tracked_in",
                            turret.hasDistance() ? turret.getDistanceIn() : Double.NaN);
                    putIfFinite(packet, "distance.fused_in",
                            turret.hasFusedDistance() ? turret.getFusedDistanceIn() : Double.NaN);
                    putIfFinite(packet, "distance.vision_minus_fused_in",
                            turret.getRangeDisagreementIn());
                    packet.put("distance.shot_freeze",
                            turret.isDistanceFrozenAfterShot() ? 1.0 : 0.0);
                    packet.put("vision.target_visible", turret.hasTarget() ? 1.0 : 0.0);
                    packet.put("vision.tx_deg", turret.getFilteredTxDeg());
                    packet.put("vision.selected_tag_id", turret.getSelectedTagId());
                    packet.put("vision.cluster_first_id", turret.getSelectedClusterFirstId());

                    packet.put("turret.current_ticks", turret.getCurrentTicks());
                    packet.put("turret.power", turret.getAppliedPower());
                    dashboard.sendTelemetryPacket(packet);
                }
            }
        } finally {
            turret.stop();
            shooter.stop();
            robot.intake.setPower(0);
            robot.transfer.setPower(0);
            recorder.close();
        }
    }

    private void putIfFinite(TelemetryPacket packet, String key, double value) {
        if (Double.isFinite(value)) packet.put(key, value);
    }

    private boolean validGain(double gain) {
        return Double.isFinite(gain) && gain >= 0;
    }

    private String formatUsedDistance(turretSubsystem turret) {
        double distance = turret.getShooterDistanceIn();
        return turret.hasDistance() && Double.isFinite(distance) && distance > 0
                ? formatDistance(distance) : "NO VALID DISTANCE";
    }

    private String formatDistance(double distance) {
        return Double.isFinite(distance) && distance > 0
                ? String.format(java.util.Locale.US, "%.1f in", distance) : "N/A";
    }

    private String distanceStatus(turretSubsystem turret) {
        if (turret.hasDistance() && Double.isFinite(turret.getShooterDistanceIn())) {
            if (turret.isDistanceFrozenAfterShot()) {
                return "SHOT HOLD: LAST TARGET-TAG RANGE";
            }
            return turret.hasTarget()
                    ? "SELECTED TARGET CELL TAG RANGE"
                    : "HELD LAST TARGET-TAG RANGE (NO HELPER/ODO RPM UPDATE)";
        }
        if (turret.hasTarget()) {
            return "TAG FOUND, BUT CAMERA HEIGHT/ANGLE DID NOT PRODUCE A RANGE";
        }
        String ids = turret.getVisibleTagIds();
        if (ids != null && !ids.equals("none") && !ids.equals("none BIOBUZZ")) {
            return "TAG SEEN, BUT CELL ORIENTATION WAS REJECTED";
        }
        return "NO TARGET CELL: aim camera at HIVE; X=RED, Y=BLUE";
    }
}
```

### TwoTipAuto.java

Source: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/competitionAutoOp/TwoTip/TwoTipAuto.java`.

```java
package org.firstinspires.ftc.teamcode.opmodes.competitionAutoOp.TwoTip;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

/** Abstract base class for alliance-specific competition Autonomous routines. */
public abstract class TwoTipAuto extends OpMode {
    protected static final int AIM_WAIT_MS = 2400;
    protected static final int SHOT_SETTLE_MS = 200;
    protected static final int SHOT_FEED_MS = 1900;
    protected static final int COLLECT_MS = 2000;
    protected static final int SETTLE_MS = 150;

    protected static final double INTAKE_POWER = 0.85;
    protected static final int DRIVE_TO_FLOWER1_LINEUP_MS = 3500;
    protected static final int DRIVE_TO_FLOWER1_MS = 1500;
    protected static final int DRIVE_TO_SHOOT2_MS = 4000;
    protected static final int DRIVE_TO_FLOWER2_LINEUP_MS = 2000;
    protected static final int DRIVE_TO_FLOWER2_MS = 1500;
    protected static final int DRIVE_TO_PARK_MS = 2800;

    protected Follower follower;
    protected Hardware robot;
    protected turretSubsystem turret;
    protected shooterSubsystem shooter;
    protected final ElapsedTime loopTimer = new ElapsedTime();
    protected boolean shotSkipped;
    protected boolean driveStalled;
    protected final PoseFactory poseFactory = PoseFactory.degrees();

    protected abstract turretSubsystem.Alliance competitionAlliance();

    protected Pose getStartPose() { return poseFactory.of(32.0, 9.1, 180); }
    protected Pose getFlowerLineupPose() { return poseFactory.of(7.6, 58.0, 195.3); }
    protected Pose getFlowerPose() { return poseFactory.of(3.0, 55.9, 189.5); }
    protected Pose getShoot2Pose() { return poseFactory.of(29.0, 122.0, 81.1); }
    protected Pose getFlower2LineupPose() { return poseFactory.of(35.35, 128.0, 81.1); }
    protected Pose getFlowerPose2() { return poseFactory.of(33.3, 131, 80.04); }
    protected Pose getParkPose() { return poseFactory.of(2.0, 94.6, 359.7); }
//    protected Pose getParkPose() { return poseFactory.of(2.0, 121.2, 359.7); } far side park

    protected Path startToFlowerLineup() {
        return line(getStartPose(), getFlowerLineupPose()).linear(getStartPose(), getFlowerLineupPose());
    }
    protected Path flowerLineupToFlower() {
        return line(getFlowerLineupPose(), getFlowerPose()).linear(getFlowerLineupPose(), getFlowerPose());
    }
    protected Path flowerToShoot2() {
        return line(getFlowerPose(), getShoot2Pose()).linear(getFlowerPose(), getShoot2Pose());
    }
    protected Path shoot2ToFlower2Lineup() {
        return line(getShoot2Pose(), getFlower2LineupPose()).linear(getShoot2Pose(), getFlower2LineupPose());
    }
    protected Path flower2LineupToFlower2(){
        return line(getFlower2LineupPose(), getFlowerPose2()).linear(getFlower2LineupPose(), getFlowerPose2());
    }
    protected Path park(){
        return line(getFlowerPose2(), getParkPose()).linear(getFlowerPose2(), getParkPose());
    }

    protected Command drive(Path path, int timeoutMs) {
        return race(
                sequential(
                        follow(follower, path),
                        instant(() -> driveStalled = false)
                ),
                sequential(
                        waitMs(timeoutMs),
                        instant(() -> driveStalled = true)
                )
        );
    }

    protected Command collectFromFlower() {
        return sequential(
                instant(() -> robot.intake.setPower(INTAKE_POWER)),
                waitMs(COLLECT_MS)
        );
    }

    protected Command shootAtUpwardCell(long feedMs) {
        return sequential(
                instant(() -> {
                    shotSkipped = false;
                    robot.intake.setPower(INTAKE_POWER);
                    if (turret.hasDistance()) {
                        shooter.setTargetForDistance(turret.getShooterDistanceIn());
                    } else {
                        shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
                    }
                    shooter.setShooterEnabled(true);
                    turret.setAutoAimEnabled(true);
                }),
                race(
                        waitUntil(() -> shooter.isAtSpeed() && turret.isAimReady()),
                        waitMs(AIM_WAIT_MS)
                ),
                instant(() -> shotSkipped = !(shooter.isAtSpeed() && turret.isAimReady())),
                waitMs(SHOT_SETTLE_MS),
                instant(() -> robot.transfer.setPower(1.0)),
                waitMs(feedMs),
                instant(() -> {
                    robot.transfer.setPower(0);
                    turret.setAutoAimEnabled(false);
                })
        );
    }

    protected Command autoRoutine() {
        return sequential(
                shootAtUpwardCell(SHOT_FEED_MS),
                instant(() -> {
                    robot.transfer.setPower(0);
                    turret.setAutoAimEnabled(false);
                }),
                drive(startToFlowerLineup(), DRIVE_TO_FLOWER1_LINEUP_MS),
                waitMs(SETTLE_MS),
                instant(() -> turret.setAutoAimEnabled(true)),
                drive(flowerLineupToFlower(), DRIVE_TO_FLOWER1_MS),
                collectFromFlower(),
                instant(() -> turret.setAutoAimEnabled(false)),
                drive(flowerToShoot2(), DRIVE_TO_SHOOT2_MS),
                waitMs(SETTLE_MS),
                shootAtUpwardCell(SHOT_FEED_MS + 1000),
                instant(() -> turret.setAutoAimEnabled(false)),
                drive(shoot2ToFlower2Lineup(), DRIVE_TO_FLOWER2_LINEUP_MS),
                waitMs(SETTLE_MS),
                instant(() -> turret.setAutoAimEnabled(true)),
                drive(flower2LineupToFlower2(), DRIVE_TO_FLOWER2_MS),
                collectFromFlower(),
                shootAtUpwardCell(SHOT_FEED_MS + 1000),
                instant(() -> {
                    shooter.setShooterEnabled(false);
                    robot.intake.setPower(0);
                    turret.setAutoAimEnabled(false);
                }),
                drive(park(), DRIVE_TO_PARK_MS)
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        Hardware.resetInstance();
        robot = Hardware.getInstance(hardwareMap);
        robot.setTurretCurrentPositionAsZero();
        follower = Constants.create(hardwareMap);
        turret = new turretSubsystem(robot);
        shooter = new shooterSubsystem(robot);
        turret.setAlliance(competitionAlliance());
        shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
        follower.setPose(getStartPose());
        follower.update();
        loopTimer.reset();
    }

    @Override
    public void init_loop() {
        turret.setAlliance(competitionAlliance());
        follower.update();
        telemetry.addData("Status", "Ready - Keep robot still before Play");
        telemetry.addData("Alliance", turret.getAlliance());
        telemetry.addData("Turret Ticks (200)", robot.getTurretPositionTicks());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        loopTimer.reset();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        double dtSeconds = loopTimer.seconds();
        loopTimer.reset();
        Scheduler.execute();
        follower.update();
        if (turret.hasDistance()) {
            shooter.setTargetForDistance(turret.getShooterDistanceIn());
        } else {
            shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
        }
        shooter.update(dtSeconds);
        turret.update(dtSeconds);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Alliance / CELL", "%s / %s",
                turret.getAlliance(), turret.getSelectedClusterName());
        telemetry.addData("CELL Roll", turret.getSelectedClusterRollDeg());
        telemetry.addData("Aim Ready", turret.isAimReady());
        telemetry.addData("Shooter RPM", "target=%.0f actual=%.0f",
                shooter.getTargetRpm(), shooter.getActualRpm());
        telemetry.addData("Intake", "%.2f", robot.intake.getPower());
        telemetry.addData("Transfer", robot.transfer.getPower() != 0 ? "FEEDING" : "OFF");
        telemetry.addData("Last Drive", driveStalled ? "TIMED OUT" : "ok");
        telemetry.addData("Shot", shotSkipped ? "SKIPPED" : "armed/running");
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (robot != null) {
            robot.intake.setPower(0);
            robot.transfer.setPower(0);
        }
        if (follower != null) follower.stop();
        if (turret != null) turret.stop();
        if (shooter != null) shooter.stop();
    }
}
```

