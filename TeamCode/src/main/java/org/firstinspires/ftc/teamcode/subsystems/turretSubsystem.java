package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.hardware.OdometryConfig;
import org.firstinspires.ftc.teamcode.subsystems.turret.BankAim;
import org.firstinspires.ftc.teamcode.subsystems.turret.ClusterAimCalculator;
import org.firstinspires.ftc.teamcode.subsystems.turret.ClusterSelector;
import org.firstinspires.ftc.teamcode.subsystems.turret.AimCalibration;
import org.firstinspires.ftc.teamcode.subsystems.turret.AimReadiness;
import org.firstinspires.ftc.teamcode.subsystems.turret.DistanceFilter;
import org.firstinspires.ftc.teamcode.subsystems.turret.EncoderHistory;
import org.firstinspires.ftc.teamcode.subsystems.turret.FieldTargetFusion;
import org.firstinspires.ftc.teamcode.subsystems.turret.LandmarkTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.LimelightPipeline;
import org.firstinspires.ftc.teamcode.subsystems.turret.MotionDetector;
import org.firstinspires.ftc.teamcode.subsystems.turret.OdometryTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.OdometryShotRange;
import org.firstinspires.ftc.teamcode.subsystems.turret.SoftLimits;
import org.firstinspires.ftc.teamcode.subsystems.turret.TrackingStateMachine;
import org.firstinspires.ftc.teamcode.subsystems.turret.TransitionEvents;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretIndicator;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretConfigSnapshot;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretMotorControl;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretParts;
import org.firstinspires.ftc.teamcode.subsystems.turret.PoseFusionFilter;
import org.firstinspires.ftc.teamcode.subsystems.turret.VisionPoseEstimator;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretTelemetry;
import org.firstinspires.ftc.teamcode.subsystems.turret.VisionTracker;
import org.firstinspires.ftc.teamcode.subsystems.turret.TurretMath;

/** Owns AprilTag/odometry hive tracking and turret motor control. */
@Config
public class turretSubsystem {

    // ========================= VALUES TO CALIBRATE =========================

    /** Displayed by the test TeleOp so the deployed tuning profile is verifiable. */
    public static final String TUNE_VERSION = "v46-flight400-trial";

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
    // 2026-12-22 Kayla: 1.02 -> 1.01. Locked on tags 30-33 from left of the hive (bearing about
    // +110 deg), 1.02 added +1.4 deg and aimed slightly right (20261222_120217_auto); 1.01 adds
    // +0.7 deg. Rollback: 1.02 (Edward, turret-tune 431d68f).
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

    /** Encoder ticks per degree. Measured 2026-12-18 by hand: one full turn = 752/757 ticks
     *  (20261218_184851_testteleop), returns to 0 with no lost counts. Was 1.77 (16% low). */
    public static final double TICKS_PER_DEGREE = 2.10;

    /** Flip this sign if the turret corrects away from the target. */
    public static final double AIM_DIRECTION_SIGN = 1.0;

    /** Flip this sign if motor power and encoder tick direction disagree. */
    public static final double MOTOR_DIRECTION_SIGN = 1.0;

    /** Encoder safety limits. */
    // Measured by hand 2026-12-18 (20261218_183719_testteleop): safe ends -296 / +716, 25-tick margin.
    // 2026-12-20 Edward: -350 / +290 mechanically checked.
    // 2026-12-21 Kayla: MIN -350 -> -390 so the turret can face the hive from shoot2/flower2 in
    // the 2 Tips auto (needs about -368; 20261221_114355_auto).
    // 2026-12-21 Edward: -390 / +330 mechanically checked (turret-tune 431d68f).
    public static final int MIN_TURRET_TICKS = -390;
    public static final int MAX_TURRET_TICKS = 330;
    /**
     * Aim targets stop this far inside the soft limits, so the controller can settle before
     * the limit cuts its power (aiming exactly at a limit made it bounce: 20261222_120217_auto,
     * 303..344 ticks at flower2). Rollback: 0.
     */
    public static int LIMIT_TARGET_INSET_TICKS = 10;   // Dashboard-tunable (flower2 test)
    /**
     * When the aim is in the unreachable sector, keep holding the stop the turret is already
     * at unless the aim is more than this far (by angle) from it; otherwise the turret swung
     * ~340 deg between stops on small aim changes (20261222_120217_auto). Rollback: 0.
     */
    public static int LIMIT_SWING_HOLD_TICKS = 30;     // Dashboard-tunable (flower2 test)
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
    public static double CAMERA_HEIGHT_IN = 16.0;
    public static double DEFAULT_TAG_HEIGHT_IN = 48.2; // measured 12-17 (20261217_135620, 469 frames); was 50.9
    public static double CAMERA_UP_ANGLE_DEG = 38.0;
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
    /**
     * Tracking feedforward: constant power in the direction the target is moving, so the
     * turret keeps up with a moving aim point instead of trailing it until P builds up
     * (it trailed 4-8 deg while driving, 2026-12-19). Belt friction needs ~0.14-0.25 at any
     * speed; 0.12 stays under that so P still finishes the job. 0 = old behaviour.
     */
    public static double TRACKING_FEEDFORWARD_POWER = 0.12;
    public static final double POSITION_TOLERANCE_TICKS = 2.0;
    public static final double MOTOR_VELOCITY_FILTER_ALPHA = 0.35;
    /**
     * If the turret cannot move near the target, stop driving it instead of
     * heating the motor indefinitely. A moved setpoint automatically retries.
     */
    public static final double NEAR_TARGET_STALL_WINDOW_TICKS = 8.0;
    public static final double NEAR_TARGET_STALL_MAX_VELOCITY_TPS = 3.0;
    public static final double NEAR_TARGET_STALL_TIMEOUT_MS = 500.0;
    public static final double NEAR_TARGET_STALL_RETRY_DELTA_TICKS = 3.0;

    /** Ready = vision error small for N frames AND turret physically settled. */
    public static final double AIM_TOLERANCE_DEG = 0.90;
    public static final int AIM_STABLE_FRAMES = 2;
    public static final double READY_POSITION_TOL_TICKS = 2.0;
    public static final double READY_MAX_VELOCITY_TPS = 60.0;

    /** Match the image correction to its own capture-time encoder sample. */
    public static final int TX_MEDIAN_WINDOW = 1;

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
    public static final double FIELD_TARGET_FILTER_ALPHA = 0.20;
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
    // Vision + odometry Kalman filter (decision 0004). SHADOW MODE: computed and logged only.
    /** Vision position error, 1 sigma, in. Lower = trust vision more. */
    public static double FUSE_VISION_SIGMA_IN = 3.0;
    /** Odometry drift per inch driven (in/in). Higher = trust odometry less. */
    public static double FUSE_ODO_DRIFT_PER_IN = 0.05;
    /** Odometry drift with time alone (in/s). */
    public static double FUSE_ODO_DRIFT_IN_PER_SEC = 0.2;
    /** Hold back a vision pose more than this many sigmas away. */
    public static double FUSE_GATE_SIGMA = 4.0;
    /** Re-seed after this many held-back poses in a row that agree. */
    public static int FUSE_RESEED_FRAMES = 10;
    /** Ignore vision while turning faster than this (deg/s). */
    public static double FUSE_MAX_TURN_RATE_DEG_PER_SEC = 150.0;
    /**
     * Apply the filter: turret code uses odometry + vision correction instead of raw odometry,
     * once the filter is trustworthy. Rollback: set false (FTC Dashboard works mid-run).
     * OFF since 2026-12-17: far-CELL tags (34-41, seen under the HIVE) disagree with the near
     * ones by ~28 in, and a wrong turret zero rotates every camera direction. Turn on only for
     * tests after those are fixed (docs/handoff/emil-vision-odom.md).
     */
    public static boolean VISION_POSE_FUSION_ENABLED = false; // false
    /** Trustworthy = seeded and uncertainty below this (in). Stays applied after that. */
    public static double FUSE_TRUST_SIGMA_IN = 4.0;
    /** Lead for the part of the target's motion caused by DRIVING (strafe/forward). 80 ms kept
     *  strafes centred (+/-0.3 deg); 20 ms lagged +/-2-3 deg (motion tests 194436 vs 195119). */
    public static double VELOCITY_PREDICTION_LOOKAHEAD_MS = 80.0;
    /** Lead for the part caused by the robot TURNING. 80 ms over-led (turn p50 2.4 deg);
     *  20 ms: p50 1.3, p90 2.7 (motion test 195119). */
    public static double VELOCITY_PREDICTION_TURN_LOOKAHEAD_MS = 20.0;
    /**
     * Shoot-on-the-move: the ball's flight time from shooter to hive. While DRIVING, the turret
     * aims ahead by (how fast the hive appears to slide sideways) x this time, because the ball
     * keeps the robot's sideways speed. 0 = off (aims straight at the hive). Tune live from FTC
     * Dashboard while strafing slowly and shooting: balls land on the side the robot is moving
     * towards -> raise it; on the other side -> lower it. Step 50 ms.
     */
    public static double SHOT_FLIGHT_TIME_MS = 400.0;
    /** Largest flight lead, in degrees (the turret's own lead stays capped separately). */
    public static double SHOT_LEAD_MAX_DEG = 30.0;
    public static double VELOCITY_PREDICTION_MAX_LEAD_DEG = 6.0;
    public static final double FUSION_RATE_FILTER_ALPHA = 0.65;
    /* Pinpoint sample guards and pose history length: see OdometryTracker. */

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

    public static boolean ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED = true;

    /** Odometry sign settings. */
    public static final double ODOMETRY_FORWARD_SIGN = 1.0;
    public static final double ODOMETRY_LEFT_SIGN = 1.0;
    public static final double ODOMETRY_HEADING_SIGN = 1.0;
    public static final double ODOMETRY_BEARING_SIGN = -1.0;
    // ========================= NORMAL CONSTANTS =========================

    public static final long MAX_RESULT_AGE_MS = 120;
    /**
     * Odometry may bridge a short dropped frame, but aim-ready requires a recent
     * direct target or learned-landmark correction. This does not gate the feeder.
     */
    public static double VISUAL_READY_MAX_AGE_MS = 250.0;
    /** Includes the roughly 204-inch diagonal of the 12-foot field, plus measurement margin. */
    public static final double MAX_DISTANCE_IN = 230.0;
    /** A persistent new target-tag range replaces a stale protected RPM range. */
    public static final int DISTANCE_RESEED_CONFIRM_FRAMES = 3;
    public static final double DISTANCE_RESEED_MATCH_IN = 10.0;
    public static double MAX_TARGET_RATE_DEG_PER_SEC = 450.0;
    /** Indicator light position for manual aim (~1700 us: blue); other colors are in TurretIndicator. */
    public static final double LED_MANUAL_POSITION = 0.611;

    private final Hardware robot;
    private final DcMotorEx turretMotor;
    private final ElapsedTime clock = new ElapsedTime();
    private final EncoderHistory encoderHistory;
    private final LimelightPipeline pipeline;
    private final TurretIndicator indicator;
    private final AimCalibration aimCalibration = new AimCalibration();
    private final OdometryTracker odometry;
    private final MotionDetector motion = new MotionDetector(this::event);
    private final DistanceFilter distance = new DistanceFilter(this::event);
    private final BankAim bankAim;
    private final ClusterAimCalculator aimCalculator;
    private final FieldTargetFusion fusion;
    private final LandmarkTracker landmarks;
    private final ClusterSelector selector = new ClusterSelector(this::onCellSwitch);
    private final TurretParts parts = new TurretParts();
    private final VisionTracker vision;
    private final TurretMotorControl motor;
    private final TrackingStateMachine tracking;
    private final AimReadiness readiness;
    private final TransitionEvents transitions;

    private boolean autoAimEnabled;

    // ---- diagnostics (read by logTo / events)
    private FlightRecorder rec;
    private int lastTicks;
    private long loopCount;
    private long rangeReferenceEpoch;
    private final OdometryShotRange shooterRange = new OdometryShotRange();
    private boolean odometryRangeEnabled;
    private double dbgDtMs;
    private double dbgOdoUs, dbgVisionUs, dbgControlUs, dbgUpdateUs;
    private boolean hardLimitFault;
    private double lastBatteryV = Double.NaN;
    private double lastCurrentA = Double.NaN;
    private double lastSlowSampleMs = -1000;
    private double lastBatterySampleMs = -1000;

    public turretSubsystem(Hardware robot) {
        this.robot = robot;
        turretMotor = robot.turret;
        // Never carry a stale command into this subsystem's initialization.
        turretMotor.setPower(0);
        clock.reset();
        encoderHistory = new EncoderHistory(robot::getTurretPositionTicks);
        pipeline = new LimelightPipeline(robot.limelight, this::event);
        indicator = new TurretIndicator(robot);
        odometry = new OdometryTracker(robot, clock, this::event);
        bankAim = new BankAim(clock, this::event);
        aimCalculator = new ClusterAimCalculator(bankAim);
        fusion = new FieldTargetFusion(odometry, motion, bankAim, aimCalibration, this::event);
        landmarks = new LandmarkTracker(aimCalculator, motion, fusion);
        parts.indicator = indicator;
        parts.limelight = robot.limelight;
        parts.pipeline = pipeline;
        parts.encoderHistory = encoderHistory;
        parts.selector = selector;
        parts.aimCalculator = aimCalculator;
        parts.distance = distance;
        parts.motion = motion;
        parts.odometry = odometry;
        parts.fusion = fusion;
        parts.landmarks = landmarks;
        parts.bankAim = bankAim;
        parts.aimCalibration = aimCalibration;
        vision = new VisionTracker(parts);
        parts.vision = vision;
        motor = new TurretMotorControl(turretMotor, vision, fusion, landmarks, odometry,
                aimCalibration, this::event);
        parts.motor = motor;
        tracking = new TrackingStateMachine(vision, selector, landmarks, fusion, odometry);
        readiness = new AimReadiness(vision, selector, landmarks, motor, motion, distance,
                this::event);
        transitions = new TransitionEvents(vision, fusion, motor, this::event);
        parts.tracking = tracking;
        parts.readiness = readiness;
        indicator.write(LED_MANUAL_POSITION);
    }

    public void refreshVisionPipeline() {
        pipeline.refresh();
    }

    public String getVisionPipelineStatus() {
        return pipeline.getStatus();
    }

    public void setAutoAimEnabled(boolean enabled) {
        if (autoAimEnabled == enabled) return;
        autoAimEnabled = enabled;
        readiness.onAutoAimChanged(enabled, clock.milliseconds());
        event("AUTOAIM " + (enabled ? "ON" : "OFF") + " ticks=" + lastTicks
                + " visible=" + vision.isTargetVisible() + " robotStopped=" + motion.isStopped());
        motor.resetAim();
        vision.resetStableFrames();
        readiness.clearReady();
        resetMeasurementHistory(true);
    }

    public void setManualPower(double power) {
        motor.setManualPower(power);
    }

    public void setAlliance(Alliance alliance) {
        if (!selector.setAlliance(alliance)) return;
        bankAim.reset();
        vision.clearTarget();
        motor.resetAim();
        fusion.invalidate();
        landmarks.clear();
        fusion.clearPending();
        resetMeasurementHistory(false);
    }

    /** Called by the selector the moment a switch to the other CELL is confirmed. */
    private void onCellSwitch(int previousClusterFirstId, int newClusterFirstId) {
        landmarks.clear();
        bankAim.reset();
        motor.forgetTarget();
        // Keep the previous field point until the fusion accepts a consistent
        // replacement. Clearing it here made the turret forget the hive during
        // the exact transition where memory matters most.
        fusion.clearPending();
        resetMeasurementHistory(true);
        event(String.format(java.util.Locale.US,
                "CELL_SWITCH old=%d new=%d memory=%s",
                previousClusterFirstId, newClusterFirstId,
                fusion.isValid() ? "PRESERVED" : "EMPTY"));
    }

    /**
     * Convenience entry point for adding the turret to another TeleOp. This
     * also updates Pinpoint odometry and Limelight tracking internally.
     */
    public void update(double dtSeconds, boolean autoAimEnabled, double manualPowerCommand) {
        setAutoAimEnabled(autoAimEnabled);
        setManualPower(manualPowerCommand);
        update(dtSeconds);
    }

    /**
     * Defines the current physical angle as the center of the software limits.
     * Call only when the turret is at its intended forward/center position.
     */
    public void zeroAtCurrentPosition() {
        motor.stopMotor();
        robot.setTurretCurrentPositionAsZero();
        // The saved hive is a field-space point, independent of encoder zero.
        // Reprocess vision immediately so no target from the old tick frame survives.
        hardLimitFault = false;
        motor.resetAfterZero();
        encoderHistory.clear();
        landmarks.clear();
        resetMeasurementHistory(true);
    }

    /** Call once per OpMode loop. */
    public void update(double dtSeconds) {
        long updateStartNs = System.nanoTime();
        loopCount++;
        dbgDtMs = dtSeconds * 1000.0;
        double dt = TurretMath.clamp(dtSeconds, 0.001, 0.100);
        double nowMs = clock.milliseconds();
        distance.updateShotFreeze(nowMs, robot.transfer.getPower() > 0.05);
        int currentTicks = robot.getTurretPositionTicks();
        lastTicks = currentTicks;
        hardLimitFault = SoftLimits.isHardLimitFault(currentTicks);
        motor.updateFilteredVelocity();

        long t0 = System.nanoTime();
        if (odometry.update(loopCount)) {
            rangeReferenceEpoch++;
            // A forced pose resync changes the coordinate frame underneath the
            // saved field point, so discard it instead of steering to stale coordinates.
            fusion.invalidate();
            landmarks.clear();
            event("ODO_RESYNC_FIELD_TARGET_CLEARED");
        }
        odometry.expireIfStale(nowMs);
        long t1 = System.nanoTime();
        if (motion.update(nowMs, odometry)) {
            readiness.onRobotStopped();
            event(String.format(java.util.Locale.US,
                    "ROBOT_STOPPED ticks=%d visible=%s ready=%s visErr=%+.2f",
                    lastTicks, vision.isTargetVisible(), readiness.isReady(), vision.getLastVisionErrorDeg()));
        }
        encoderHistory.save(nowMs, currentTicks);
        vision.update(nowMs, currentTicks);
        updatePoseFilter(nowMs);
        fusion.updatePrediction();
        tracking.update(nowMs, hardLimitFault, autoAimEnabled);
        long t2 = System.nanoTime();

        if (autoAimEnabled) {
            motor.applyAutomatic(nowMs, currentTicks, tracking.getState());
        } else {
            motor.applyManual(currentTicks);
        }
        readiness.update(nowMs, currentTicks, autoAimEnabled, tracking.getState());
        indicator.update(autoAimEnabled, readiness.isReady(), tracking.getState());
        transitions.update(currentTicks, tracking.getState(), tracking.getReason(), hardLimitFault);
        sampleCurrentAndBattery(nowMs);
        OdometryShotRange.Sample rangeSample = sampleShotRange();
        rangeSample.healthy &= Double.isFinite(dtSeconds) && dtSeconds > 0 && dtSeconds <= 0.150
                && lastBatteryV >= 10.5 && robot.odo != null
                && robot.odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        shooterRange.update(rangeSample, odometryRangeEnabled);
        long t3 = System.nanoTime();

        dbgOdoUs = (t1 - t0) / 1000.0;
        dbgVisionUs = (t2 - t1) / 1000.0;
        dbgControlUs = (t3 - t2) / 1000.0;
        dbgUpdateUs = (t3 - updateStartNs) / 1000.0;
    }

    /** Turret current every 100 ms and battery every 500 ms (slow hub reads). */
    private void sampleCurrentAndBattery(double nowMs) {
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
        return TurretConfigSnapshot.build();
    }

    /** Adds every turret diagnostic column to the current recorder row. */
    public void logTo(FlightRecorder r) {
        TurretTelemetry.logTo(r, this, parts);
        shooterRange.logTo(r, odometryRangeEnabled,
                distance.isInitialized() ? distance.getFilteredIn() : Double.NaN);
    }

    /** Kept for TurretSubsystemConstantsTest, which calls it by reflection. */
    private static double wrapDeg(double d) {
        return TurretMath.wrapDeg(d);
    }

    private void resetMeasurementHistory(boolean preserveFieldTarget) {
        rangeReferenceEpoch++;
        vision.resetMeasurements();
        distance.reset();
        if (!preserveFieldTarget) {
            fusion.invalidate();
        }
        tracking.clearOdometryTracking();
        aimCalculator.reset();
        readiness.reset();
    }

    public boolean hasTarget() { return vision.isTargetVisible(); }
    /** True once the selected target CELL tags have produced a trusted range. */
    public boolean hasDistance() { return distance.isInitialized(); }
    public boolean hasFieldTargetMemory() { return fusion.isValid(); }
    public boolean hasHardLimitFault() { return hardLimitFault; }
    public boolean isAimReady() { return readiness.isReady(); }
    public int getSelectedTagId() { return selector.getSelectedTagId(); }
    public Alliance getAlliance() { return selector.getAlliance(); }
    public int getSelectedClusterFirstId() { return selector.getSelectedFirstId(); }
    public double getSelectedClusterRollDeg() { return selector.getSelectedRollDeg(); }
    public double getCameraSideOfClusterIn() { return bankAim.getCameraSideOfClusterIn(); }
    public double getShooterSideOfClusterIn() { return bankAim.getShooterSideOfClusterIn(); }
    public double getBankAimOffsetIn() { return bankAim.getOffsetIn(); }
    public double getBankAimCorrectionDeg() { return bankAim.getCorrectionDeg(); }
    public String getBankAimSide() { return bankAim.getSide(); }
    public double getBankAimSwitchRemainingMs() { return bankAim.getSwitchRemainingMs(); }
    public double getIndicatorPosition() { return indicator.getPosition(); }
    public double getIndicatorPulseUs() { return indicator.getPulseUs(); }
    /** Applies a temporary test trim without changing the competition constant. */
    public void setRuntimeAimTrimDeg(double trimDeg) {
        aimCalibration.setRuntimeTrimDeg(trimDeg);
    }
    public double getRuntimeAimTrimDeg() { return aimCalibration.getRuntimeTrimDeg(); }
    public double getTotalAimOffsetDeg() { return aimCalibration.getTotalOffsetDeg(); }
    /** Re-seeds vision/fusion after a camera, tag, bank, or pivot geometry change. */
    public void refreshAimCalibration() {
        motor.resetAim();
        bankAim.reset();
        landmarks.clear();
        fusion.clearPending();
        resetMeasurementHistory(false);
    }
    public String getSelectedClusterName() { return selector.getSelectedName(); }
    public String getVisibleTagIds() { return vision.getVisibleTagIds(); }
    public int getVisibleTagCount() { return vision.getVisibleTagCount(); }
    public boolean isLandmarkTrackingActive() {
        return tracking.getState() == TrackingState.LANDMARK;
    }
    public int getLandmarkSourceClusterFirstId() { return landmarks.getSourceClusterFirstId(); }
    public int getLandmarkLinkCount() { return landmarks.getLinkCount(); }
    public double getPredictionLeadDeg() { return fusion.getPredictionLeadDeg(); }
    public double getTargetBearingRateDegPerSec() { return fusion.getRateDps(); }
    private final PoseFusionFilter poseFilter = new PoseFusionFilter();
    private final PoseFusionFilter.Params poseFilterParams = new PoseFusionFilter.Params();

    /** Shadow mode: the fused pose is logged; nothing steers from it yet. */
    private void updatePoseFilter(double nowMs) {
        PoseFusionFilter.Params p = poseFilterParams;
        p.visionSigmaIn = FUSE_VISION_SIGMA_IN;
        p.odoDriftPerIn = FUSE_ODO_DRIFT_PER_IN;
        p.odoDriftInPerSec = FUSE_ODO_DRIFT_IN_PER_SEC;
        p.gateSigma = FUSE_GATE_SIGMA;
        p.reseedFrames = FUSE_RESEED_FRAMES;
        p.maxTurnRateDegPerSec = FUSE_MAX_TURN_RATE_DEG_PER_SEC;
        if (!odometry.isPoseValid()) return;
        poseFilter.predict(odometry.getRawFieldXIn(), odometry.getRawFieldYIn(), nowMs, p);
        VisionPoseEstimator.Result vp = vision.getVisionPose();
        double[] vo = vision.getVisionPoseOdometry();
        if (vp.valid && vo != null) {
            int reseedsBefore = poseFilter.getReseeds();
            poseFilter.update(vp.xIn, vp.yIn, vo[0], vo[1], vp.spreadIn,
                    Math.toDegrees(odometry.getHeadingRateRadPerSec()), p);
            if (poseFilter.getReseeds() != reseedsBefore) {
                event(String.format(java.util.Locale.US, "POSE_FILTER_RESEED bias=(%.1f, %.1f)",
                        poseFilter.getBiasX(), poseFilter.getBiasY()));
            }
        }
        if (poseFilter.isSeeded()) vision.setReferenceBias(poseFilter.getBiasX(), poseFilter.getBiasY());
        applyPoseCorrection();
    }

    private boolean fusionTrusted;

    /** Replace odometry with the filter result for all turret code (raw stays for the filter). */
    private void applyPoseCorrection() {
        if (!fusionTrusted && poseFilter.isSeeded() && poseFilter.getSigmaIn() <= FUSE_TRUST_SIGMA_IN) {
            fusionTrusted = true;
            event(String.format(java.util.Locale.US, "POSE_FUSION_TRUSTED bias=(%.1f, %.1f) sigma=%.1f",
                    poseFilter.getBiasX(), poseFilter.getBiasY(), poseFilter.getSigmaIn()));
        }
        boolean apply = VISION_POSE_FUSION_ENABLED && fusionTrusted;
        double newX = apply ? poseFilter.getBiasX() : 0;
        double newY = apply ? poseFilter.getBiasY() : 0;
        double dx = newX - odometry.getCorrectionXIn();
        double dy = newY - odometry.getCorrectionYIn();
        if (dx == 0 && dy == 0) return;
        odometry.setCorrection(newX, newY);
        fusion.shiftBy(dx, dy);   // keep the saved hive point relative to the robot: no aim jump
    }

    public boolean isPoseFusionApplied() {
        return odometry.getCorrectionXIn() != 0 || odometry.getCorrectionYIn() != 0;
    }

    /** Raw Pinpoint {x in, y in, heading rad}, never corrected. */
    public double[] getRawOdometryPose() {
        return new double[] {odometry.getRawFieldXIn(), odometry.getRawFieldYIn(),
                odometry.getFieldHeadingRad()};
    }

    public PoseFusionFilter getPoseFilter() { return poseFilter; }

    /** Corrected odometry {x in, y in, heading rad}, Pedro frame (= fused when applied). */
    public double[] getOdometryPose() { return odometry.currentPose(); }
    /** Vision robot pose from this loop's frame (logging/display only, decision 0004). */
    public VisionPoseEstimator.Result getVisionPose() { return vision.getVisionPose(); }
    public double getFieldTargetXIn() { return fusion.isValid() ? fusion.getX() : Double.NaN; }
    public double getFieldTargetYIn() { return fusion.isValid() ? fusion.getY() : Double.NaN; }
    public boolean isTargetClamped() { return motor.isTargetClamped(); }
    public boolean isTargetWrapped() { return motor.isTargetWrapped(); }
    public double getRequestedTargetTicks() { return motor.getRequestedTargetTicks(); }
    public boolean isClusterGeometryValid() { return aimCalculator.isGeometryValid(); }
    public double getFilteredTxDeg() { return vision.getFilteredTxDeg(); }
    public double getDistanceIn() { return distance.getFilteredIn(); }
    public double getRawDistanceIn() { return distance.getRawIn(); }
    public boolean isDistanceFrozenAfterShot() { return distance.isFrozenAfterShot(); }
    public double getRangeDisagreementIn() {
        return distance.isInitialized() && Double.isFinite(fusion.getDistanceIn())
                ? distance.getFilteredIn() - fusion.getDistanceIn() : Double.NaN;
    }
    public boolean hasFusedDistance() {
        return ODOMETRY_FUSION_ENABLED && fusion.isValid()
                && odometry.isPoseValid()
                && Double.isFinite(fusion.getDistanceIn())
                && fusion.getDistanceIn() > 0 && fusion.getDistanceIn() <= MAX_DISTANCE_IN;
    }
    public double getFusedDistanceIn() { return fusion.getDistanceIn(); }
    /**
     * Default RPM range comes only from selected CELL tags and holds through target loss.
     * Explicit per-instance trials can propagate that CELL's independent anchor with
     * odometry; those callers must enforce isShotRangeFeedAllowed before forward feeding.
     * Helper/landmark tags never seed this RPM range.
     */
    public double getShooterDistanceIn() {
        return odometryRangeEnabled ? shooterRange.getSelectedIn() : distance.getFilteredIn();
    }
    public OdometryShotRange getShotRangeTrial() { return shooterRange; }
    public boolean isShotRangeFeedAllowed() { return !odometryRangeEnabled || shooterRange.isFeedAllowed(); }
    public void setOdometryRangeEnabled(boolean enabled) {
        if (enabled == odometryRangeEnabled) return;
        odometryRangeEnabled = enabled;
        event("SHOT_RANGE_MODE enabled=" + enabled + " caller_must_enforce_feed_guard=true");
    }
    public OdometryShotRange.Sample sampleShotRange() {
        OdometryShotRange.Sample sample = new OdometryShotRange.Sample();
        sample.nowMs = clock.milliseconds();
        sample.referenceEpoch = rangeReferenceEpoch;
        sample.calibrationSignature = java.util.Arrays.hashCode(new double[]{
                CAMERA_HEIGHT_IN, CAMERA_UP_ANGLE_DEG, CAMERA_UPSIDE_DOWN ? 1 : 0,
                CAMERA_LEFT_OF_SHOOTER_IN, DEFAULT_TAG_HEIGHT_IN, CLUSTER_AIM_POINT_ABOVE_TAGS_IN,
                CLUSTER_AIM_POINT_FORWARD_OF_TAGS_IN, TICKS_PER_DEGREE, AIM_DIRECTION_SIGN,
                ODOMETRY_BEARING_SIGN, ODOMETRY_FORWARD_SIGN, ODOMETRY_LEFT_SIGN, ODOMETRY_HEADING_SIGN,
                OdometryConfig.TURRET_PIVOT_FORWARD_IN, OdometryConfig.TURRET_PIVOT_LEFT_IN});
        sample.cluster = selector.getSelectedFirstId();
        sample.rawPose = getRawOdometryPose();
        sample.healthy = odometry.isPoseValid() && odometry.isRateValid()
                && !VISION_POSE_FUSION_ENABLED && !isPoseFusionApplied() && !hardLimitFault;
        sample.odometryAgeMs = getOdometryAgeMs();
        sample.frozen = distance.isFrozenAfterShot();
        sample.baselineIn = distance.isInitialized() ? distance.getFilteredIn() : Double.NaN;
        sample.observation = vision.getShotRangeObservation();
        return sample;
    }
    public double getRobotForwardVelocityInPerSec() { return odometry.getForwardVelocityInPerSec(); }
    public double getRobotLeftVelocityInPerSec() { return odometry.getLeftVelocityInPerSec(); }
    public double getRobotHeadingRateDegPerSec() {
        return Math.toDegrees(odometry.getHeadingRateRadPerSec());
    }
    public boolean isOdometryRateValid() { return odometry.isRateValid(); }
    public boolean isOdometryPoseValid() { return odometry.isPoseValid(); }
    public boolean isOdometryTrackingActive() { return tracking.isOdometryTrackingActive(); }
    public TrackingState getTrackingState() { return tracking.getState(); }
    public String getTrackingStateReason() { return tracking.getReason(); }
    public double getOdometryTrackedBearingDeg() { return fusion.getBearingDeg(); }
    public double getOdometryTrackedDistanceIn() { return fusion.getDistanceIn(); }
    public double getTargetAgeMs() {
        return vision.getLastTargetSeenMs() < 0
                ? Double.POSITIVE_INFINITY : clock.milliseconds() - vision.getLastTargetSeenMs();
    }
    public double getVisualCorrectionAgeMs() {
        double lastVisualCorrectionMs = Math.max(vision.getLastTargetSeenMs(), landmarks.getLastAssistMs());
        return lastVisualCorrectionMs < 0
                ? Double.POSITIVE_INFINITY : clock.milliseconds() - lastVisualCorrectionMs;
    }
    public double getLastVisionErrorDeg() { return vision.getLastVisionErrorDeg(); }
    public double getLastLatencyMs() { return vision.getLastLatencyMs(); }
    public int getCurrentTicks() { return lastTicks; }
    public int getRawEncoderTicks() { return robot.getTurretRawEncoderTicks(); }
    public int getEncoderZeroTicks() { return robot.getTurretEncoderZeroTicks(); }
    public double getTargetTicks() { return motor.getControlTargetTicks(); }
    public double getPositionErrorTicks() {
        return motor.getControlTargetTicks() - lastTicks;
    }
    /** Speed the turret SHOULD be moving at to keep tracking (ticks/s). */
    public double getTargetVelocityTicksPerSecond() {
        return motor.getTargetVelocityTicksPerSecond();
    }
    public double getFilteredMotorVelocityTicksPerSecond() {
        return motor.getFilteredVelocityTps();
    }
    public double getReadyAfterStopMs() { return readiness.getReadyAfterStopMs(); }
    public double getReadyAfterEnableMs() { return readiness.getReadyAfterEnableMs(); }
    public double getUpdateMicros() { return dbgUpdateUs; }
    public double getOdometryMicros() { return dbgOdoUs; }
    public double getVisionMicros() { return dbgVisionUs; }
    public double getControlMicros() { return dbgControlUs; }
    public long getLoopCount() { return loopCount; }
    public double getLoopDtMs() { return dbgDtMs; }
    public boolean isAutoAimEnabled() { return autoAimEnabled; }
    public double getTurretCurrentAmps() { return lastCurrentA; }
    public boolean isIndicatorEnabled() { return robot.isShooterIndicatorEnabled(); }
    public double getOdometryAgeMs() { return clock.milliseconds() - odometry.getLastReadMs(); }
    public double getRobotSpeedInPerSec() { return motion.getSpeedInPerSec(); }
    public boolean isRobotStopped() { return motion.isStopped(); }
    public double getAppliedPower() { return motor.getAppliedPower(); }
    public double getBatteryVolts() { return lastBatteryV; }

    public void stop() {
        motor.stopMotor();
        motor.clearHolds();
        indicator.write(LED_MANUAL_POSITION);
        pipeline.stop();
    }

}
