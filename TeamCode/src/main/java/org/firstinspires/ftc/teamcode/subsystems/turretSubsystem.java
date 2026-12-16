package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.hardware.OdometryConfig;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.Locale;

/**
 * Turret auto-aim: visionSubsystem finds our alliance's upward CELL; this class turns
 * that into a turret setpoint (with capture-time latency compensation) and, when the
 * tags drop out, tracks a remembered field point with Pinpoint odometry.
 *
 * Simplified in clean-v34 from clean-v33 (75accbe). Removed because they were
 * either configured to do nothing or not worth their complexity: bank aim,
 * camera-to-shooter parallax (0 in), 1-sample tx median, upside-down camera,
 * landmark assist, the 80 ms turret-lag lookahead, the separate RPM-range
 * outlier/reseed/shot-freeze pipeline. Restore from 75accbe if needed.
 */
@Config
public class turretSubsystem {

    /** Shown in telemetry and every log config so a run can be matched to its code. */
    public static final String TUNE_VERSION = "clean-v35-cell-face-fudge";

    public enum Alliance { RED, BLUE }

    /** The one source currently commanding the turret. */
    public enum TrackingState { MANUAL, VISION, ODOMETRY, HOLD, FAULT }

    // ========================= CALIBRATION =========================

    /**
     * Launch-angle compensation: extra degrees of aim per degree the shot comes in off the
     * CELL's face (0 = square in front of the CELL, grows toward the corners), mirrored
     * left/right. It depends only on where the robot stands relative to the CELL, never on
     * which way the chassis or turret points. Negative pulls the aim back toward the face's
     * centre line. Raise if corner shots land inside, lower if outside; 0 = off. Step 0.005.
     * Values tuned before clean-v35 used the robot-relative bearing and need retuning.
     */
    public static double LAUNCH_ANGLE_FUDGE_FACTOR = -0.150;
    /** Constant trim, deg; positive moves the aim toward increasing turret ticks. */
    public static double AIM_OFFSET_DEG = 0.0;

    public static final double TICKS_PER_DEGREE = 1.77;
    /** ManualTeleop reads this; flip if power and encoder directions disagree. */
    public static final double MOTOR_DIRECTION_SIGN = 1.0;
    public static final int MIN_TURRET_TICKS = -115;
    public static final int MAX_TURRET_TICKS = 600;
    /** Past a soft limit by this much = encoder zero is wrong; auto is blocked until re-zeroed. */
    public static final int HARD_LIMIT_OVERRUN_TICKS = 25;
    public static final double MAX_TURRET_POWER = 0.90;
    private static final double TICKS_PER_REVOLUTION = 360.0 * TICKS_PER_DEGREE;

    // ========================= MOTOR CONTROL =========================

    public static double POSITION_KP = 0.032;
    /** Damps toward the target's velocity, which doubles as tracking feedforward. */
    public static double VELOCITY_KD = 0.0030;
    /** Breakaway power for the belt drive. */
    public static double STATIC_FRICTION_POWER = 0.025;
    private static final double POSITION_TOLERANCE_TICKS = 2.0;
    private static final double MOTOR_VELOCITY_FILTER_ALPHA = 0.35;
    /** Stall guard: stop pushing if the turret can't close a small error (overheated once, 7bb0d68). */
    private static final double NEAR_TARGET_STALL_WINDOW_TICKS = 8.0;
    private static final double NEAR_TARGET_STALL_MAX_VELOCITY_TPS = 3.0;
    private static final double NEAR_TARGET_STALL_TIMEOUT_MS = 500.0;
    private static final double NEAR_TARGET_STALL_RETRY_DELTA_TICKS = 3.0;

    // ========================= READINESS =========================

    public static final double AIM_TOLERANCE_DEG = 0.90;
    public static final int AIM_STABLE_FRAMES = 2;
    public static final double READY_POSITION_TOL_TICKS = 2.0;
    public static final double READY_MAX_VELOCITY_TPS = 60.0;
    /** Odometry may keep aiming longer, but "ready" needs a stable camera lock this recent. */
    public static double VISUAL_READY_MAX_AGE_MS = 250.0;

    // ========================= LATENCY COMPENSATION =========================

    private static final double ENCODER_HISTORY_MS = 400.0;

    // ========================= ODOMETRY FALLBACK =========================

    /** Remember the hive as a field point and aim at it with odometry when tags drop out. */
    public static boolean ODOMETRY_FUSION_ENABLED = true;
    private static final double FIELD_TARGET_FILTER_ALPHA = 0.20;
    /** The per-frame face angle is noisy (tag depth error); the CELL doesn't move. */
    private static final double CELL_FACE_FILTER_ALPHA = 0.15;
    /** A field-point jump this big must repeat before it replaces the memory. */
    private static final double FUSION_REJECT_IN = 10.0;
    private static final int FUSION_RESEED_CONFIRM_FRAMES = 3;
    public static double MAX_TARGET_RATE_DEG_PER_SEC = 450.0;
    private static final double TARGET_RATE_FILTER_ALPHA = 0.65;
    private static final double POSE_HISTORY_MS = 600.0;
    /** Pinpoint I2C reads cost ~5 ms; every other loop is fresh enough. */
    private static final int ODOMETRY_READ_EVERY_N_LOOPS = 2;
    /** Pose guards: the X pod has reported FAULT_X_POD_NOT_DETECTED and 5-10 in jumps. */
    private static final double ODO_MAX_SPEED_IN_PER_S = 80.0;
    private static final double ODO_JUMP_SLACK_IN = 1.5;
    private static final double ODO_MAX_HEADING_DEG_PER_S = 720.0;
    private static final double ODO_HEADING_JUMP_SLACK_DEG = 5.0;
    private static final int ODO_RESYNC_AFTER_JUMPS = 3;
    private static final double ODO_STALE_MS = 300.0;
    /** Below both = robot still: a brief vision dropout holds instead of switching to odometry. */
    public static final double STOPPED_SPEED_IN_PER_S = 2.0;
    public static final double STOPPED_HEADING_DEG_PER_S = 5.0;

    // ========================= LED =========================
    // goBILDA RGB indicator positions on Hardware's 600-2400 us range.
    public static final double LED_MANUAL_POSITION = 0.611;       // blue: manual aim
    private static final double LED_ALIGNING_POSITION = 0.300;    // red: not settled
    private static final double LED_ODOMETRY_POSITION = 0.389;    // yellow: settled on odometry memory
    private static final double LED_VISION_LOCK_POSITION = 0.500; // green: settled on live tags
    private static final double LED_MIN_POSITION_CHANGE = 0.004;

    // ========================= STATE =========================

    private final Hardware robot;
    private final DcMotorEx turretMotor;
    private final TurretPositionController positionController = new TurretPositionController();
    private final ElapsedTime clock = new ElapsedTime();
    private final Deque<double[]> encoderHistory = new ArrayDeque<>();
    private final Deque<double[]> poseHistory = new ArrayDeque<>();
    private final visionSubsystem vision;
    private FlightRecorder rec;

    private boolean autoAimEnabled;
    private double manualPower;
    private double runtimeAimTrimDeg;
    private TrackingState trackingState = TrackingState.MANUAL;
    private String trackingStateReason = "manual control";

    // vision solution in turret terms
    private double ticksAtCapture;
    private double robotTurnSinceCaptureDeg;
    private double lastRobotBearingDeg = Double.NaN;
    private double visionTargetTicks = Double.NaN;
    private double lastVisionErrorDeg;
    private int stableAimFrames;
    private double lastStableVisionMs = -1;

    // odometry
    private boolean odometryEverRead;
    private boolean odometryPoseValid;
    private boolean odometryRateValid;
    private double robotXIn, robotYIn, robotHeadingRad;
    private double robotForwardInPerSec, robotLeftInPerSec, robotHeadingRateRadPerSec;
    private double lastGoodOdoMs = -1;
    private double lastOdoReadMs = -1;
    private double odoReadUs;
    private int odoStatusOrdinal = 1;
    private long odoStatusRejects, odoJumpRejects, poseHistoryMisses;
    private int odoConsecutiveJumps;

    // field target memory
    private boolean fieldTargetValid;
    private double fieldTargetXIn, fieldTargetYIn;
    private int fusFrames, fusPendingFrames;
    private long fusReseeds;
    private double fusResidDeg = Double.NaN, fusResidIn = Double.NaN;
    private double fusBearingDeg = Double.NaN, fusDistanceIn = Double.NaN;
    private double fusTargetTicks = Double.NaN;
    private double fusRateDps;

    // CELL face direction, for the launch-angle compensation
    private boolean cellNormalValid;
    /** Field heading (CCW, rad) pointing from the shooting side into the CELL's face. */
    private double cellNormalFieldRad;
    /** Vision-only fallback when odometry is unavailable: filtered angle off the face, deg. */
    private double filteredFaceAngleDeg = Double.NaN;
    private double lastFaceAngleDeg = Double.NaN;
    private String lastFaceAngleSource = "none";

    // motor control
    private int lastTicks;
    private double rawMotorVelocityTps;
    private double filteredMotorVelocityTps;
    private boolean motorVelocityInitialized;
    private boolean targetTicksInitialized;
    private double targetTicks;
    private double requestedTargetTicks;
    private double controlTargetTicks;
    private double targetVelocityTps;
    private boolean targetClamped;
    private boolean targetWrapped;
    private double blindSectorHoldTicks = Double.NaN;
    private boolean hardLimitFault;
    private double appliedPower;
    private double lastWrittenPower = Double.NaN;
    private double dbgP, dbgD, dbgStiction, dbgDesiredPower;
    private boolean dbgSaturated;
    private double nearTargetStallSinceMs = -1;
    private double nearTargetStallSetpointTicks = Double.NaN;
    private boolean nearTargetStallHolding;
    private boolean aimReady;
    private double indicatorPosition = Double.NaN;

    // diagnostics
    private long loopCount;
    private double dbgDtMs, dbgOdoUs, dbgVisionUs, dbgControlUs, dbgUpdateUs;
    private double lastCurrentA = Double.NaN, lastBatteryV = Double.NaN;
    private double lastSlowSampleMs = -1000, lastBatterySampleMs = -1000;
    private TrackingState lastStateForEvents = TrackingState.MANUAL;
    private boolean lastVisibleForEvents, lastClampedForEvents, lastAtLimitForEvents;
    private boolean lastHardLimitForEvents;

    public turretSubsystem(Hardware robot) {
        this.robot = robot;
        turretMotor = robot.turret;
        turretMotor.setPower(0);
        clock.reset();
        vision = new visionSubsystem(robot);
        writeIndicatorPosition(LED_MANUAL_POSITION);
    }

    // ========================= COMMANDS =========================

    public void setAutoAimEnabled(boolean enabled) {
        if (autoAimEnabled == enabled) return;
        autoAimEnabled = enabled;
        event("AUTOAIM " + (enabled ? "ON" : "OFF") + " ticks=" + lastTicks
                + " visible=" + vision.hasTarget());
        targetTicksInitialized = false;
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        stableAimFrames = 0;
        aimReady = false;
    }

    public void setManualPower(double power) {
        manualPower = clamp(power, -MAX_TURRET_POWER, MAX_TURRET_POWER);
    }

    public void setAlliance(Alliance alliance) {
        if (alliance == null || vision.getAlliance() == alliance) return;
        vision.setAlliance(alliance);
        fieldTargetValid = false;
        resetCellFace();
        resetTargetMeasurements();
    }

    /** Convenience entry point: set mode and manual power, then update. */
    public void update(double dtSeconds, boolean autoAimEnabled, double manualPower) {
        setAutoAimEnabled(autoAimEnabled);
        setManualPower(manualPower);
        update(dtSeconds);
    }

    /** Defines the current physical angle as zero. Only call while mechanically centered. */
    public void zeroAtCurrentPosition() {
        turretMotor.setPower(0);
        lastWrittenPower = 0;
        robot.setTurretCurrentPositionAsZero();
        hardLimitFault = false;
        targetTicks = controlTargetTicks = targetVelocityTps = 0;
        targetTicksInitialized = false;
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        appliedPower = manualPower = 0;
        encoderHistory.clear();
        motorVelocityInitialized = false;
        // The field point is independent of encoder zero; only the image solution is stale.
        resetTargetMeasurements();
    }

    /** Test-only trim on top of AIM_OFFSET_DEG; a new OpMode starts at zero. */
    public void setRuntimeAimTrimDeg(double trimDeg) {
        runtimeAimTrimDeg = Double.isFinite(trimDeg) ? clamp(trimDeg, -15.0, 15.0) : 0.0;
    }

    /** Re-seed measurements after a camera geometry change in the test OpMode. */
    public void refreshAimCalibration() {
        targetTicksInitialized = false;
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        fieldTargetValid = false;
        resetCellFace();
        resetTargetMeasurements();
    }

    public void stop() {
        turretMotor.setPower(0);
        lastWrittenPower = 0;
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        writeIndicatorPosition(LED_MANUAL_POSITION);
        vision.stop();
    }

    // ========================= LOOP =========================

    /** Call once per OpMode loop. */
    public void update(double dtSeconds) {
        long startNs = System.nanoTime();
        loopCount++;
        dbgDtMs = dtSeconds * 1000.0;
        double nowMs = clock.milliseconds();
        int ticks = robot.getTurretPositionTicks();
        lastTicks = ticks;
        hardLimitFault = ticks < MIN_TURRET_TICKS - HARD_LIMIT_OVERRUN_TICKS
                || ticks > MAX_TURRET_TICKS + HARD_LIMIT_OVERRUN_TICKS;
        rawMotorVelocityTps = turretMotor.getVelocity();
        filteredMotorVelocityTps = motorVelocityInitialized
                ? filteredMotorVelocityTps + MOTOR_VELOCITY_FILTER_ALPHA
                * (rawMotorVelocityTps - filteredMotorVelocityTps)
                : rawMotorVelocityTps;
        motorVelocityInitialized = true;

        long t0 = System.nanoTime();
        updateOdometry(nowMs);
        long t1 = System.nanoTime();
        saveEncoderSample(nowMs, ticks);
        vision.update(nowMs, isRobotMoving());
        updateVisionSetpoint(nowMs, ticks);
        updateFieldTargetBearing();
        updateTrackingState(nowMs);
        long t2 = System.nanoTime();

        if (autoAimEnabled) {
            applyAutomaticControl(nowMs, ticks);
        } else {
            applyManualControl(ticks);
        }
        updateReadyState(nowMs, ticks);
        updateIndicator();
        emitTransitionEvents(nowMs, ticks);
        long t3 = System.nanoTime();

        dbgOdoUs = (t1 - t0) / 1000.0;
        dbgVisionUs = (t2 - t1) / 1000.0;
        dbgControlUs = (t3 - t2) / 1000.0;
        dbgUpdateUs = (t3 - startNs) / 1000.0;
    }

    private void updateTrackingState(double nowMs) {
        if (hardLimitFault) {
            setState(TrackingState.FAULT, "encoder outside hard limit");
        } else if (!autoAimEnabled) {
            setState(TrackingState.MANUAL, "driver control");
        } else if (vision.hasTarget()) {
            setState(TrackingState.VISION, "fresh target AprilTags");
        } else if (vision.isConfirmingClusterSwitch()) {
            setState(TrackingState.HOLD, "confirming upward CELL switch");
        } else if (vision.isBriefDropout(nowMs) && !isRobotMoving()) {
            // One missed frame must not flip the command between vision and odometry.
            setState(TrackingState.HOLD, "brief vision dropout");
        } else if (Double.isFinite(fusTargetTicks)) {
            setState(TrackingState.ODOMETRY, "tracking saved hive with odometry");
        } else {
            setState(TrackingState.HOLD, !ODOMETRY_FUSION_ENABLED ? "odometry fallback disabled"
                    : !fieldTargetValid ? "no saved hive" : "odometry unavailable");
        }
    }

    private void setState(TrackingState state, String reason) {
        trackingState = state;
        trackingStateReason = reason;
    }

    // ========================= VISION SETPOINT =========================

    public void refreshVisionPipeline() { vision.refreshVisionPipeline(); }
    public String getVisionPipelineStatus() { return vision.getVisionPipelineStatus(); }

    /**
     * Turns a new vision solution into a turret setpoint. Aims from the encoder and
     * robot heading at the moment the frame was captured, so a moving turret or
     * chassis does not over-correct from a stale image.
     */
    private void updateVisionSetpoint(double nowMs, int ticks) {
        if (vision.didSwitchCluster()) {
            event("CELL_SWITCH_FIELD_MEMORY " + (fieldTargetValid ? "PRESERVED" : "EMPTY"));
            resetCellFace();
            targetTicksInitialized = false;
            resetTurretMeasurements();
        }
        if (!vision.hasTarget()) {
            stableAimFrames = 0;
            return;
        }
        if (!vision.isNewTargetFrame()) return;   // same frame: keep its solution

        double captureMs = nowMs - vision.getLatencyMs();
        ticksAtCapture = encoderTicksAt(captureMs);
        double bearingAtCaptureDeg = vision.getCenterTxDeg() + ticksAtCapture / TICKS_PER_DEGREE;
        double[] capturePose = poseAt(captureMs);
        if (capturePose == null) poseHistoryMisses++;
        // Bearings are positive to the right, so a CCW chassis turn adds to them.
        robotTurnSinceCaptureDeg = odometryPoseValid && capturePose != null
                ? Math.toDegrees(wrapRad(robotHeadingRad - capturePose[2])) : 0;
        lastRobotBearingDeg = bearingAtCaptureDeg;
        updateCellFace(bearingAtCaptureDeg, capturePose);

        double aimBearingNowDeg = calibratedAimBearingDeg(bearingAtCaptureDeg + robotTurnSinceCaptureDeg);
        lastVisionErrorDeg = wrapDeg(aimBearingNowDeg - ticks / TICKS_PER_DEGREE);
        visionTargetTicks = ticks + lastVisionErrorDeg * TICKS_PER_DEGREE;
        stableAimFrames = Math.abs(lastVisionErrorDeg) <= AIM_TOLERANCE_DEG ? stableAimFrames + 1 : 0;

        // Remember the physical hive (uncalibrated bearing, this frame's range).
        double rangeIn = vision.getRawDistanceIn();
        if (ODOMETRY_FUSION_ENABLED && odometryPoseValid && capturePose != null
                && Double.isFinite(rangeIn)) {
            updateFieldTarget(fieldPointFromBearing(capturePose, bearingAtCaptureDeg, rangeIn));
        }
    }

    /** Clears the image solution in both vision and turret; the field memory is kept. */
    private void resetTargetMeasurements() {
        vision.resetMeasurements();
        resetTurretMeasurements();
    }

    private void resetTurretMeasurements() {
        visionTargetTicks = Double.NaN;
        lastRobotBearingDeg = Double.NaN;
        stableAimFrames = 0;
        lastStableVisionMs = -1;
        fusPendingFrames = 0;
        aimReady = false;
    }

    /** Launch-angle compensation (from the angle off the CELL's face) plus the constant trim. */
    private double calibratedAimBearingDeg(double rawBearingDeg) {
        double faceAngleDeg = cellFaceAngleDeg(rawBearingDeg);
        double correction = Double.isFinite(faceAngleDeg) ? LAUNCH_ANGLE_FUDGE_FACTOR * faceAngleDeg : 0.0;
        return rawBearingDeg + correction + getTotalAimOffsetDeg();
    }

    /**
     * Angle the shot line makes with the CELL face's normal, deg: 0 square in front,
     * positive when the CELL is to the shooter's right of its normal (same sign as a
     * bearing would be with the robot square to the face). Uses the remembered field
     * direction of the face when odometry is good, so it tracks the robot as it drives
     * with or without tags; else the last filtered vision value; NaN if never measured.
     */
    private double cellFaceAngleDeg(double rawBearingDeg) {
        double angle;
        if (cellNormalValid && odometryPoseValid) {
            // Bearing (positive right) of the face normal as seen from the robot right now.
            double normalBearingDeg = Math.toDegrees(wrapRad(robotHeadingRad - cellNormalFieldRad));
            angle = wrapDeg(rawBearingDeg - normalBearingDeg);
            lastFaceAngleSource = "odometry";
        } else if (Double.isFinite(filteredFaceAngleDeg)) {
            angle = filteredFaceAngleDeg;
            lastFaceAngleSource = "vision";
        } else {
            lastFaceAngleSource = "none";
            lastFaceAngleDeg = Double.NaN;
            return Double.NaN;
        }
        lastFaceAngleDeg = clamp(angle, -90.0, 90.0);
        return lastFaceAngleDeg;
    }

    /** Folds a new vision frame's face measurement into the filtered face direction. */
    private void updateCellFace(double bearingAtCaptureDeg, double[] capturePose) {
        double faceYawDeg = vision.getFaceYawDeg();
        if (!Double.isFinite(faceYawDeg)) return;
        // Camera rides the turret, so tx + face yaw is the angle off the face, no encoder involved.
        double measuredDeg = vision.getCenterTxDeg() + faceYawDeg;
        filteredFaceAngleDeg = Double.isFinite(filteredFaceAngleDeg)
                ? filteredFaceAngleDeg + CELL_FACE_FILTER_ALPHA * (measuredDeg - filteredFaceAngleDeg)
                : measuredDeg;
        if (!odometryPoseValid || capturePose == null) return;
        double normalRad = capturePose[2] - Math.toRadians(bearingAtCaptureDeg - measuredDeg);
        if (!cellNormalValid) {
            cellNormalFieldRad = wrapRad(normalRad);
            cellNormalValid = true;
            event(String.format(Locale.US, "CELL_FACE_SEED normal=%.1fdeg angleOff=%+.1fdeg",
                    Math.toDegrees(cellNormalFieldRad), measuredDeg));
        } else {
            cellNormalFieldRad = wrapRad(cellNormalFieldRad
                    + CELL_FACE_FILTER_ALPHA * wrapRad(normalRad - cellNormalFieldRad));
        }
    }

    private void resetCellFace() {
        cellNormalValid = false;
        filteredFaceAngleDeg = Double.NaN;
    }

    // ========================= ODOMETRY =========================

    private void updateOdometry(double nowMs) {
        if (robot.odo != null && (!odometryEverRead || loopCount % ODOMETRY_READ_EVERY_N_LOOPS == 0)) {
            readOdometry(nowMs);
        }
        if (lastGoodOdoMs < 0 || nowMs - lastGoodOdoMs > ODO_STALE_MS) {
            odometryPoseValid = false;
            odometryRateValid = false;
        }
    }

    private void readOdometry(double nowMs) {
        odometryEverRead = true;
        long readStartNs = System.nanoTime();
        robot.odo.update();
        odoReadUs = (System.nanoTime() - readStartNs) / 1000.0;
        lastOdoReadMs = nowMs;

        GoBildaPinpointDriver.DeviceStatus status = robot.odo.getDeviceStatus();
        if (status.ordinal() != odoStatusOrdinal) {
            odoStatusOrdinal = status.ordinal();
            event("ODO_STATUS " + status);
        }
        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
            odoStatusRejects++;
            return;   // keep the last good pose; staleness is checked every loop
        }
        double x = robot.odo.getPosX(DistanceUnit.INCH);
        double y = robot.odo.getPosY(DistanceUnit.INCH);
        double heading = robot.odo.getHeading(AngleUnit.RADIANS);
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) return;

        if (lastGoodOdoMs >= 0) {
            double gapS = Math.max((nowMs - lastGoodOdoMs) / 1000.0, 0.001);
            double jumpIn = Math.hypot(x - robotXIn, y - robotYIn);
            double headingJumpDeg = Math.abs(Math.toDegrees(wrapRad(heading - robotHeadingRad)));
            double allowedIn = ODO_JUMP_SLACK_IN + ODO_MAX_SPEED_IN_PER_S * gapS;
            double allowedDeg = ODO_HEADING_JUMP_SLACK_DEG + ODO_MAX_HEADING_DEG_PER_S * gapS;
            if ((jumpIn > allowedIn || headingJumpDeg > allowedDeg)
                    && odoConsecutiveJumps < ODO_RESYNC_AFTER_JUMPS) {
                odoConsecutiveJumps++;
                odoJumpRejects++;
                if (odoJumpRejects <= 25) {
                    event(String.format(Locale.US,
                            "ODO_JUMP_REJECTED pos=%.1f/%.1fin heading=%.1f/%.1fdeg gap=%.0fms",
                            jumpIn, allowedIn, headingJumpDeg, allowedDeg, gapS * 1000));
                }
                return;
            }
        }
        if (odoConsecutiveJumps >= ODO_RESYNC_AFTER_JUMPS) {
            // The pose frame moved under the saved hive; don't steer to stale coordinates.
            fieldTargetValid = false;
            resetCellFace();
            event("ODO_RESYNC_FIELD_TARGET_CLEARED");
        }
        odoConsecutiveJumps = 0;
        robotXIn = x;
        robotYIn = y;
        robotHeadingRad = heading;
        lastGoodOdoMs = nowMs;
        odometryPoseValid = true;
        double sampleMs = nowMs + odoReadUs / 2000.0;
        poseHistory.addLast(new double[]{sampleMs, x, y, heading});
        while (!poseHistory.isEmpty() && sampleMs - poseHistory.peekFirst()[0] > POSE_HISTORY_MS) {
            poseHistory.removeFirst();
        }

        // Pinpoint velocities are robot-relative: X forward, Y left.
        double forward = robot.odo.getVelX(DistanceUnit.INCH);
        double left = robot.odo.getVelY(DistanceUnit.INCH);
        double headingRateDeg = robot.odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
        odometryRateValid = Double.isFinite(forward) && Double.isFinite(left)
                && Double.isFinite(headingRateDeg);
        if (odometryRateValid) {
            robotForwardInPerSec = forward;
            robotLeftInPerSec = left;
            robotHeadingRateRadPerSec = Math.toRadians(headingRateDeg);
        }
    }

    private boolean isRobotMoving() {
        return odometryRateValid
                && (Math.hypot(robotForwardInPerSec, robotLeftInPerSec) > STOPPED_SPEED_IN_PER_S
                || Math.abs(Math.toDegrees(robotHeadingRateRadPerSec)) > STOPPED_HEADING_DEG_PER_S);
    }

    /** Interpolated {x, y, heading} at a past time, or null if history doesn't cover it. */
    private double[] poseAt(double timeMs) {
        double[] prev = null;
        for (double[] s : poseHistory) {
            if (s[0] >= timeMs) {
                if (prev == null) return null;
                double f = (timeMs - prev[0]) / Math.max(s[0] - prev[0], 0.001);
                return new double[]{prev[1] + f * (s[1] - prev[1]), prev[2] + f * (s[2] - prev[2]),
                        prev[3] + f * wrapRad(s[3] - prev[3])};
            }
            prev = s;
        }
        // Slightly newer than the last read (reads happen every other loop): hold it.
        return prev != null && timeMs - prev[0] < 40 ? new double[]{prev[1], prev[2], prev[3]} : null;
    }

    // ========================= FIELD TARGET MEMORY =========================

    private void updateFieldTarget(double[] measured) {
        if (!fieldTargetValid) {
            fieldTargetXIn = measured[0];
            fieldTargetYIn = measured[1];
            fieldTargetValid = true;
            fusFrames = 1;
            fusPendingFrames = 0;
            fusResidDeg = fusResidIn = Double.NaN;
            event(String.format(Locale.US, "FUSION_SEED field=(%.1f, %.1f)", fieldTargetXIn, fieldTargetYIn));
            return;
        }
        double[] pose = {robotXIn, robotYIn, robotHeadingRad};
        fusResidDeg = wrapDeg(bearingDistanceTo(pose, measured[0], measured[1])[0]
                - bearingDistanceTo(pose, fieldTargetXIn, fieldTargetYIn)[0]);
        fusResidIn = Math.hypot(measured[0] - fieldTargetXIn, measured[1] - fieldTargetYIn);
        if (fusResidIn > FUSION_REJECT_IN) {
            if (++fusPendingFrames < FUSION_RESEED_CONFIRM_FRAMES) return;
            fusReseeds++;
            event(String.format(Locale.US, "FUSION_RESEED_CONFIRMED residDeg=%+.1f residIn=%.1f",
                    fusResidDeg, fusResidIn));
            fieldTargetXIn = measured[0];
            fieldTargetYIn = measured[1];
            fusFrames = 1;
            fusPendingFrames = 0;
            return;
        }
        fusPendingFrames = 0;
        fieldTargetXIn += FIELD_TARGET_FILTER_ALPHA * (measured[0] - fieldTargetXIn);
        fieldTargetYIn += FIELD_TARGET_FILTER_ALPHA * (measured[1] - fieldTargetYIn);
        fusFrames++;
    }

    /** Every loop: where the saved hive is now, and how fast its bearing is changing. */
    private void updateFieldTargetBearing() {
        fusBearingDeg = fusDistanceIn = fusTargetTicks = Double.NaN;
        if (!ODOMETRY_FUSION_ENABLED || !fieldTargetValid || !odometryPoseValid) {
            fusRateDps = 0;
            return;
        }
        double[] bd = bearingDistanceTo(new double[]{robotXIn, robotYIn, robotHeadingRad},
                fieldTargetXIn, fieldTargetYIn);
        if (!(bd[1] >= 1.0 && bd[1] <= visionSubsystem.MAX_DISTANCE_IN)) {
            fusRateDps = 0;
            return;
        }
        fusBearingDeg = bd[0];
        fusDistanceIn = bd[1];
        fusTargetTicks = calibratedAimBearingDeg(fusBearingDeg) * TICKS_PER_DEGREE;

        if (!isRobotMoving()) {
            fusRateDps = 0;
            return;
        }
        // Bearing rate from chassis motion at the turret pivot (positive = rightward).
        double bearingRad = -Math.toRadians(fusBearingDeg);
        double pivotForward = robotForwardInPerSec
                - robotHeadingRateRadPerSec * OdometryConfig.TURRET_PIVOT_LEFT_IN;
        double pivotLeft = robotLeftInPerSec
                + robotHeadingRateRadPerSec * OdometryConfig.TURRET_PIVOT_FORWARD_IN;
        double translationRateRad = (Math.sin(bearingRad) * pivotForward
                - Math.cos(bearingRad) * pivotLeft) / fusDistanceIn;
        double rate = clamp(-Math.toDegrees(translationRateRad - robotHeadingRateRadPerSec),
                -MAX_TARGET_RATE_DEG_PER_SEC, MAX_TARGET_RATE_DEG_PER_SEC);
        fusRateDps += TARGET_RATE_FILTER_ALPHA * (rate - fusRateDps);
    }

    /** Field position of the turret axis for a robot pose. */
    private static double[] pivotOf(double[] pose) {
        double c = Math.cos(pose[2]), s = Math.sin(pose[2]);
        return new double[]{
                pose[0] + OdometryConfig.TURRET_PIVOT_FORWARD_IN * c - OdometryConfig.TURRET_PIVOT_LEFT_IN * s,
                pose[1] + OdometryConfig.TURRET_PIVOT_FORWARD_IN * s + OdometryConfig.TURRET_PIVOT_LEFT_IN * c,
                pose[2]};
    }

    /** Field point at this bearing (positive = right of robot-forward) and range. */
    private static double[] fieldPointFromBearing(double[] pose, double bearingDeg, double distIn) {
        double[] p = pivotOf(pose);
        double m = Math.toRadians(-bearingDeg);
        double fwd = distIn * Math.cos(m), left = distIn * Math.sin(m);
        double c = Math.cos(p[2]), s = Math.sin(p[2]);
        return new double[]{p[0] + fwd * c - left * s, p[1] + fwd * s + left * c};
    }

    /** {bearingDeg, distanceIn} from a pose to a field point (inverse of the above). */
    private static double[] bearingDistanceTo(double[] pose, double x, double y) {
        double[] p = pivotOf(pose);
        double dx = x - p[0], dy = y - p[1];
        double c = Math.cos(p[2]), s = Math.sin(p[2]);
        double fwd = dx * c + dy * s, left = -dx * s + dy * c;
        return new double[]{-Math.toDegrees(Math.atan2(left, fwd)), Math.hypot(fwd, left)};
    }

    // ========================= MOTOR CONTROL =========================

    private void applyAutomaticControl(double nowMs, int ticks) {
        if (!targetTicksInitialized) targetTicks = ticks;
        targetTicksInitialized = true;
        targetVelocityTps = 0;

        if (trackingState == TrackingState.FAULT) {
            targetTicks = controlTargetTicks = requestedTargetTicks = ticks;
            appliedPower = 0;
            writePower(0);
            return;
        }
        double feedforwardTps = isRobotMoving() && Double.isFinite(fusBearingDeg)
                ? fusRateDps * TICKS_PER_DEGREE : 0;
        if (trackingState == TrackingState.VISION && Double.isFinite(visionTargetTicks)) {
            targetTicks = visionTargetTicks;
            targetVelocityTps = feedforwardTps;
        } else if (trackingState == TrackingState.ODOMETRY) {
            targetTicks = fusTargetTicks;
            targetVelocityTps = feedforwardTps;
        }   // HOLD keeps the last target

        requestedTargetTicks = targetTicks;
        controlTargetTicks = resolveTargetTicksWithinLimits(requestedTargetTicks, ticks);
        double shift = controlTargetTicks - requestedTargetTicks;
        double turns = shift / TICKS_PER_REVOLUTION;
        targetWrapped = Math.abs(shift) > 1e-6 && Math.abs(turns - Math.rint(turns)) < 1e-6;
        targetClamped = Math.abs(shift) > 1e-6 && !targetWrapped;
        if (targetClamped) targetVelocityTps = 0;
        double positionError = controlTargetTicks - ticks;

        dbgP = dbgD = dbgStiction = 0;
        if (updateNearTargetStallSafety(positionError, nowMs)) {
            appliedPower = 0;
        } else {
            TurretPositionController.Output out = positionController.calculate(
                    positionError, targetVelocityTps, filteredMotorVelocityTps,
                    POSITION_KP, VELOCITY_KD, STATIC_FRICTION_POWER, POSITION_TOLERANCE_TICKS);
            dbgP = out.proportional;
            dbgD = out.damping;
            dbgStiction = out.staticFriction;
            appliedPower = MOTOR_DIRECTION_SIGN * out.power;
        }
        dbgDesiredPower = appliedPower;
        dbgSaturated = Math.abs(appliedPower) > MAX_TURRET_POWER;
        appliedPower = limitAtSoftStops(clamp(appliedPower, -MAX_TURRET_POWER, MAX_TURRET_POWER), ticks);
        writePower(appliedPower);
    }

    private void applyManualControl(int ticks) {
        targetTicksInitialized = false;
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        dbgP = dbgD = dbgStiction = 0;
        dbgDesiredPower = manualPower;
        dbgSaturated = false;
        targetClamped = targetWrapped = false;
        targetVelocityTps = 0;
        requestedTargetTicks = controlTargetTicks = ticks;
        appliedPower = limitAtSoftStops(manualPower, ticks);
        writePower(appliedPower);
    }

    /** Stops pushing into a near-target stall; retries as soon as the setpoint moves. */
    private boolean updateNearTargetStallSafety(double positionError, double nowMs) {
        double absError = Math.abs(positionError);
        boolean inWindow = absError > POSITION_TOLERANCE_TICKS && absError <= NEAR_TARGET_STALL_WINDOW_TICKS;
        boolean setpointMoved = Math.abs(controlTargetTicks - nearTargetStallSetpointTicks)
                >= NEAR_TARGET_STALL_RETRY_DELTA_TICKS;
        if (nearTargetStallHolding) {
            if (!setpointMoved && inWindow) return true;
            resetNearTargetStallSafety();
        }
        boolean nearlyStalled = inWindow && Math.abs(targetVelocityTps) < 2.0
                && Math.abs(filteredMotorVelocityTps) <= NEAR_TARGET_STALL_MAX_VELOCITY_TPS;
        if (!nearlyStalled) {
            resetNearTargetStallSafety();
            return false;
        }
        if (nearTargetStallSinceMs < 0 || setpointMoved) {
            nearTargetStallSinceMs = nowMs;
            nearTargetStallSetpointTicks = controlTargetTicks;
            return false;
        }
        if (nowMs - nearTargetStallSinceMs < NEAR_TARGET_STALL_TIMEOUT_MS) return false;
        nearTargetStallHolding = true;
        event(String.format(Locale.US, "NEAR_TARGET_STALL_HOLD error=%+.1f target=%.1f ticks=%d",
                positionError, controlTargetTicks, lastTicks));
        return true;
    }

    private void resetNearTargetStallSafety() {
        nearTargetStallSinceMs = -1;
        nearTargetStallSetpointTicks = Double.NaN;
        nearTargetStallHolding = false;
    }

    /** Blocks outward power at the soft stops; past a hard limit only lets manual drive inward. */
    private double limitAtSoftStops(double power, int ticks) {
        double tickDirection = MOTOR_DIRECTION_SIGN * power;
        if (ticks < MIN_TURRET_TICKS - HARD_LIMIT_OVERRUN_TICKS) return tickDirection > 0 ? power : 0;
        if (ticks > MAX_TURRET_TICKS + HARD_LIMIT_OVERRUN_TICKS) return tickDirection < 0 ? power : 0;
        if (ticks >= MAX_TURRET_TICKS && tickDirection > 0) return 0;
        if (ticks <= MIN_TURRET_TICKS && tickDirection < 0) return 0;
        return power;
    }

    /**
     * Picks the reachable equivalent angle (+/- whole turns) closest to the current position.
     * If none is reachable the target is behind the cable-safe sector: pick the nearest
     * stop once and hold it, so the command can't flip between the two stops.
     */
    private double resolveTargetTicksWithinLimits(double requested, double current) {
        if (!Double.isFinite(requested)) {
            blindSectorHoldTicks = Double.NaN;
            return clamp(current, MIN_TURRET_TICKS, MAX_TURRET_TICKS);
        }
        long firstTurn = (long) Math.ceil((MIN_TURRET_TICKS - requested) / TICKS_PER_REVOLUTION);
        long lastTurn = (long) Math.floor((MAX_TURRET_TICKS - requested) / TICKS_PER_REVOLUTION);
        if (firstTurn <= lastTurn) {
            blindSectorHoldTicks = Double.NaN;
            double best = requested + firstTurn * TICKS_PER_REVOLUTION;
            for (long turn = firstTurn + 1; turn <= lastTurn; turn++) {
                double candidate = requested + turn * TICKS_PER_REVOLUTION;
                if (Math.abs(candidate - current) < Math.abs(best - current)) best = candidate;
            }
            return best;
        }
        if (!Double.isFinite(blindSectorHoldTicks)) {
            blindSectorHoldTicks = clamp(requested, MIN_TURRET_TICKS, MAX_TURRET_TICKS);
        }
        return blindSectorHoldTicks;
    }

    /** Each setPower is a 1-2 ms hub write; skip it when nothing meaningful changed. */
    private void writePower(double power) {
        if (Double.isNaN(lastWrittenPower) || Math.abs(power - lastWrittenPower) > 0.004
                || (power == 0) != (lastWrittenPower == 0)) {
            turretMotor.setPower(power);
            lastWrittenPower = power;
        }
    }

    private void saveEncoderSample(double nowMs, int ticks) {
        encoderHistory.addLast(new double[]{nowMs, ticks});
        while (!encoderHistory.isEmpty() && nowMs - encoderHistory.peekFirst()[0] > ENCODER_HISTORY_MS) {
            encoderHistory.removeFirst();
        }
    }

    private double encoderTicksAt(double timeMs) {
        double[] prev = null;
        for (double[] s : encoderHistory) {
            if (s[0] >= timeMs) {
                if (prev == null) return s[1];
                return prev[1] + (timeMs - prev[0]) / Math.max(s[0] - prev[0], 0.001) * (s[1] - prev[1]);
            }
            prev = s;
        }
        return prev == null ? lastTicks : prev[1];
    }

    // ========================= READY + LED =========================

    /**
     * Ready = a stable camera lock recently, a known target, a settled turret, and a
     * reachable target. Odometry keeps aiming longer but can't advertise "ready" forever.
     */
    private void updateReadyState(double nowMs, int ticks) {
        boolean visionStable = trackingState == TrackingState.VISION && stableAimFrames >= AIM_STABLE_FRAMES;
        if (visionStable) lastStableVisionMs = nowMs;
        boolean recentLock = lastStableVisionMs >= 0 && nowMs - lastStableVisionMs <= VISUAL_READY_MAX_AGE_MS;
        boolean sourceOk = visionStable
                || (trackingState == TrackingState.ODOMETRY && recentLock)
                || (trackingState == TrackingState.HOLD && !vision.isConfirmingClusterSwitch()
                && vision.isBriefDropout(nowMs) && recentLock);
        boolean settled = Math.abs(controlTargetTicks - ticks) <= READY_POSITION_TOL_TICKS
                && Math.abs(filteredMotorVelocityTps) <= READY_MAX_VELOCITY_TPS;
        boolean wasReady = aimReady;
        aimReady = autoAimEnabled && sourceOk && settled && !targetClamped;
        if (aimReady && !wasReady) {
            event(String.format(Locale.US, "AIM_READY ticks=%d err=%+.2fdeg dist=%.1f",
                    ticks, lastVisionErrorDeg, vision.getDistanceIn()));
        } else if (!aimReady && wasReady) {
            event(String.format(Locale.US, "AIM_LOST visible=%s visErr=%+.2f posErr=%+.1f vel=%+.0f",
                    vision.hasTarget(), lastVisionErrorDeg, controlTargetTicks - ticks, filteredMotorVelocityTps));
        }
    }

    private void updateIndicator() {
        double position;
        if (!autoAimEnabled) {
            position = LED_MANUAL_POSITION;
        } else if (aimReady && trackingState == TrackingState.VISION) {
            position = LED_VISION_LOCK_POSITION;
        } else if (aimReady) {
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
        if (pwmEnabled && Math.abs(position - robot.shooterLed.getPosition()) < LED_MIN_POSITION_CHANGE) return;
        if (!pwmEnabled) robot.shooterLed.setPwmEnable();
        robot.shooterLed.setPosition(position);
    }

    // ========================= EVENTS + LOGGING =========================

    public void setRecorder(FlightRecorder recorder) {
        this.rec = recorder;
        vision.setRecorder(recorder);
    }

    private void event(String message) {
        if (rec != null) rec.event(message);
    }

    private void emitTransitionEvents(double nowMs, int ticks) {
        if (vision.hasTarget() != lastVisibleForEvents) {
            lastVisibleForEvents = vision.hasTarget();
            event("TARGET_" + (lastVisibleForEvents ? "ACQUIRED tags=" + vision.getVisibleTagIds() : "LOST"));
        }
        if (trackingState != lastStateForEvents) {
            event("TRACKING_STATE " + lastStateForEvents + " -> " + trackingState
                    + " (" + trackingStateReason + ")");
            lastStateForEvents = trackingState;
        }
        if (targetClamped != lastClampedForEvents) {
            lastClampedForEvents = targetClamped;
            event(targetClamped ? String.format(Locale.US,
                    "TARGET_OUT_OF_RANGE requested=%.1f ticks reachable=[%d, %d]; turn robot toward hive",
                    requestedTargetTicks, MIN_TURRET_TICKS, MAX_TURRET_TICKS) : "TARGET_IN_RANGE");
        }
        boolean atLimit = ticks <= MIN_TURRET_TICKS || ticks >= MAX_TURRET_TICKS;
        if (atLimit != lastAtLimitForEvents) {
            lastAtLimitForEvents = atLimit;
            event("SOFT_LIMIT " + (atLimit ? "HIT ticks=" + ticks : "CLEARED"));
        }
        if (hardLimitFault != lastHardLimitForEvents) {
            lastHardLimitForEvents = hardLimitFault;
            event(hardLimitFault ? "HARD_LIMIT_FAULT ticks=" + ticks + " AUTO_BLOCKED_MANUAL_INWARD_ONLY"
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

    /** Every tunable, for the log's config file. */
    public static java.util.Map<String, String> configSnapshot() {
        java.util.Map<String, String> m = new java.util.LinkedHashMap<>();
        m.put("turret.TUNE_VERSION", TUNE_VERSION);
        m.put("turret.TICKS_PER_DEGREE", String.valueOf(TICKS_PER_DEGREE));
        m.put("turret.MIN_TURRET_TICKS", String.valueOf(MIN_TURRET_TICKS));
        m.put("turret.MAX_TURRET_TICKS", String.valueOf(MAX_TURRET_TICKS));
        m.put("turret.LAUNCH_ANGLE_FUDGE_FACTOR", String.valueOf(LAUNCH_ANGLE_FUDGE_FACTOR));
        m.put("turret.AIM_OFFSET_DEG", String.valueOf(AIM_OFFSET_DEG));
        m.put("turret.POSITION_KP", String.valueOf(POSITION_KP));
        m.put("turret.VELOCITY_KD", String.valueOf(VELOCITY_KD));
        m.put("turret.STATIC_FRICTION_POWER", String.valueOf(STATIC_FRICTION_POWER));
        m.put("turret.POSITION_TOLERANCE_TICKS", String.valueOf(POSITION_TOLERANCE_TICKS));
        m.put("turret.MOTOR_VELOCITY_FILTER_ALPHA", String.valueOf(MOTOR_VELOCITY_FILTER_ALPHA));
        m.put("turret.AIM_TOLERANCE_DEG", String.valueOf(AIM_TOLERANCE_DEG));
        m.put("turret.VISUAL_READY_MAX_AGE_MS", String.valueOf(VISUAL_READY_MAX_AGE_MS));
        m.put("turret.ODOMETRY_FUSION_ENABLED", String.valueOf(ODOMETRY_FUSION_ENABLED));
        m.put("turret.FIELD_TARGET_FILTER_ALPHA", String.valueOf(FIELD_TARGET_FILTER_ALPHA));
        m.put("turret.CELL_FACE_FILTER_ALPHA", String.valueOf(CELL_FACE_FILTER_ALPHA));
        m.put("turret.FUSION_REJECT_IN", String.valueOf(FUSION_REJECT_IN));
        m.put("turret.MAX_TARGET_RATE_DEG_PER_SEC", String.valueOf(MAX_TARGET_RATE_DEG_PER_SEC));
        m.put("turret.TURRET_PIVOT_FORWARD_IN", String.valueOf(OdometryConfig.TURRET_PIVOT_FORWARD_IN));
        m.put("turret.TURRET_PIVOT_LEFT_IN", String.valueOf(OdometryConfig.TURRET_PIVOT_LEFT_IN));
        // Every OpMode logs turretSubsystem.configSnapshot(), so vision rides along here.
        m.putAll(visionSubsystem.configSnapshot());
        return m;
    }

    /** Every live turret value; column names match clean-v33 so the analyzers still work. */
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
        r.put("tur_requested_target_ticks", requestedTargetTicks);
        r.put("tur_control_target_ticks", controlTargetTicks);
        r.put("tur_target_wrapped", targetWrapped);
        r.put("tur_target_clamped", targetClamped);
        r.put("tur_pos_err", controlTargetTicks - lastTicks);
        r.put("tur_vel_filt", filteredMotorVelocityTps);
        r.put("tur_vel_raw", rawMotorVelocityTps);
        r.put("tur_tgt_vel", targetVelocityTps);
        r.put("tur_power", appliedPower);
        r.put("tur_manual_power", manualPower);
        r.put("tur_p", dbgP);
        r.put("tur_d", dbgD);
        r.put("tur_stiction", dbgStiction);
        r.put("tur_desired_power", dbgDesiredPower);
        r.put("tur_saturated", dbgSaturated);
        r.put("tur_near_stall_hold", nearTargetStallHolding);
        r.put("tur_hard_limit_fault", hardLimitFault);
        r.put("tur_current_a", lastCurrentA);
        r.put("batt_v", lastBatteryV);
        r.put("tur_led_enabled", robot.isShooterIndicatorEnabled());
        r.put("tur_led_position", indicatorPosition);

        vision.logTo(r);
        r.put("vis_err_deg", lastVisionErrorDeg);
        r.put("vis_ticks_at_capture", ticksAtCapture);
        r.put("vis_robot_move_deg", robotTurnSinceCaptureDeg);
        r.put("vis_measured_target_ticks", visionTargetTicks);
        r.put("vis_stable_frames", stableAimFrames);
        r.put("aim_total_offset_deg", getTotalAimOffsetDeg());
        r.put("aim_cell_face_deg", lastFaceAngleDeg);
        r.put("aim_launch_corr_deg", getLaunchAngleCorrectionDeg());
        r.put("aim_cell_normal_deg", cellNormalValid ? Math.toDegrees(cellNormalFieldRad) : Double.NaN);
        r.put("aim_ready", aimReady);
        r.put("aim_source", trackingState.ordinal());

        r.put("odo_valid", odometryRateValid);
        r.put("odo_pose_valid", odometryPoseValid);
        r.put("odo_age_ms", lastOdoReadMs < 0 ? Double.NaN : clock.milliseconds() - lastOdoReadMs);
        r.put("odo_read_us", odoReadUs);
        r.put("odo_status", odoStatusOrdinal);
        r.put("odo_status_rejects", odoStatusRejects);
        r.put("odo_jump_rejects", odoJumpRejects);
        r.put("odo_hist_miss", poseHistoryMisses);
        r.put("odo_x_in", robotXIn);
        r.put("odo_y_in", robotYIn);
        r.put("odo_heading_deg", Math.toDegrees(robotHeadingRad));
        r.put("odo_vfwd", robotForwardInPerSec);
        r.put("odo_vleft", robotLeftInPerSec);
        r.put("odo_heading_rate", Math.toDegrees(robotHeadingRateRadPerSec));
        r.put("odo_speed", Math.hypot(robotForwardInPerSec, robotLeftInPerSec));
        r.put("fus_enabled", ODOMETRY_FUSION_ENABLED);
        r.put("fus_valid", fieldTargetValid);
        r.put("fus_frames", fusFrames);
        r.put("fus_reseeds", fusReseeds);
        r.put("fus_pending_frames", fusPendingFrames);
        r.put("fus_x", fieldTargetValid ? fieldTargetXIn : Double.NaN);
        r.put("fus_y", fieldTargetValid ? fieldTargetYIn : Double.NaN);
        r.put("fus_resid_deg", vision.isNewFrame() ? fusResidDeg : Double.NaN);
        r.put("fus_resid_in", vision.isNewFrame() ? fusResidIn : Double.NaN);
        r.put("fus_bearing_deg", fusBearingDeg);
        r.put("fus_dist_in", fusDistanceIn);
        r.put("fus_target_ticks", fusTargetTicks);
        r.put("fus_minus_setpoint_ticks", fusTargetTicks - targetTicks);
        r.put("fus_rate_dps", fusRateDps);
        r.put("bearing_deg", Double.isFinite(fusBearingDeg) ? fusBearingDeg : lastRobotBearingDeg);
        r.put("vision_bearing_deg", lastRobotBearingDeg);
        r.put("odo_tracking", trackingState == TrackingState.ODOMETRY);
    }

    // ========================= GETTERS =========================

    public visionSubsystem getVision() { return vision; }
    public boolean hasTarget() { return vision.hasTarget(); }
    public boolean hasDistance() { return vision.hasDistance(); }
    /** Range for the shooter RPM table; holds the last target-tag range while tags are hidden. */
    public double getShooterDistanceIn() { return vision.getDistanceIn(); }
    public double getDistanceIn() { return vision.getDistanceIn(); }
    public double getRawDistanceIn() { return vision.getRawDistanceIn(); }
    public boolean isAimReady() { return aimReady; }
    public boolean hasHardLimitFault() { return hardLimitFault; }
    public boolean isTargetClamped() { return targetClamped; }
    public Alliance getAlliance() { return vision.getAlliance(); }
    public int getSelectedTagId() { return vision.getSelectedTagId(); }
    public int getSelectedClusterFirstId() { return vision.getSelectedClusterFirstId(); }
    public double getSelectedClusterRollDeg() { return vision.getSelectedClusterRollDeg(); }
    public String getVisibleTagIds() { return vision.getVisibleTagIds(); }
    public String getSelectedClusterName() { return vision.getSelectedClusterName(); }
    public TrackingState getTrackingState() { return trackingState; }
    public String getTrackingStateReason() { return trackingStateReason; }
    public boolean isOdometryTrackingActive() { return trackingState == TrackingState.ODOMETRY; }
    public boolean isOdometryPoseValid() { return odometryPoseValid; }
    public boolean hasFieldTargetMemory() { return fieldTargetValid; }
    public double getFieldTargetXIn() { return fieldTargetValid ? fieldTargetXIn : Double.NaN; }
    public double getFieldTargetYIn() { return fieldTargetValid ? fieldTargetYIn : Double.NaN; }
    public double getFilteredTxDeg() { return vision.getCenterTxDeg(); }
    public double getLastVisionErrorDeg() { return lastVisionErrorDeg; }
    public double getTotalAimOffsetDeg() { return AIM_OFFSET_DEG + runtimeAimTrimDeg; }
    /** Last angle off the CELL's face used for aim, deg; NaN until the face has been seen. */
    public double getCellFaceAngleDeg() { return lastFaceAngleDeg; }
    /** "odometry", "vision" or "none": where getCellFaceAngleDeg came from. */
    public String getCellFaceAngleSource() { return lastFaceAngleSource; }
    /** Launch-angle compensation currently added to the aim, deg. */
    public double getLaunchAngleCorrectionDeg() {
        return Double.isFinite(lastFaceAngleDeg) ? LAUNCH_ANGLE_FUDGE_FACTOR * lastFaceAngleDeg : 0.0;
    }
    public int getCurrentTicks() { return lastTicks; }
    public int getRawEncoderTicks() { return robot.getTurretRawEncoderTicks(); }
    public int getEncoderZeroTicks() { return robot.getTurretEncoderZeroTicks(); }
    /** The reachable setpoint actually being driven to. */
    public double getTargetTicks() { return controlTargetTicks; }
    public double getRequestedTargetTicks() { return requestedTargetTicks; }
    public double getPositionErrorTicks() { return controlTargetTicks - lastTicks; }
    public double getFilteredMotorVelocityTicksPerSecond() { return filteredMotorVelocityTps; }
    public double getAppliedPower() { return appliedPower; }
    public double getBatteryVolts() { return lastBatteryV; }
    public double getUpdateMicros() { return dbgUpdateUs; }
    public double getIndicatorPosition() { return indicatorPosition; }
    public double getIndicatorPulseUs() {
        return Hardware.SHOOTER_LED_PWM_MIN_US
                + indicatorPosition * (Hardware.SHOOTER_LED_PWM_MAX_US - Hardware.SHOOTER_LED_PWM_MIN_US);
    }
    // ========================= MATH =========================

    private static double wrapDeg(double d) {
        return ((d + 540.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    private static double wrapRad(double r) {
        return Math.atan2(Math.sin(r), Math.cos(r));
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
