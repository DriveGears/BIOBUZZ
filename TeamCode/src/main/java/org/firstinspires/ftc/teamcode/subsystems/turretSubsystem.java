package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.hardware.OdometryConfig;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Locale;

/**
 * Turret auto-aim: Limelight AprilTags aim at our alliance's upward CELL; when the
 * tags drop out, a remembered field point is tracked with Pinpoint odometry.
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
    public static final String TUNE_VERSION = "clean-v34-simplified-aim";

    public static final int APRILTAG_PIPELINE = 1;

    public enum Alliance { RED, BLUE }

    /** The one source currently commanding the turret. */
    public enum TrackingState { MANUAL, VISION, ODOMETRY, HOLD, FAULT }

    /** First AprilTag ID in each four-tag CELL cluster. */
    public static final int RED_SCORING_CLUSTER_FIRST_ID = 30;
    public static final int RED_AUDIENCE_CLUSTER_FIRST_ID = 34;
    public static final int BLUE_AUDIENCE_CLUSTER_FIRST_ID = 38;
    public static final int BLUE_SCORING_CLUSTER_FIRST_ID = 42;

    // ========================= CALIBRATION =========================

    /** Mirrored left/right aim scale about robot-forward; 1.0 = none. Tapers to 0 at the rear. */
    public static double AIM_ANGLE_SCALE = 1.01;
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

    /** Limelight geometry; pitch is positive UP from horizontal. */
    public static double CAMERA_HEIGHT_IN = 15.0;
    public static double DEFAULT_TAG_HEIGHT_IN = 50.9;
    public static double CAMERA_UP_ANGLE_DEG = 35;

    /** Official BIOBUZZ tag X offsets from the CELL opening, ordered by increasing tag ID. */
    private static final double[] CLUSTER_TAG_X_OFFSETS_IN = {-6.50, -2.75, 2.75, 6.50};
    /** Official SDK offsets: the opening is this far toward the robot from, and above, the tags. */
    private static final double AIM_POINT_FORWARD_OF_TAGS_IN = 7.1874;
    private static final double AIM_POINT_ABOVE_TAGS_IN = 5.622;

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

    // ========================= VISION =========================

    private static final long MAX_RESULT_AGE_MS = 120;
    /** Longer than this without the target = old range/depth no longer applies. */
    private static final long HOLD_AFTER_TARGET_LOSS_MS = 350;
    private static final double MIN_ELEVATION_DEG = 2.0;
    /** About the 204 in field diagonal plus margin. */
    private static final double MAX_DISTANCE_IN = 230.0;
    /** Range for the shooter RPM table. */
    private static final double DISTANCE_FILTER_ALPHA = 0.25;
    /** Ty depth is noisy; filter the copy used for left/right aim harder while still. */
    private static final double AIM_DEPTH_FILTER_ALPHA_STILL = 0.12;
    private static final double AIM_DEPTH_FILTER_ALPHA_MOVING = 0.65;
    private static final double AIM_DEPTH_RESEED_DELTA_IN = 36.0;
    /** A single wrong frame must not switch which CELL we shoot at. */
    private static final int CLUSTER_SWITCH_CONFIRM_FRAMES = 3;
    private static final double EXTRA_LATENCY_MS = 10.0;
    private static final double ENCODER_HISTORY_MS = 400.0;

    // ========================= ODOMETRY FALLBACK =========================

    /** Remember the hive as a field point and aim at it with odometry when tags drop out. */
    public static boolean ODOMETRY_FUSION_ENABLED = true;
    private static final double FIELD_TARGET_FILTER_ALPHA = 0.20;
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
    private FlightRecorder rec;

    private Alliance alliance = Alliance.BLUE;
    private boolean autoAimEnabled;
    private double manualPower;
    private double runtimeAimTrimDeg;
    private TrackingState trackingState = TrackingState.MANUAL;
    private String trackingStateReason = "manual control";

    // vision
    private int reportedVisionPipeline = -1;
    private boolean visionPipelineReady;
    private final boolean pipelineSwitchAccepted;
    private double lastFrameTimestamp = Double.NaN;
    private double lastFrameWallMs = -1;
    private double frameIntervalMs;
    private long framesTotal;
    private boolean newFrameThisLoop;
    private double lastLatencyMs;
    private String visibleTagIds = "none";
    private int selectedClusterFirstId = -1;
    private int selectedTagId = -1;
    private int visibleTagCount;
    private double selectedClusterRollDeg = Double.NaN;
    private int pendingClusterFirstId = -1;
    private int pendingClusterFrames;
    private boolean targetVisible;
    private double lastTargetSeenMs = -1;
    private double centerTxDeg;
    private double aimDepthIn = Double.NaN;
    private double rawDistanceIn = Double.NaN;
    private double filteredDistanceIn;
    private boolean distanceInitialized;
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
        pipelineSwitchAccepted = robot.limelight.pipelineSwitch(APRILTAG_PIPELINE);
        robot.limelight.setPollRateHz(100);
        robot.limelight.start();
        writeIndicatorPosition(LED_MANUAL_POSITION);
    }

    // ========================= COMMANDS =========================

    public void setAutoAimEnabled(boolean enabled) {
        if (autoAimEnabled == enabled) return;
        autoAimEnabled = enabled;
        event("AUTOAIM " + (enabled ? "ON" : "OFF") + " ticks=" + lastTicks
                + " visible=" + targetVisible);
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
        if (alliance == null || this.alliance == alliance) return;
        this.alliance = alliance;
        selectedClusterFirstId = -1;
        clearPendingCluster();
        fieldTargetValid = false;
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
        resetTargetMeasurements();
    }

    public void stop() {
        turretMotor.setPower(0);
        lastWrittenPower = 0;
        blindSectorHoldTicks = Double.NaN;
        resetNearTargetStallSafety();
        writeIndicatorPosition(LED_MANUAL_POSITION);
        robot.limelight.stop();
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
        updateVision(nowMs, ticks);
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
        } else if (targetVisible) {
            setState(TrackingState.VISION, "fresh target AprilTags");
        } else if (pendingClusterFrames > 0) {
            setState(TrackingState.HOLD, "confirming upward CELL switch");
        } else if (isBriefDropout(nowMs) && !isRobotMoving()) {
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

    private boolean isBriefDropout(double nowMs) {
        return lastTargetSeenMs >= 0 && nowMs - lastTargetSeenMs <= MAX_RESULT_AGE_MS;
    }

    // ========================= VISION =========================

    public void refreshVisionPipeline() {
        if (!visionPipelineReady) checkVisionPipeline(robot.limelight.getLatestResult());
    }

    private void checkVisionPipeline(LLResult result) {
        if (visionPipelineReady) return;
        reportedVisionPipeline = result == null ? -1 : result.getPipelineIndex();
        visionPipelineReady = result != null && result.getStaleness() >= 0
                && result.getStaleness() < MAX_RESULT_AGE_MS
                && reportedVisionPipeline == APRILTAG_PIPELINE;
        if (visionPipelineReady) {
            event("LIMELIGHT_PIPELINE_CONFIRMED pipeline=" + reportedVisionPipeline
                    + " switchAccepted=" + pipelineSwitchAccepted);
        }
    }

    public String getVisionPipelineStatus() {
        if (visionPipelineReady) return "OK: pipeline " + APRILTAG_PIPELINE + " (startup confirmed)";
        return "WAITING: expected " + APRILTAG_PIPELINE + ", reported "
                + (reportedVisionPipeline < 0 ? "unknown" : String.valueOf(reportedVisionPipeline))
                + "; switch " + (pipelineSwitchAccepted ? "accepted; awaiting fresh frame"
                : "FAILED; re-INIT to retry");
    }

    private void updateVision(double nowMs, int ticks) {
        newFrameThisLoop = false;
        LLResult result = robot.limelight.getLatestResult();
        checkVisionPipeline(result);
        boolean fresh = result != null && result.isValid()
                && result.getStaleness() >= 0 && result.getStaleness() < MAX_RESULT_AGE_MS
                && result.getPipelineIndex() == APRILTAG_PIPELINE;
        if (!fresh) {
            targetVisible = false;
            visibleTagCount = 0;
            stableAimFrames = 0;
            visibleTagIds = "none";
            return;
        }
        double frameTimestamp = result.getTimestamp();
        if (frameTimestamp == lastFrameTimestamp) return;   // same frame: keep its solution
        lastFrameTimestamp = frameTimestamp;
        newFrameThisLoop = true;
        framesTotal++;
        if (lastFrameWallMs >= 0) frameIntervalMs = nowMs - lastFrameWallMs;
        lastFrameWallMs = nowMs;

        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        updateVisibleTagText(tags);
        List<LLResultTypes.FiducialResult> clusterTags = selectTargetClusterTags(tags);
        visibleTagCount = clusterTags.size();
        if (clusterTags.isEmpty() || !solveClusterAim(clusterTags, nowMs)) {
            targetVisible = false;
            stableAimFrames = 0;
            return;
        }
        targetVisible = true;
        lastTargetSeenMs = nowMs;

        // Aim from the encoder and robot heading at the moment the frame was captured,
        // so a moving turret or chassis does not over-correct from a stale image.
        lastLatencyMs = result.getStaleness() + result.getCaptureLatency()
                + result.getTargetingLatency() + EXTRA_LATENCY_MS;
        double captureMs = nowMs - lastLatencyMs;
        ticksAtCapture = encoderTicksAt(captureMs);
        double bearingAtCaptureDeg = centerTxDeg + ticksAtCapture / TICKS_PER_DEGREE;
        double[] capturePose = poseAt(captureMs);
        if (capturePose == null) poseHistoryMisses++;
        // Bearings are positive to the right, so a CCW chassis turn adds to them.
        robotTurnSinceCaptureDeg = odometryPoseValid && capturePose != null
                ? Math.toDegrees(wrapRad(robotHeadingRad - capturePose[2])) : 0;
        lastRobotBearingDeg = bearingAtCaptureDeg;

        double aimBearingNowDeg = calibratedAimBearingDeg(bearingAtCaptureDeg + robotTurnSinceCaptureDeg);
        lastVisionErrorDeg = wrapDeg(aimBearingNowDeg - ticks / TICKS_PER_DEGREE);
        visionTargetTicks = ticks + lastVisionErrorDeg * TICKS_PER_DEGREE;
        stableAimFrames = Math.abs(lastVisionErrorDeg) <= AIM_TOLERANCE_DEG ? stableAimFrames + 1 : 0;

        // Remember the physical hive (uncalibrated bearing, this frame's range).
        if (ODOMETRY_FUSION_ENABLED && odometryPoseValid && capturePose != null
                && Double.isFinite(rawDistanceIn)) {
            updateFieldTarget(fieldPointFromBearing(capturePose, bearingAtCaptureDeg, rawDistanceIn));
        }
    }

    /** Picks our alliance's upward CELL; a switch must repeat for several frames. */
    private List<LLResultTypes.FiducialResult> selectTargetClusterTags(
            List<LLResultTypes.FiducialResult> tags) {
        int firstId = alliance == Alliance.RED ? RED_SCORING_CLUSTER_FIRST_ID : BLUE_AUDIENCE_CLUSTER_FIRST_ID;
        int secondId = alliance == Alliance.RED ? RED_AUDIENCE_CLUSTER_FIRST_ID : BLUE_SCORING_CLUSTER_FIRST_ID;
        List<LLResultTypes.FiducialResult> first = new ArrayList<>();
        List<LLResultTypes.FiducialResult> second = new ArrayList<>();
        if (tags != null) {
            for (LLResultTypes.FiducialResult tag : tags) {
                int id = tag.getFiducialId();
                if (id >= firstId && id < firstId + 4) first.add(tag);
                if (id >= secondId && id < secondId + 4) second.add(tag);
            }
        }
        double firstRoll = averageRollDeg(first);
        double secondRoll = averageRollDeg(second);
        // The 3D pose roll tells the upward (scorable) CELL from the downward one.
        boolean firstUp = Math.abs(firstRoll) < 90.0;
        boolean secondUp = Math.abs(secondRoll) < 90.0;
        int chosenId;
        List<LLResultTypes.FiducialResult> chosen;
        double chosenRoll;
        if (firstUp && (!secondUp || first.size() > second.size()
                || (first.size() == second.size() && totalArea(first) >= totalArea(second)))) {
            chosenId = firstId; chosen = first; chosenRoll = firstRoll;
        } else if (secondUp) {
            chosenId = secondId; chosen = second; chosenRoll = secondRoll;
        } else {
            selectedClusterRollDeg = Double.NaN;
            clearPendingCluster();
            return new ArrayList<>();
        }

        if (selectedClusterFirstId != chosenId) {
            if (pendingClusterFirstId != chosenId) {
                pendingClusterFirstId = chosenId;
                pendingClusterFrames = 1;
            } else {
                pendingClusterFrames++;
            }
            if (pendingClusterFrames < CLUSTER_SWITCH_CONFIRM_FRAMES) {
                selectedClusterRollDeg = Double.NaN;
                return new ArrayList<>();
            }
            event(String.format(Locale.US, "CELL_SWITCH old=%d new=%d memory=%s",
                    selectedClusterFirstId, chosenId, fieldTargetValid ? "PRESERVED" : "EMPTY"));
            selectedClusterFirstId = chosenId;
            targetTicksInitialized = false;
            resetTargetMeasurements();
        }
        clearPendingCluster();
        selectedClusterRollDeg = chosenRoll;
        selectedTagId = Integer.MAX_VALUE;
        for (LLResultTypes.FiducialResult tag : chosen) {
            selectedTagId = Math.min(selectedTagId, tag.getFiducialId());
        }
        return chosen;
    }

    private static double averageRollDeg(List<LLResultTypes.FiducialResult> tags) {
        double sin = 0, cos = 0;
        int samples = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag.getTargetPoseCameraSpace() == null
                    || tag.getTargetPoseCameraSpace().getOrientation() == null) continue;
            double roll = Math.toRadians(tag.getTargetPoseCameraSpace().getOrientation()
                    .getRoll(AngleUnit.DEGREES));
            if (!Double.isFinite(roll)) continue;
            sin += Math.sin(roll);
            cos += Math.cos(roll);
            samples++;
        }
        return samples == 0 ? Double.NaN : Math.toDegrees(Math.atan2(sin, cos));
    }

    private static double totalArea(List<LLResultTypes.FiducialResult> tags) {
        double area = 0;
        for (LLResultTypes.FiducialResult tag : tags) area += Math.max(0, tag.getTargetArea());
        return area;
    }

    /**
     * Aims at the CELL opening, not at whichever tags happen to be visible: each tag's
     * lateral position (depth * tan(tx)) is shifted by its known offset from the opening.
     * Sets centerTxDeg, rawDistanceIn and the filtered shooter range.
     */
    private boolean solveClusterAim(List<LLResultTypes.FiducialResult> tags, double nowMs) {
        double sumTy = 0;
        for (LLResultTypes.FiducialResult tag : tags) sumTy += tag.getTargetYDegrees();
        double averageTyDeg = sumTy / tags.size();

        double pitchRad = Math.toRadians(CAMERA_UP_ANGLE_DEG);
        double tagAboveCameraIn = DEFAULT_TAG_HEIGHT_IN - CAMERA_HEIGHT_IN;
        double elevationDeg = CAMERA_UP_ANGLE_DEG + averageTyDeg;
        if (tagAboveCameraIn <= 0 || elevationDeg <= MIN_ELEVATION_DEG || elevationDeg >= 89.0) {
            rawDistanceIn = Double.NaN;
            return false;
        }
        double tagFloorForwardIn = tagAboveCameraIn / Math.tan(Math.toRadians(elevationDeg));
        // Optical (along the camera axis) depth of the tag plane.
        double rawDepthIn = tagFloorForwardIn * Math.cos(pitchRad) + tagAboveCameraIn * Math.sin(pitchRad);

        boolean reacquired = lastTargetSeenMs < 0 || nowMs - lastTargetSeenMs > HOLD_AFTER_TARGET_LOSS_MS;
        if (reacquired || !Double.isFinite(aimDepthIn)
                || Math.abs(rawDepthIn - aimDepthIn) > AIM_DEPTH_RESEED_DELTA_IN) {
            aimDepthIn = rawDepthIn;
        } else {
            double alpha = isRobotMoving() ? AIM_DEPTH_FILTER_ALPHA_MOVING : AIM_DEPTH_FILTER_ALPHA_STILL;
            aimDepthIn += alpha * (rawDepthIn - aimDepthIn);
        }
        double minDepthIn = AIM_POINT_FORWARD_OF_TAGS_IN + AIM_POINT_ABOVE_TAGS_IN + 1.0;
        if (aimDepthIn <= minDepthIn || rawDepthIn <= minDepthIn) {
            rawDistanceIn = Double.NaN;
            return false;
        }

        double aimLateralSum = 0, rawLateralSum = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            double tanTx = Math.tan(Math.toRadians(tag.getTargetXDegrees()));
            double tagXIn = CLUSTER_TAG_X_OFFSETS_IN[tag.getFiducialId() - selectedClusterFirstId];
            aimLateralSum += aimDepthIn * tanTx - tagXIn;
            rawLateralSum += rawDepthIn * tanTx - tagXIn;
        }
        double aimLateralIn = aimLateralSum / tags.size();
        double rawLateralIn = rawLateralSum / tags.size();

        // Project the opening's offset from the tags into the upward-pitched camera frame.
        double tagToOpeningDepthIn = AIM_POINT_FORWARD_OF_TAGS_IN * Math.cos(pitchRad)
                - AIM_POINT_ABOVE_TAGS_IN * Math.sin(pitchRad);
        centerTxDeg = Math.toDegrees(Math.atan2(aimLateralIn, aimDepthIn - tagToOpeningDepthIn));

        double openingVerticalIn = rawDepthIn * Math.tan(Math.toRadians(averageTyDeg))
                + AIM_POINT_FORWARD_OF_TAGS_IN * Math.sin(pitchRad)
                + AIM_POINT_ABOVE_TAGS_IN * Math.cos(pitchRad);
        double openingForwardIn = (rawDepthIn - tagToOpeningDepthIn) * Math.cos(pitchRad)
                - openingVerticalIn * Math.sin(pitchRad);
        rawDistanceIn = Math.hypot(openingForwardIn, rawLateralIn);

        if (rawDistanceIn > 0 && rawDistanceIn < MAX_DISTANCE_IN) {
            if (!distanceInitialized || reacquired) {
                filteredDistanceIn = rawDistanceIn;
                distanceInitialized = true;
            } else {
                filteredDistanceIn += DISTANCE_FILTER_ALPHA * (rawDistanceIn - filteredDistanceIn);
            }
        }
        return Double.isFinite(centerTxDeg);
    }

    private void updateVisibleTagText(List<LLResultTypes.FiducialResult> tags) {
        StringBuilder ids = new StringBuilder();
        if (tags != null) {
            for (LLResultTypes.FiducialResult tag : tags) {
                if (tag.getFiducialId() < 30 || tag.getFiducialId() > 45) continue;
                if (ids.length() > 0) ids.append(", ");
                ids.append(tag.getFiducialId());
            }
        }
        visibleTagIds = ids.length() == 0 ? "none" : ids.toString();
    }

    private void clearPendingCluster() {
        pendingClusterFirstId = -1;
        pendingClusterFrames = 0;
    }

    /** Clears the image solution and range; the field memory is kept unless cleared separately. */
    private void resetTargetMeasurements() {
        targetVisible = false;
        lastFrameTimestamp = Double.NaN;
        lastTargetSeenMs = -1;
        visionTargetTicks = Double.NaN;
        aimDepthIn = Double.NaN;
        rawDistanceIn = Double.NaN;
        distanceInitialized = false;
        lastRobotBearingDeg = Double.NaN;
        stableAimFrames = 0;
        lastStableVisionMs = -1;
        fusPendingFrames = 0;
        aimReady = false;
    }

    /** Equal-and-opposite left/right scale, folded back to zero behind +/-90 deg. */
    private double calibratedAimBearingDeg(double rawBearingDeg) {
        double wrapped = wrapDeg(rawBearingDeg);
        double mirrored = Math.copySign(Math.min(Math.abs(wrapped), 180.0 - Math.abs(wrapped)), wrapped);
        return rawBearingDeg + (AIM_ANGLE_SCALE - 1.0) * mirrored + getTotalAimOffsetDeg();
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
        if (!(bd[1] >= 1.0 && bd[1] <= MAX_DISTANCE_IN)) {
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
                || (trackingState == TrackingState.HOLD && pendingClusterFrames == 0
                && isBriefDropout(nowMs) && recentLock);
        boolean settled = Math.abs(controlTargetTicks - ticks) <= READY_POSITION_TOL_TICKS
                && Math.abs(filteredMotorVelocityTps) <= READY_MAX_VELOCITY_TPS;
        boolean wasReady = aimReady;
        aimReady = autoAimEnabled && sourceOk && settled && !targetClamped;
        if (aimReady && !wasReady) {
            event(String.format(Locale.US, "AIM_READY ticks=%d err=%+.2fdeg dist=%.1f",
                    ticks, lastVisionErrorDeg, filteredDistanceIn));
        } else if (!aimReady && wasReady) {
            event(String.format(Locale.US, "AIM_LOST visible=%s visErr=%+.2f posErr=%+.1f vel=%+.0f",
                    targetVisible, lastVisionErrorDeg, controlTargetTicks - ticks, filteredMotorVelocityTps));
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
    }

    private void event(String message) {
        if (rec != null) rec.event(message);
    }

    private void emitTransitionEvents(double nowMs, int ticks) {
        if (targetVisible != lastVisibleForEvents) {
            lastVisibleForEvents = targetVisible;
            event("TARGET_" + (targetVisible ? "ACQUIRED tags=" + visibleTagIds : "LOST"));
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
        m.put("turret.APRILTAG_PIPELINE", String.valueOf(APRILTAG_PIPELINE));
        m.put("turret.TICKS_PER_DEGREE", String.valueOf(TICKS_PER_DEGREE));
        m.put("turret.MIN_TURRET_TICKS", String.valueOf(MIN_TURRET_TICKS));
        m.put("turret.MAX_TURRET_TICKS", String.valueOf(MAX_TURRET_TICKS));
        m.put("turret.AIM_ANGLE_SCALE", String.valueOf(AIM_ANGLE_SCALE));
        m.put("turret.AIM_OFFSET_DEG", String.valueOf(AIM_OFFSET_DEG));
        m.put("turret.CAMERA_HEIGHT_IN", String.valueOf(CAMERA_HEIGHT_IN));
        m.put("turret.CAMERA_UP_ANGLE_DEG", String.valueOf(CAMERA_UP_ANGLE_DEG));
        m.put("turret.DEFAULT_TAG_HEIGHT_IN", String.valueOf(DEFAULT_TAG_HEIGHT_IN));
        m.put("turret.POSITION_KP", String.valueOf(POSITION_KP));
        m.put("turret.VELOCITY_KD", String.valueOf(VELOCITY_KD));
        m.put("turret.STATIC_FRICTION_POWER", String.valueOf(STATIC_FRICTION_POWER));
        m.put("turret.POSITION_TOLERANCE_TICKS", String.valueOf(POSITION_TOLERANCE_TICKS));
        m.put("turret.MOTOR_VELOCITY_FILTER_ALPHA", String.valueOf(MOTOR_VELOCITY_FILTER_ALPHA));
        m.put("turret.AIM_TOLERANCE_DEG", String.valueOf(AIM_TOLERANCE_DEG));
        m.put("turret.VISUAL_READY_MAX_AGE_MS", String.valueOf(VISUAL_READY_MAX_AGE_MS));
        m.put("turret.DISTANCE_FILTER_ALPHA", String.valueOf(DISTANCE_FILTER_ALPHA));
        m.put("turret.ODOMETRY_FUSION_ENABLED", String.valueOf(ODOMETRY_FUSION_ENABLED));
        m.put("turret.FIELD_TARGET_FILTER_ALPHA", String.valueOf(FIELD_TARGET_FILTER_ALPHA));
        m.put("turret.FUSION_REJECT_IN", String.valueOf(FUSION_REJECT_IN));
        m.put("turret.MAX_TARGET_RATE_DEG_PER_SEC", String.valueOf(MAX_TARGET_RATE_DEG_PER_SEC));
        m.put("turret.TURRET_PIVOT_FORWARD_IN", String.valueOf(OdometryConfig.TURRET_PIVOT_FORWARD_IN));
        m.put("turret.TURRET_PIVOT_LEFT_IN", String.valueOf(OdometryConfig.TURRET_PIVOT_LEFT_IN));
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

        r.put("vis_pipeline", reportedVisionPipeline);
        r.put("vis_pipeline_ready", visionPipelineReady);
        r.put("vis_visible", targetVisible);
        r.put("vis_tags", visibleTagCount);
        r.put("vis_selected_tag_id", selectedTagId);
        r.put("vis_selected_cluster_id", selectedClusterFirstId);
        r.put("vis_cluster_roll_deg", selectedClusterRollDeg);
        r.put("cluster_pending_frames", pendingClusterFrames);
        r.put("vis_new_frame", newFrameThisLoop);
        r.put("vis_frames_total", framesTotal);
        r.put("vis_frame_interval_ms", frameIntervalMs);
        r.put("vis_total_lat_ms", lastLatencyMs);
        r.put("vis_raw_tx", centerTxDeg);
        r.put("vis_err_deg", lastVisionErrorDeg);
        r.put("vis_ticks_at_capture", ticksAtCapture);
        r.put("vis_robot_move_deg", robotTurnSinceCaptureDeg);
        r.put("vis_measured_target_ticks", visionTargetTicks);
        r.put("vis_stable_frames", stableAimFrames);
        r.put("vis_aim_depth_in", aimDepthIn);
        r.put("vis_dist_raw_in", rawDistanceIn);
        r.put("vis_dist_in", distanceInitialized ? filteredDistanceIn : Double.NaN);
        r.put("aim_total_offset_deg", getTotalAimOffsetDeg());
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
        r.put("fus_resid_deg", newFrameThisLoop ? fusResidDeg : Double.NaN);
        r.put("fus_resid_in", newFrameThisLoop ? fusResidIn : Double.NaN);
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

    public boolean hasTarget() { return targetVisible; }
    public boolean hasDistance() { return distanceInitialized; }
    /** Range for the shooter RPM table; holds the last target-tag range while tags are hidden. */
    public double getShooterDistanceIn() { return filteredDistanceIn; }
    public double getDistanceIn() { return filteredDistanceIn; }
    public double getRawDistanceIn() { return rawDistanceIn; }
    public boolean isAimReady() { return aimReady; }
    public boolean hasHardLimitFault() { return hardLimitFault; }
    public boolean isTargetClamped() { return targetClamped; }
    public Alliance getAlliance() { return alliance; }
    public int getSelectedTagId() { return selectedTagId; }
    public int getSelectedClusterFirstId() { return selectedClusterFirstId; }
    public double getSelectedClusterRollDeg() { return selectedClusterRollDeg; }
    public String getVisibleTagIds() { return visibleTagIds; }
    public TrackingState getTrackingState() { return trackingState; }
    public String getTrackingStateReason() { return trackingStateReason; }
    public boolean isOdometryTrackingActive() { return trackingState == TrackingState.ODOMETRY; }
    public boolean isOdometryPoseValid() { return odometryPoseValid; }
    public boolean hasFieldTargetMemory() { return fieldTargetValid; }
    public double getFieldTargetXIn() { return fieldTargetValid ? fieldTargetXIn : Double.NaN; }
    public double getFieldTargetYIn() { return fieldTargetValid ? fieldTargetYIn : Double.NaN; }
    public double getFilteredTxDeg() { return centerTxDeg; }
    public double getLastVisionErrorDeg() { return lastVisionErrorDeg; }
    public double getTotalAimOffsetDeg() { return AIM_OFFSET_DEG + runtimeAimTrimDeg; }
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
    public String getSelectedClusterName() {
        switch (selectedClusterFirstId) {
            case RED_SCORING_CLUSTER_FIRST_ID: return "RED SCORING";
            case RED_AUDIENCE_CLUSTER_FIRST_ID: return "RED AUDIENCE";
            case BLUE_AUDIENCE_CLUSTER_FIRST_ID: return "BLUE AUDIENCE";
            case BLUE_SCORING_CLUSTER_FIRST_ID: return "BLUE SCORING";
            default: return "NONE";
        }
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
