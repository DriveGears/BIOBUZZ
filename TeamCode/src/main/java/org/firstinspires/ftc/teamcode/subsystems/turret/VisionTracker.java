package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.AIM_DIRECTION_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.AIM_TOLERANCE_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.APRILTAG_PIPELINE;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.LATENCY_COMPENSATION_ENABLED;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_RESULT_AGE_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_BEARING_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_FUSION_ENABLED;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TICKS_PER_DEGREE;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TX_MEDIAN_WINDOW;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.teamcode.hardware.OdometryConfig;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

import java.util.List;

/**
 * One Limelight frame per loop: pick the target CELL, compute its bearing at
 * capture time, feed the range filter, fusion and landmarks, and produce the
 * live-vision turret target in ticks.
 */
public final class VisionTracker {
    private static final double EXTRA_LATENCY_MS = 10.0;

    private final TurretParts p;
    private final double[] txHistory = new double[TX_MEDIAN_WINDOW];

    private String visibleTagIds = "none";
    private int visibleTagCount;
    private int allVisibleTagCount;
    private int visibleTagMask;
    private int visibleClusterCount;
    private double lastFrameTimestamp = -1;
    private double lastTargetSeenMs = -1;
    private int txHistoryCount;
    private double filteredTxDeg;
    private double lastRobotBearingDeg = Double.NaN;
    private boolean targetVisible;
    private OdometryShotRange.Observation shotRangeObservation;
    /** Direct frame and fused field target currently agree, so prediction is safe. */
    private boolean directVisionFusionTrusted;
    private int stableAimFrames;
    private double lastVisionErrorDeg;
    private double lastLatencyMs;
    /** Latest complete vision solution, kept separate from the active command source. */
    private double visionTargetTicks = Double.NaN;
    private double visionSolutionTimeMs = -1;
    private double visionSolutionBearingDeg = Double.NaN;
    private boolean newFrameThisLoop;
    private final TagAngleLog tagAngleLog = new TagAngleLog();
    // Vision robot pose (decision 0004): logging only, nothing steers from it yet.
    private static final int MAX_POSE_TAGS = 8;
    private final int[] poseIds = new int[MAX_POSE_TAGS];
    private final double[] poseTx = new double[MAX_POSE_TAGS];
    private final double[] poseTy = new double[MAX_POSE_TAGS];
    private VisionPoseEstimator.Result visionPose = VisionPoseEstimator.Result.NONE;
    private double[] visionPoseOdo;
    // Each HIVE's tip state, measured from a cluster's outer tags (null until first seen).
    private HiveTagMap.HiveState redHiveState, blueHiveState;
    private double refBiasX = Double.NaN, refBiasY = Double.NaN;
    private long framesTotal;
    private double lastFrameWallMs = -1;
    private double frameIntervalMs;
    private double dbgStaleness, dbgCaptureLat, dbgTargetingLat, dbgPipelineLat;
    private double dbgRawTxDeg, dbgTicksAtCapture, dbgTurretMoveDeg, dbgGain, dbgMeasuredTargetTicks;
    private double dbgRobotMoveDeg;
    private double dbgRawBearingDeg, dbgCalibratedBearingDeg;

    public VisionTracker(TurretParts parts) {
        this.p = parts;
    }

    public void update(double nowMs, int currentTicks) {
        shotRangeObservation = null;
        newFrameThisLoop = false;
        tagAngleLog.clear();
        visionPose = VisionPoseEstimator.Result.NONE;
        visionPoseOdo = null;
        double targetAgeBeforeFrameMs = lastTargetSeenMs < 0
                ? Double.POSITIVE_INFINITY : nowMs - lastTargetSeenMs;
        LLResult result = p.limelight.getLatestResult();
        p.pipeline.check(result);
        boolean fresh = result != null && result.isValid()
                && result.getStaleness() >= 0
                && result.getStaleness() < MAX_RESULT_AGE_MS
                && result.getPipelineIndex() == APRILTAG_PIPELINE;

        List<LLResultTypes.FiducialResult> tags = fresh ? result.getFiducialResults() : null;
        updateVisibleTagText(tags);
        double resultTimestamp = result == null ? Double.NaN : result.getTimestamp();
        List<ClusterCandidate> candidates = ClusterCandidate.fromTags(tags);
        visibleClusterCount = candidates.size();
        List<LLResultTypes.FiducialResult> clusterTags = p.selector.select(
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
            p.aimCalculator.markGeometryInvalid();
            stableAimFrames = 0;
            p.landmarks.deactivateIfStale(nowMs);
            return;
        }

        double frameTimestamp = resultTimestamp;
        if (frameTimestamp == lastFrameTimestamp) {
            targetVisible = targetVisible && p.aimCalculator.isGeometryValid();
            if (!targetVisible) visibleTagCount = 0;
            return;
        }
        lastFrameTimestamp = frameTimestamp;
        newFrameThisLoop = true;
        tagAngleLog.record(tags);
        framesTotal++;
        if (lastFrameWallMs >= 0) frameIntervalMs = nowMs - lastFrameWallMs;
        lastFrameWallMs = nowMs;

        lastLatencyMs = result.getStaleness() + result.getCaptureLatency()
                + result.getTargetingLatency() + EXTRA_LATENCY_MS;
        double captureTimeMs = nowMs - lastLatencyMs;
        double ticksAtCapture = p.encoderHistory.ticksAt(captureTimeMs);
        dbgTicksAtCapture = ticksAtCapture;
        updateVisionPose(tags, captureTimeMs, ticksAtCapture);

        if (!targetVisible) {
            directVisionFusionTrusted = false;
            p.aimCalculator.markGeometryInvalid();
            stableAimFrames = 0;
            if (p.selector.getPendingFrames() == 0) {
                p.landmarks.updateFusion(nowMs, captureTimeMs, ticksAtCapture,
                        candidates, p.selector.getSelectedFirstId());
            } else {
                p.landmarks.deactivate();
            }
            return;
        }

        p.landmarks.onTargetVisible();
        ClusterAim clusterAim = p.aimCalculator.calculate(
                clusterTags, p.selector.getSelectedFirstId(), true, p.motion.isStopped());
        if (!Double.isFinite(clusterAim.txDeg)) {
            targetVisible = false;
            visibleTagCount = 0;
            directVisionFusionTrusted = false;
            stableAimFrames = 0;
            return;
        }
        lastTargetSeenMs = nowMs;
        dbgRawTxDeg = clusterAim.txDeg;
        filteredTxDeg = TurretMath.addAndMedian(txHistory, txHistoryCount, clusterAim.txDeg);
        txHistoryCount = Math.min(txHistoryCount + 1, txHistory.length);
        updateDistance(clusterAim.averageTyDeg, p.selector.getSelectedTagId(),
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
        double[] capturePose = p.odometry.poseAt(captureTimeMs);
        if (ODOMETRY_FUSION_ENABLED && LATENCY_COMPENSATION_ENABLED
                && p.odometry.isPoseValid() && capturePose != null) {
            dbgRobotMoveDeg = -ODOMETRY_BEARING_SIGN * TurretMath.wrapDeg(
                    Math.toDegrees(p.odometry.getFieldHeadingRad() - capturePose[2]));
        }
        // Field tracking and shooter RPM deliberately use different filtering.
        // Fusion receives the current selected target-tag range, then applies its
        // own field-space residual + multi-frame confirmation. Reusing the heavily
        // protected RPM range here once left the anchor at 214 in while the live
        // target was 40-80 in away, so crossing the hive did not turn the turret
        // toward the same physical point. RPM still uses the filtered range only.
        double fusionDistanceIn = p.distance.getRawIn();
        p.bankAim.updateCorrectionForDistance(p.distance.getFilteredIn());
        double calibratedBearingNowDeg = p.aimCalibration.calibratedBearingDeg(
                bearingAtCaptureDeg + dbgRobotMoveDeg)
                + p.bankAim.getCorrectionDeg();
        dbgRawBearingDeg = bearingAtCaptureDeg;
        dbgCalibratedBearingDeg = calibratedBearingNowDeg;
        lastRobotBearingDeg = bearingAtCaptureDeg;
        // Fusion must remember the physical hive center, not whichever edge is
        // currently selected for the shot. The edge correction is added later.
        // A feeding ball can briefly shake the camera or cover part of a tag.
        // Keep predicting from the last trusted field point during that window.
        if (!p.distance.isFrozenAfterShot()) {
            double[] targetMeasurement = p.fusion.fieldMeasurementFromFrame(
                    captureTimeMs, bearingAtCaptureDeg, fusionDistanceIn);
            boolean accepted = p.fusion.updateFromFieldMeasurement(
                    nowMs, targetMeasurement, "target");
            directVisionFusionTrusted = accepted;
            if (accepted) {
                double[] rawCapturePose = p.odometry.rawPoseAt(captureTimeMs);
                if (rawCapturePose != null) {
                    double[] rangeTarget = TurretMath.fieldPointFromBearing(
                            rawCapturePose, bearingAtCaptureDeg, fusionDistanceIn);
                    shotRangeObservation = new OdometryShotRange.Observation(captureTimeMs,
                            p.selector.getSelectedFirstId(), rangeTarget[0], rangeTarget[1]);
                }
                p.landmarks.learnLinks(nowMs, captureTimeMs, ticksAtCapture,
                        targetMeasurement, candidates, p.selector.getSelectedFirstId());
            }
        } else {
            // A feed can shake/occlude the image; keep using the last trusted
            // field target rather than accepting the disturbed direct frame.
            directVisionFusionTrusted = p.fusion.isValid() && p.odometry.isPoseValid();
        }

        // Convert the raw target bearing into the calibrated shooter bearing. Expressing
        // the error against the CURRENT turret position also performs latency compensation:
        // at scale 1.0 this is exactly horizontalError + turretMovement.
        double physicalTurretBearingNowDeg = currentTicks
                / (AIM_DIRECTION_SIGN * TICKS_PER_DEGREE);
        lastVisionErrorDeg = TurretMath.wrapDeg(calibratedBearingNowDeg
                - physicalTurretBearingNowDeg);
        stableAimFrames = Math.abs(lastVisionErrorDeg) <= AIM_TOLERANCE_DEG
                ? stableAimFrames + 1 : 0;

        double measuredTargetTicks = currentTicks
                + AIM_DIRECTION_SIGN * lastVisionErrorDeg * TICKS_PER_DEGREE;
        dbgMeasuredTargetTicks = measuredTargetTicks;
        p.fusion.noteVisionTargetTicks(measuredTargetTicks);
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
            measuredDistanceIn = TagGeometry.estimateTagFloorForwardFromTy(
                    targetYDegrees, tagId, p.selector.getSelectedFirstId());
        }
        p.distance.update(measuredDistanceIn, p.motion.isStopped(), targetAgeBeforeFrameMs);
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

    /** Forget frame history and the last solution (new target, re-zero, auto-aim toggle). */
    public void resetMeasurements() {
        shotRangeObservation = null;
        lastFrameTimestamp = -1;
        visionTargetTicks = Double.NaN;
        visionSolutionTimeMs = -1;
        visionSolutionBearingDeg = Double.NaN;
        txHistoryCount = 0;
        lastRobotBearingDeg = Double.NaN;
        stableAimFrames = 0;
    }

    /** Alliance changed: no target is visible until the next frame says so. */
    public void clearTarget() {
        shotRangeObservation = null;
        targetVisible = false;
        directVisionFusionTrusted = false;
    }

    public void resetStableFrames() {
        stableAimFrames = 0;
    }

    public OdometryShotRange.Observation getShotRangeObservation() { return shotRangeObservation; }
    public boolean isTargetVisible() { return targetVisible; }
    public boolean isDirectVisionFusionTrusted() { return directVisionFusionTrusted; }
    public String getVisibleTagIds() { return visibleTagIds; }
    public int getVisibleTagCount() { return visibleTagCount; }
    public int getAllVisibleTagCount() { return allVisibleTagCount; }
    public int getVisibleTagMask() { return visibleTagMask; }
    public int getVisibleClusterCount() { return visibleClusterCount; }
    public double getLastTargetSeenMs() { return lastTargetSeenMs; }
    public double getFilteredTxDeg() { return filteredTxDeg; }
    public double getLastRobotBearingDeg() { return lastRobotBearingDeg; }
    public int getStableAimFrames() { return stableAimFrames; }
    public double getLastVisionErrorDeg() { return lastVisionErrorDeg; }
    public double getLastLatencyMs() { return lastLatencyMs; }
    public double getVisionTargetTicks() { return visionTargetTicks; }
    public double getVisionSolutionTimeMs() { return visionSolutionTimeMs; }
    public double getVisionSolutionBearingDeg() { return visionSolutionBearingDeg; }
    public boolean isNewFrameThisLoop() { return newFrameThisLoop; }
    public TagAngleLog getTagAngleLog() { return tagAngleLog; }
    /** This loop's vision pose; NONE on loops without a new frame. */
    public VisionPoseEstimator.Result getVisionPose() { return visionPose; }
    /** Odometry {x, y, heading rad} at the frame's capture time, or null. */
    public double[] getVisionPoseOdometry() { return visionPoseOdo; }

    /** Fused correction (fused = odometry + bias), used only to pick an unknown HIVE state. */
    public void setReferenceBias(double biasX, double biasY) {
        refBiasX = biasX;
        refBiasY = biasY;
    }
    public HiveTagMap.HiveState getRedHiveState() { return redHiveState; }
    public HiveTagMap.HiveState getBlueHiveState() { return blueHiveState; }

    private void updateHiveStates(int n) {
        for (int first = 30; first <= 42; first += 4) {
            int a = -1, b = -1;
            for (int i = 0; i < n; i++) {
                if (poseIds[i] == first) a = i;
                if (poseIds[i] == first + 3) b = i;
            }
            if (a < 0 || b < 0) continue;
            Boolean raised = VisionPoseEstimator.raisedFromOuterTags(poseTx[a], poseTy[a],
                    poseTx[b], poseTy[b], turretSubsystem.CAMERA_HEIGHT_IN,
                    turretSubsystem.CAMERA_UP_ANGLE_DEG);
            if (raised == null) continue;
            HiveTagMap.HiveState state = VisionPoseEstimator.stateFor(first, raised);
            if (HiveTagMap.isRedTag(first)) redHiveState = state;
            else blueHiveState = state;
        }
    }

    private void updateVisionPose(List<LLResultTypes.FiducialResult> tags,
                                  double captureTimeMs, double ticksAtCapture) {
        if (tags == null || tags.isEmpty() || !p.odometry.isPoseValid()) return;
        double[] odo = p.odometry.rawPoseAt(captureTimeMs);   // raw: the filter must not see its own output
        if (odo == null) return;
        int n = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            if (n >= MAX_POSE_TAGS) break;
            poseIds[n] = tag.getFiducialId();
            poseTx[n] = TagGeometry.correctedTargetXDegrees(tag);
            poseTy[n] = TagGeometry.correctedTargetYDegrees(tag);
            n++;
        }
        visionPoseOdo = odo;
        updateHiveStates(n);
        visionPose = VisionPoseEstimator.estimate(redHiveState, blueHiveState,
                poseIds, poseTx, poseTy, n,
                ticksAtCapture / (AIM_DIRECTION_SIGN * TICKS_PER_DEGREE), odo,
                odo[0] + refBiasX, odo[1] + refBiasY,
                turretSubsystem.CAMERA_HEIGHT_IN, turretSubsystem.CAMERA_UP_ANGLE_DEG,
                OdometryConfig.TURRET_PIVOT_FORWARD_IN, OdometryConfig.TURRET_PIVOT_LEFT_IN);
    }
    public long getFramesTotal() { return framesTotal; }
    public double getFrameIntervalMs() { return frameIntervalMs; }
    public double getStalenessMs() { return dbgStaleness; }
    public double getCaptureLatencyMs() { return dbgCaptureLat; }
    public double getTargetingLatencyMs() { return dbgTargetingLat; }
    public double getRawTxDeg() { return dbgRawTxDeg; }
    public double getTicksAtCapture() { return dbgTicksAtCapture; }
    public double getTurretMoveDeg() { return dbgTurretMoveDeg; }
    public double getRobotMoveDeg() { return dbgRobotMoveDeg; }
    public double getGain() { return dbgGain; }
    public double getMeasuredTargetTicks() { return dbgMeasuredTargetTicks; }
    public double getRawBearingDeg() { return dbgRawBearingDeg; }
    public double getCalibratedBearingDeg() { return dbgCalibratedBearingDeg; }
}
