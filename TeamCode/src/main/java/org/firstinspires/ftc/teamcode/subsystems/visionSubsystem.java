package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.hardware.Hardware;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Limelight AprilTag vision: finds our alliance's upward CELL and measures the angle
 * and range to its opening. Owned and updated by turretSubsystem, which adds the
 * turret angle and odometry to turn this into an aim setpoint.
 */
@Config
public class visionSubsystem {

    public static final int APRILTAG_PIPELINE = 1;

    /** First AprilTag ID in each four-tag CELL cluster. */
    public static final int RED_SCORING_CLUSTER_FIRST_ID = 30;
    public static final int RED_AUDIENCE_CLUSTER_FIRST_ID = 34;
    public static final int BLUE_AUDIENCE_CLUSTER_FIRST_ID = 38;
    public static final int BLUE_SCORING_CLUSTER_FIRST_ID = 42;

    /** Limelight geometry; pitch is positive UP from horizontal. */
    public static double CAMERA_HEIGHT_IN = 15.0;
    public static double DEFAULT_TAG_HEIGHT_IN = 50.9;
    public static double CAMERA_UP_ANGLE_DEG = 35;

    /** Official BIOBUZZ tag X offsets from the CELL opening, ordered by increasing tag ID. */
    private static final double[] CLUSTER_TAG_X_OFFSETS_IN = {-6.50, -2.75, 2.75, 6.50};
    /** Official SDK offsets: the opening is this far toward the robot from, and above, the tags. */
    private static final double AIM_POINT_FORWARD_OF_TAGS_IN = 7.1874;
    private static final double AIM_POINT_ABOVE_TAGS_IN = 5.622;

    private static final long MAX_RESULT_AGE_MS = 120;
    /** Longer than this without the target = old range/depth no longer applies. */
    private static final long HOLD_AFTER_TARGET_LOSS_MS = 350;
    private static final double MIN_ELEVATION_DEG = 2.0;
    /** About the 204 in field diagonal plus margin. */
    public static final double MAX_DISTANCE_IN = 230.0;
    /** Range for the shooter RPM table. */
    private static final double DISTANCE_FILTER_ALPHA = 0.25;
    /** Ty depth is noisy; filter the copy used for left/right aim harder while still. */
    private static final double AIM_DEPTH_FILTER_ALPHA_STILL = 0.12;
    private static final double AIM_DEPTH_FILTER_ALPHA_MOVING = 0.65;
    private static final double AIM_DEPTH_RESEED_DELTA_IN = 36.0;
    /** A single wrong frame must not switch which CELL we shoot at. */
    private static final int CLUSTER_SWITCH_CONFIRM_FRAMES = 3;
    private static final double EXTRA_LATENCY_MS = 10.0;
    /** A face turned further than this from the camera is a bad pose solve, not a real view. */
    private static final double MAX_FACE_YAW_DEG = 75.0;

    private final Hardware robot;
    private final boolean pipelineSwitchAccepted;
    private FlightRecorder rec;

    private turretSubsystem.Alliance alliance = turretSubsystem.Alliance.BLUE;
    private int reportedVisionPipeline = -1;
    private boolean visionPipelineReady;
    private double lastFrameTimestamp = Double.NaN;
    private double lastFrameWallMs = -1;
    private double frameIntervalMs;
    private long framesTotal;
    private boolean newFrameThisLoop;
    private boolean newTargetFrame;
    private boolean clusterSwitchedThisLoop;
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
    private double faceYawDeg = Double.NaN;

    public visionSubsystem(Hardware robot) {
        this.robot = robot;
        pipelineSwitchAccepted = robot.limelight.pipelineSwitch(APRILTAG_PIPELINE);
        robot.limelight.setPollRateHz(100);
        robot.limelight.start();
    }

    public void setRecorder(FlightRecorder recorder) {
        this.rec = recorder;
    }

    private void event(String message) {
        if (rec != null) rec.event(message);
    }

    public void setAlliance(turretSubsystem.Alliance alliance) {
        if (alliance == null || this.alliance == alliance) return;
        this.alliance = alliance;
        selectedClusterFirstId = -1;
        clearPendingCluster();
        resetMeasurements();
    }

    public void stop() {
        robot.limelight.stop();
    }

    // ========================= PIPELINE =========================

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

    // ========================= LOOP =========================

    /**
     * Call once per loop with the turret's clock. robotMoving picks how hard the aim
     * depth is filtered. After this, isNewTargetFrame() says whether a fresh solution
     * for our CELL arrived this loop.
     */
    public void update(double nowMs, boolean robotMoving) {
        newFrameThisLoop = false;
        newTargetFrame = false;
        clusterSwitchedThisLoop = false;
        LLResult result = robot.limelight.getLatestResult();
        checkVisionPipeline(result);
        boolean fresh = result != null && result.isValid()
                && result.getStaleness() >= 0 && result.getStaleness() < MAX_RESULT_AGE_MS
                && result.getPipelineIndex() == APRILTAG_PIPELINE;
        if (!fresh) {
            targetVisible = false;
            visibleTagCount = 0;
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
        if (clusterTags.isEmpty() || !solveClusterAim(clusterTags, nowMs, robotMoving)) {
            targetVisible = false;
            return;
        }
        targetVisible = true;
        newTargetFrame = true;
        lastTargetSeenMs = nowMs;
        lastLatencyMs = result.getStaleness() + result.getCaptureLatency()
                + result.getTargetingLatency() + EXTRA_LATENCY_MS;
    }

    /** Picks our alliance's upward CELL; a switch must repeat for several frames. */
    private List<LLResultTypes.FiducialResult> selectTargetClusterTags(
            List<LLResultTypes.FiducialResult> tags) {
        boolean red = alliance == turretSubsystem.Alliance.RED;
        int firstId = red ? RED_SCORING_CLUSTER_FIRST_ID : BLUE_AUDIENCE_CLUSTER_FIRST_ID;
        int secondId = red ? RED_AUDIENCE_CLUSTER_FIRST_ID : BLUE_SCORING_CLUSTER_FIRST_ID;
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
            event(String.format(Locale.US, "CELL_SWITCH old=%d new=%d", selectedClusterFirstId, chosenId));
            selectedClusterFirstId = chosenId;
            clusterSwitchedThisLoop = true;
            resetMeasurements();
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
    private boolean solveClusterAim(List<LLResultTypes.FiducialResult> tags, double nowMs,
                                    boolean robotMoving) {
        faceYawDeg = Double.NaN;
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
            double alpha = robotMoving ? AIM_DEPTH_FILTER_ALPHA_MOVING : AIM_DEPTH_FILTER_ALPHA_STILL;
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
        faceYawDeg = measureFaceYawDeg(tags, pitchRad, selectedClusterFirstId);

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

    /**
     * How far the CELL face is turned from square to the camera, deg, from the tags' 3D
     * positions along the face (Limelight camera space: x right, y down, z out). Fits the
     * level-plane tag positions against their known offsets along the face, so it needs
     * two or more tags. Positive = the higher-ID end of the face is farther away. NaN if
     * there aren't enough tags or the solve is implausible.
     */
    private static double measureFaceYawDeg(List<LLResultTypes.FiducialResult> tags,
                                            double pitchRad, int firstId) {
        int n = 0;
        double sumOff = 0, sumX = 0, sumZ = 0;
        double[] off = new double[tags.size()], x = new double[tags.size()], z = new double[tags.size()];
        for (LLResultTypes.FiducialResult tag : tags) {
            if (tag.getTargetPoseCameraSpace() == null
                    || tag.getTargetPoseCameraSpace().getPosition() == null) continue;
            Position p = tag.getTargetPoseCameraSpace().getPosition();
            // Undo the camera's upward pitch so z is level forward distance.
            double level = p.z * Math.cos(pitchRad) + p.y * Math.sin(pitchRad);
            if (!Double.isFinite(p.x) || !Double.isFinite(level) || level <= 0) continue;
            off[n] = CLUSTER_TAG_X_OFFSETS_IN[tag.getFiducialId() - firstId];
            x[n] = p.x;
            z[n] = level;
            sumOff += off[n];
            sumX += x[n];
            sumZ += z[n];
            n++;
        }
        if (n < 2) return Double.NaN;
        double meanOff = sumOff / n, meanX = sumX / n, meanZ = sumZ / n;
        double sOO = 0, sOX = 0, sOZ = 0;
        for (int i = 0; i < n; i++) {
            double d = off[i] - meanOff;
            sOO += d * d;
            sOX += d * (x[i] - meanX);
            sOZ += d * (z[i] - meanZ);
        }
        // Higher IDs sit to the right when viewed from the front, so sOX must be positive.
        if (sOO <= 0 || sOX <= 0) return Double.NaN;
        double yawDeg = Math.toDegrees(Math.atan2(sOZ, sOX));
        return Math.abs(yawDeg) <= MAX_FACE_YAW_DEG ? yawDeg : Double.NaN;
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

    /** Clears the image solution and range (not the selected CELL). */
    public void resetMeasurements() {
        targetVisible = false;
        lastFrameTimestamp = Double.NaN;
        lastTargetSeenMs = -1;
        aimDepthIn = Double.NaN;
        rawDistanceIn = Double.NaN;
        distanceInitialized = false;
        faceYawDeg = Double.NaN;
    }

    // ========================= LOGGING =========================

    public static java.util.Map<String, String> configSnapshot() {
        java.util.Map<String, String> m = new java.util.LinkedHashMap<>();
        m.put("vision.APRILTAG_PIPELINE", String.valueOf(APRILTAG_PIPELINE));
        m.put("vision.CAMERA_HEIGHT_IN", String.valueOf(CAMERA_HEIGHT_IN));
        m.put("vision.CAMERA_UP_ANGLE_DEG", String.valueOf(CAMERA_UP_ANGLE_DEG));
        m.put("vision.DEFAULT_TAG_HEIGHT_IN", String.valueOf(DEFAULT_TAG_HEIGHT_IN));
        m.put("vision.DISTANCE_FILTER_ALPHA", String.valueOf(DISTANCE_FILTER_ALPHA));
        m.put("vision.AIM_DEPTH_FILTER_ALPHA_STILL", String.valueOf(AIM_DEPTH_FILTER_ALPHA_STILL));
        m.put("vision.AIM_DEPTH_FILTER_ALPHA_MOVING", String.valueOf(AIM_DEPTH_FILTER_ALPHA_MOVING));
        m.put("vision.CLUSTER_SWITCH_CONFIRM_FRAMES", String.valueOf(CLUSTER_SWITCH_CONFIRM_FRAMES));
        return m;
    }

    /** vis_* column names match clean-v33 so the analyzers still work. */
    public void logTo(FlightRecorder r) {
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
        r.put("vis_aim_depth_in", aimDepthIn);
        r.put("vis_dist_raw_in", rawDistanceIn);
        r.put("vis_dist_in", distanceInitialized ? filteredDistanceIn : Double.NaN);
        r.put("vis_face_yaw_deg", faceYawDeg);
    }

    // ========================= GETTERS =========================

    public boolean hasTarget() { return targetVisible; }
    /** True only on the loop a new solution for our CELL arrived. */
    public boolean isNewTargetFrame() { return newTargetFrame; }
    public boolean isNewFrame() { return newFrameThisLoop; }
    /** True on the loop the selected CELL changed; dependent state should reset. */
    public boolean didSwitchCluster() { return clusterSwitchedThisLoop; }
    public boolean isConfirmingClusterSwitch() { return pendingClusterFrames > 0; }
    /** Seen within the last frame-age window (one missed frame or less). */
    public boolean isBriefDropout(double nowMs) {
        return lastTargetSeenMs >= 0 && nowMs - lastTargetSeenMs <= MAX_RESULT_AGE_MS;
    }
    /** Camera-relative angle to the CELL opening, deg, positive right. */
    public double getCenterTxDeg() { return centerTxDeg; }
    /**
     * This frame's CELL face yaw from the camera, deg (see measureFaceYawDeg); NaN when
     * fewer than two tags gave a pose. Center tx + this = angle off the CELL's face.
     */
    public double getFaceYawDeg() { return faceYawDeg; }
    /** How long ago the current frame was captured, ms. */
    public double getLatencyMs() { return lastLatencyMs; }
    public boolean hasDistance() { return distanceInitialized; }
    /** Filtered range for the shooter RPM table; held while the tags are hidden. */
    public double getDistanceIn() { return filteredDistanceIn; }
    /** This frame's unfiltered range to the opening. */
    public double getRawDistanceIn() { return rawDistanceIn; }
    public turretSubsystem.Alliance getAlliance() { return alliance; }
    public int getSelectedTagId() { return selectedTagId; }
    public int getSelectedClusterFirstId() { return selectedClusterFirstId; }
    public double getSelectedClusterRollDeg() { return selectedClusterRollDeg; }
    public String getVisibleTagIds() { return visibleTagIds; }
    public String getSelectedClusterName() {
        switch (selectedClusterFirstId) {
            case RED_SCORING_CLUSTER_FIRST_ID: return "RED SCORING";
            case RED_AUDIENCE_CLUSTER_FIRST_ID: return "RED AUDIENCE";
            case BLUE_AUDIENCE_CLUSTER_FIRST_ID: return "BLUE AUDIENCE";
            case BLUE_SCORING_CLUSTER_FIRST_ID: return "BLUE SCORING";
            default: return "NONE";
        }
    }
}
