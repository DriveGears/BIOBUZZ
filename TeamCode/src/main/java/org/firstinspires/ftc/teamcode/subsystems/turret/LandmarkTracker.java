package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.AIM_DIRECTION_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.LANDMARK_ASSIST_ENABLED;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.LANDMARK_MAX_LINK_AGE_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.LANDMARK_ROLL_MATCH_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_DISTANCE_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_RESULT_AGE_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TICKS_PER_DEGREE;

import java.util.Arrays;
import java.util.List;

/**
 * A non-target cluster may correct the remembered target only after it was
 * seen in the same frame as that target. BIOBUZZ clusters move, so this is
 * a learned relative landmark, not absolute AprilTag field localization.
 */
public final class LandmarkTracker {
    private static final int SLOTS = TagGeometry.CLUSTER_SLOT_COUNT;

    private final ClusterAimCalculator aimCalculator;
    private final MotionDetector motion;
    private final FieldTargetFusion fusion;

    private final boolean[] linkValid = new boolean[SLOTS];
    private final double[] toTargetXIn = new double[SLOTS];
    private final double[] toTargetYIn = new double[SLOTS];
    private final double[] referenceRollDeg = new double[SLOTS];
    private final double[] linkLearnedMs = new double[SLOTS];
    private int linksTargetClusterFirstId = -1;
    private boolean active;
    private int sourceClusterFirstId = -1;
    private int stableFrames;
    private double lastAssistMs = -1;

    public LandmarkTracker(ClusterAimCalculator aimCalculator, MotionDetector motion,
                           FieldTargetFusion fusion) {
        this.aimCalculator = aimCalculator;
        this.motion = motion;
        this.fusion = fusion;
    }

    public void clear() {
        Arrays.fill(linkValid, false);
        Arrays.fill(toTargetXIn, Double.NaN);
        Arrays.fill(toTargetYIn, Double.NaN);
        Arrays.fill(referenceRollDeg, Double.NaN);
        Arrays.fill(linkLearnedMs, Double.NaN);
        linksTargetClusterFirstId = -1;
        active = false;
        sourceClusterFirstId = -1;
        stableFrames = 0;
        lastAssistMs = -1;
    }

    /** Landmarks are not correcting this loop. */
    public void deactivate() {
        active = false;
        stableFrames = 0;
    }

    /** No fresh frame: stay active only while the last landmark correction is recent. */
    public void deactivateIfStale(double nowMs) {
        if (lastAssistMs < 0 || nowMs - lastAssistMs > MAX_RESULT_AGE_MS) {
            deactivate();
        }
    }

    /** The real target is visible, so landmarks are not the source. */
    public void onTargetVisible() {
        active = false;
        stableFrames = 0;
        sourceClusterFirstId = -1;
    }

    /**
     * Learns where other visible moving clusters are relative to the current
     * shooting target. The relation is discarded whenever the target CELL changes.
     */
    public void learnLinks(double nowMs, double captureTimeMs, double ticksAtCapture,
                           double[] targetMeasurement, List<ClusterCandidate> candidates,
                           int selectedClusterFirstId) {
        if (!LANDMARK_ASSIST_ENABLED || targetMeasurement == null
                || selectedClusterFirstId < 0) return;

        if (linksTargetClusterFirstId != selectedClusterFirstId) {
            clear();
            linksTargetClusterFirstId = selectedClusterFirstId;
        }
        for (ClusterCandidate candidate : candidates) {
            if (candidate.firstId == selectedClusterFirstId) continue;
            int slot = TagGeometry.clusterSlotForFirstId(candidate.firstId);
            if (slot < 0) continue;
            double[] landmarkMeasurement = clusterFieldMeasurement(
                    candidate, captureTimeMs, ticksAtCapture);
            if (landmarkMeasurement == null) continue;
            toTargetXIn[slot] = targetMeasurement[0] - landmarkMeasurement[0];
            toTargetYIn[slot] = targetMeasurement[1] - landmarkMeasurement[1];
            referenceRollDeg[slot] = candidate.rollDeg;
            linkLearnedMs[slot] = nowMs;
            linkValid[slot] = true;
        }
    }

    /** Uses the strongest unchanged learned cluster to correct target memory. */
    public boolean updateFusion(double nowMs, double captureTimeMs, double ticksAtCapture,
                                List<ClusterCandidate> candidates, int selectedClusterFirstId) {
        active = false;
        if (!LANDMARK_ASSIST_ENABLED || !fusion.isValid()
                || linksTargetClusterFirstId != selectedClusterFirstId) {
            stableFrames = 0;
            sourceClusterFirstId = -1;
            return false;
        }

        ClusterCandidate best = null;
        for (ClusterCandidate candidate : candidates) {
            int slot = TagGeometry.clusterSlotForFirstId(candidate.firstId);
            if (slot < 0 || !linkValid[slot]) continue;
            if (nowMs - linkLearnedMs[slot]
                    > Math.max(0, LANDMARK_MAX_LINK_AGE_MS)) continue;
            double rollDifference = Math.abs(TurretMath.wrapDeg(
                    candidate.rollDeg - referenceRollDeg[slot]));
            if (rollDifference > Math.max(0, LANDMARK_ROLL_MATCH_DEG)) continue;
            if (best == null
                    || candidate.tags.size() > best.tags.size()
                    || (candidate.tags.size() == best.tags.size()
                    && candidate.totalArea > best.totalArea)) {
                best = candidate;
            }
        }
        if (best == null) {
            stableFrames = 0;
            sourceClusterFirstId = -1;
            return false;
        }

        int slot = TagGeometry.clusterSlotForFirstId(best.firstId);
        double[] landmarkMeasurement = clusterFieldMeasurement(
                best, captureTimeMs, ticksAtCapture);
        if (landmarkMeasurement == null) {
            stableFrames = 0;
            return false;
        }
        double[] inferredTarget = new double[]{
                landmarkMeasurement[0] + toTargetXIn[slot],
                landmarkMeasurement[1] + toTargetYIn[slot]};
        boolean accepted = fusion.updateFromFieldMeasurement(
                nowMs, inferredTarget, "landmark-" + best.firstId);
        if (!accepted) {
            stableFrames = 0;
            return false;
        }

        if (sourceClusterFirstId == best.firstId) {
            stableFrames++;
        } else {
            sourceClusterFirstId = best.firstId;
            stableFrames = 1;
        }
        active = true;
        lastAssistMs = nowMs;
        return true;
    }

    /** Field-space center of any visible CELL cluster at the frame capture time. */
    private double[] clusterFieldMeasurement(
            ClusterCandidate candidate, double captureTimeMs, double ticksAtCapture) {
        ClusterAim aim = aimCalculator.calculate(
                candidate.tags, candidate.firstId, false, motion.isStopped());
        if (!Double.isFinite(aim.txDeg)) return null;
        double distanceIn = aim.horizontalDistanceIn;
        if (!Double.isFinite(distanceIn)) {
            int tagId = TagGeometry.minimumTagId(candidate.tags);
            distanceIn = TagGeometry.estimateTagFloorForwardFromTy(
                    aim.averageTyDeg, tagId, candidate.firstId);
        }
        if (!Double.isFinite(distanceIn) || distanceIn < 1.0
                || distanceIn > MAX_DISTANCE_IN) return null;
        double bearingDeg = aim.txDeg
                + ticksAtCapture / (AIM_DIRECTION_SIGN * TICKS_PER_DEGREE);
        return fusion.fieldMeasurementFromFrame(captureTimeMs, bearingDeg, distanceIn);
    }

    public boolean isActive() { return active; }
    public int getSourceClusterFirstId() { return sourceClusterFirstId; }
    public int getStableFrames() { return stableFrames; }
    public double getLastAssistMs() { return lastAssistMs; }

    public int getLinkCount() {
        int count = 0;
        for (boolean valid : linkValid) if (valid) count++;
        return count;
    }
}
