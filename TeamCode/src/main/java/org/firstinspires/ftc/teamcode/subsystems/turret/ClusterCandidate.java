package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.ArrayList;
import java.util.List;

/** One visible BIOBUZZ CELL cluster in a camera frame: its tags, average roll and area. */
public final class ClusterCandidate {
    public final int firstId;
    public final List<LLResultTypes.FiducialResult> tags;
    public final double rollDeg;
    public final double totalArea;

    ClusterCandidate(int firstId, List<LLResultTypes.FiducialResult> tags,
                     double rollDeg, double totalArea) {
        this.firstId = firstId;
        this.tags = tags;
        this.rollDeg = rollDeg;
        this.totalArea = totalArea;
    }

    /** Builds one observation candidate for every BIOBUZZ CELL cluster in view. */
    public static List<ClusterCandidate> fromTags(List<LLResultTypes.FiducialResult> tags) {
        List<ClusterCandidate> candidates = new ArrayList<>();
        if (tags == null || tags.isEmpty()) return candidates;

        @SuppressWarnings("unchecked")
        List<LLResultTypes.FiducialResult>[] buckets = new List[TagGeometry.CLUSTER_SLOT_COUNT];
        for (int i = 0; i < buckets.length; i++) buckets[i] = new ArrayList<>();
        for (LLResultTypes.FiducialResult tag : tags) {
            int slot = TagGeometry.clusterSlotForFirstId(
                    TagGeometry.clusterFirstIdForTag(tag.getFiducialId()));
            if (slot >= 0) buckets[slot].add(tag);
        }
        for (int slot = 0; slot < buckets.length; slot++) {
            ClusterCandidate candidate = create(30 + 4 * slot, buckets[slot]);
            if (candidate != null) candidates.add(candidate);
        }
        return candidates;
    }

    private static ClusterCandidate create(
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

    /** The upright (scorable) one of two candidates; the stronger one if both are upright. */
    public static ClusterCandidate chooseScorable(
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
}
