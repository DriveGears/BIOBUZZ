package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.CAMERA_HEIGHT_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.CAMERA_UPSIDE_DOWN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.CAMERA_UP_ANGLE_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.CLUSTER_TAG_X_OFFSETS_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.DEFAULT_TAG_HEIGHT_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TAG_HEIGHTS_IN;

import com.qualcomm.hardware.limelightvision.LLResultTypes;

import java.util.List;

/** BIOBUZZ AprilTag IDs, cluster layout and camera-angle range math. No state. */
public final class TagGeometry {

    /** Number of four-tag CELL clusters (first IDs 30, 34, 38, 42). */
    public static final int CLUSTER_SLOT_COUNT = 4;
    private static final double MIN_DISTANCE_ANGLE_DEG = 2.0;

    private TagGeometry() { }

    /** Restores the normal robot-view image axes for a camera rolled 180 degrees. */
    public static double correctedTargetXDegrees(LLResultTypes.FiducialResult tag) {
        double txDeg = tag.getTargetXDegrees();
        return CAMERA_UPSIDE_DOWN ? -txDeg : txDeg;
    }

    /** Restores positive-up target elevation for a camera rolled 180 degrees. */
    public static double correctedTargetYDegrees(LLResultTypes.FiducialResult tag) {
        double tyDeg = tag.getTargetYDegrees();
        return CAMERA_UPSIDE_DOWN ? -tyDeg : tyDeg;
    }

    public static int clusterFirstIdForTag(int id) {
        if (id < 30 || id > 45) return -1;
        return 30 + ((id - 30) / 4) * 4;
    }

    /** 0..3 for cluster first IDs 30, 34, 38, 42; -1 otherwise. */
    public static int clusterSlotForFirstId(int firstId) {
        if (firstId < 30 || firstId > 42 || ((firstId - 30) % 4) != 0) return -1;
        return (firstId - 30) / 4;
    }

    public static int indexOfTag(int id, int clusterFirstId) {
        int index = id - clusterFirstId;
        return index >= 0 && index < 4 ? index : -1;
    }

    public static double clusterXForTag(int id, int clusterFirstId) {
        int index = indexOfTag(id, clusterFirstId);
        if (index < 0 || index >= CLUSTER_TAG_X_OFFSETS_IN.length) return 0;

        // These offsets use the Limelight Tx/image convention and are ordered by
        // increasing tag ID. Reversing the scoring-wall IDs made outer-tag-only
        // observations of the same CELL disagree by about 11 degrees.
        return CLUSTER_TAG_X_OFFSETS_IN[index];
    }

    public static double tagHeightForId(int id, int clusterFirstId) {
        int index = indexOfTag(id, clusterFirstId);
        return index >= 0 && index < TAG_HEIGHTS_IN.length
                ? TAG_HEIGHTS_IN[index] : DEFAULT_TAG_HEIGHT_IN;
    }

    public static int minimumTagId(List<LLResultTypes.FiducialResult> tags) {
        int minimum = Integer.MAX_VALUE;
        for (LLResultTypes.FiducialResult tag : tags) {
            minimum = Math.min(minimum, tag.getFiducialId());
        }
        return minimum == Integer.MAX_VALUE ? -1 : minimum;
    }

    public static double estimateOpticalDepthFromTy(
            double targetYDegrees, int tagId, int clusterFirstId) {
        double tagAboveCameraIn = tagHeightForId(tagId, clusterFirstId) - CAMERA_HEIGHT_IN;
        double floorForwardIn = estimateTagFloorForwardFromTy(
                targetYDegrees, tagId, clusterFirstId);
        if (!Double.isFinite(floorForwardIn)) return Double.NaN;

        // Convert the field-horizontal distance back to camera optical depth;
        // the cluster aim later projects the opening aim point into the field plane.
        double cameraPitchRad = Math.toRadians(CAMERA_UP_ANGLE_DEG);
        return floorForwardIn * Math.cos(cameraPitchRad)
                + tagAboveCameraIn * Math.sin(cameraPitchRad);
    }

    /** Horizontal camera-to-tag distance used only if full cluster geometry is unavailable. */
    public static double estimateTagFloorForwardFromTy(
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
}
