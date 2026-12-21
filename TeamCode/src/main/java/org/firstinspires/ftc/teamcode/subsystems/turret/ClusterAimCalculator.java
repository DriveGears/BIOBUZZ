package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.CAMERA_LEFT_OF_SHOOTER_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.CAMERA_UP_ANGLE_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.CLUSTER_AIM_POINT_ABOVE_TAGS_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.CLUSTER_AIM_POINT_FORWARD_OF_TAGS_IN;

import com.qualcomm.hardware.limelightvision.LLResultTypes;

import java.util.List;

/** Horizontal aim angle and floor range to a cluster's opening (not to one tag). */
public final class ClusterAimCalculator {
    /**
     * Ty range is responsive enough for RPM but too noisy to recompute horizontal
     * camera parallax directly every frame. Filter only the depth used for aiming.
     */
    private static final double AIM_DEPTH_FILTER_ALPHA_STILL = 0.12;
    private static final double AIM_DEPTH_FILTER_ALPHA_MOVING = 0.65;
    private static final double AIM_DEPTH_RESEED_DELTA_IN = 36.0;

    private final BankAim bankAim;
    private double lastTagPlaneDepthIn = Double.NaN;
    private boolean geometryValid;

    public ClusterAimCalculator(BankAim bankAim) {
        this.bankAim = bankAim;
    }

    /**
     * Aim for a cluster. selectedTarget = this is the shooting target: only then is
     * bank aim updated and the depth filter / geometry flag remembered.
     */
    public ClusterAim calculate(List<LLResultTypes.FiducialResult> tags, int clusterFirstId,
                                boolean selectedTarget, boolean robotStopped) {
        int count = tags.size();
        double sumTy = 0;

        if (selectedTarget) bankAim.update(tags, clusterFirstId);

        for (LLResultTypes.FiducialResult tag : tags) {
            sumTy += TagGeometry.correctedTargetYDegrees(tag);
        }

        double averageTyDeg = sumTy / count;
        // Height + Ty gives a stable range source. Keep its raw value responsive for
        // RPM, but filter the copy used by horizontal parallax so Ty noise cannot
        // move the turret setpoint left and right while the robot is stationary.
        double measuredTagPlaneDepthIn = TagGeometry.estimateOpticalDepthFromTy(
                averageTyDeg, TagGeometry.minimumTagId(tags), clusterFirstId);
        if (selectedTarget && !Double.isFinite(measuredTagPlaneDepthIn)) {
            measuredTagPlaneDepthIn = lastTagPlaneDepthIn;
        }

        double aimTagPlaneDepthIn = measuredTagPlaneDepthIn;
        if (selectedTarget && Double.isFinite(measuredTagPlaneDepthIn)
                && Double.isFinite(lastTagPlaneDepthIn)
                && Math.abs(measuredTagPlaneDepthIn - lastTagPlaneDepthIn)
                <= AIM_DEPTH_RESEED_DELTA_IN) {
            double depthGain = robotStopped
                    ? AIM_DEPTH_FILTER_ALPHA_STILL : AIM_DEPTH_FILTER_ALPHA_MOVING;
            aimTagPlaneDepthIn = lastTagPlaneDepthIn
                    + depthGain * (measuredTagPlaneDepthIn - lastTagPlaneDepthIn);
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
                double correctedTxDeg = TagGeometry.correctedTargetXDegrees(tag);
                double tanTx = Math.tan(Math.toRadians(correctedTxDeg));
                double tagXIn = TagGeometry.clusterXForTag(tag.getFiducialId(), clusterFirstId);
                aimLateralSum += aimTagPlaneDepthIn * tanTx - tagXIn;
                measuredLateralSum += measuredTagPlaneDepthIn * tanTx - tagXIn;
            }
            aimClusterLateralIn = aimLateralSum / count;
            measuredClusterLateralIn = measuredLateralSum / count;
            if (selectedTarget) lastTagPlaneDepthIn = aimTagPlaneDepthIn;
        }

        boolean valid = Double.isFinite(aimClusterLateralIn)
                && Double.isFinite(measuredClusterLateralIn)
                && Double.isFinite(aimTagPlaneDepthIn)
                && Double.isFinite(measuredTagPlaneDepthIn);
        if (selectedTarget) geometryValid = valid;
        double centerTxDeg;
        double horizontalDistanceIn = Double.NaN;
        if (valid) {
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

    /** The selected target's latest geometry was not usable (no frame, lost target). */
    public void markGeometryInvalid() {
        geometryValid = false;
    }

    public void reset() {
        lastTagPlaneDepthIn = Double.NaN;
        geometryValid = false;
    }

    public boolean isGeometryValid() { return geometryValid; }
}
