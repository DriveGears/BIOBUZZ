package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.BANK_AIM_CENTER_OFFSET_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.BANK_AIM_FULL_SIDE_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.BANK_AIM_MAX_OFFSET_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.BANK_AIM_SWITCH_HOLD_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.BANK_AIM_SWITCH_HYSTERESIS_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.CAMERA_LEFT_OF_SHOOTER_IN;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.List;

/**
 * Symmetric bank aim: aim at the hive edge opposite the shooter's side of it,
 * latched with hysteresis + a hold timer so noisy center readings don't chatter.
 */
public final class BankAim {
    /** One filter for side-position geometry; the bank command itself is not filtered again. */
    private static final double SIDE_AIM_FILTER_ALPHA = 0.25;

    private final ElapsedTime clock;
    private final TurretEvents events;
    private double cameraSideOfClusterIn = Double.NaN;
    private double shooterSideOfClusterIn = Double.NaN;
    private double offsetIn;
    /** -1 aims left of the hive, +1 aims right, 0 means not selected yet. */
    private int targetSideSign;
    private double lastSideSwitchMs = Double.NEGATIVE_INFINITY;
    /** Current angular correction applied after center-of-hive odometry fusion. */
    private double correctionDeg;

    public BankAim(ElapsedTime clock, TurretEvents events) {
        this.clock = clock;
        this.events = events;
    }

    /**
     * Locates the camera left/right of the complete four-tag cluster. Each pose
     * is relative to one tag, so adding that tag's cluster X offset produces a
     * common opening-centered coordinate before the observations are averaged.
     */
    public void update(List<LLResultTypes.FiducialResult> tags, int clusterFirstId) {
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
                    + TagGeometry.clusterXForTag(tag.getFiducialId(), clusterFirstId);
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
        if (targetSideSign == 0) {
            // An exact zero is the only ambiguous point; choose left once, then latch.
            targetSideSign = shooterSideOfClusterIn < 0 ? 1 : -1;
            lastSideSwitchMs = nowMs;
        } else {
            boolean holdExpired = nowMs - lastSideSwitchMs
                    >= Math.max(0, BANK_AIM_SWITCH_HOLD_MS);
            boolean crossedForRightAim = targetSideSign < 0
                    && shooterSideOfClusterIn < -switchBoundaryIn;
            boolean crossedForLeftAim = targetSideSign > 0
                    && shooterSideOfClusterIn > switchBoundaryIn;
            if (holdExpired && (crossedForRightAim || crossedForLeftAim)) {
                targetSideSign = -targetSideSign;
                lastSideSwitchMs = nowMs;
                events.event("BANK_SIDE_SWITCH target=" + getSide()
                        + " shooter_side_in=" + shooterSideOfClusterIn);
            }
        }

        // Keep a non-zero side aim at center, then grow symmetrically toward
        // the maximum as the shooter moves away from the hive centerline.
        double maxOffsetIn = Math.max(0, Math.abs(BANK_AIM_MAX_OFFSET_IN));
        double centerOffsetIn = Math.min(
                Math.max(0, Math.abs(BANK_AIM_CENTER_OFFSET_IN)), maxOffsetIn);
        double sideFraction = TurretMath.clamp(
                Math.abs(shooterSideOfClusterIn)
                        / Math.max(0.1, Math.abs(BANK_AIM_FULL_SIDE_IN)),
                0, 1);
        double requestedMagnitudeIn = centerOffsetIn
                + (maxOffsetIn - centerOffsetIn) * sideFraction;
        offsetIn = targetSideSign * requestedMagnitudeIn;
    }

    /** Converts the selected lateral edge into an angle at this range and keeps it as the current correction. */
    public double updateCorrectionForDistance(double distanceIn) {
        correctionDeg = !Double.isFinite(distanceIn) || distanceIn < 1.0
                ? 0 : Math.toDegrees(Math.atan2(offsetIn, distanceIn));
        return correctionDeg;
    }

    public void reset() {
        cameraSideOfClusterIn = Double.NaN;
        shooterSideOfClusterIn = Double.NaN;
        offsetIn = 0;
        targetSideSign = 0;
        lastSideSwitchMs = Double.NEGATIVE_INFINITY;
        correctionDeg = 0;
    }

    public double getCameraSideOfClusterIn() { return cameraSideOfClusterIn; }
    public double getShooterSideOfClusterIn() { return shooterSideOfClusterIn; }
    public double getOffsetIn() { return offsetIn; }
    public double getCorrectionDeg() { return correctionDeg; }
    public int getSideSign() { return targetSideSign; }

    public String getSide() {
        if (targetSideSign == 0) return "UNSELECTED";
        return targetSideSign > 0 ? "RIGHT" : "LEFT";
    }

    public double getSwitchRemainingMs() {
        if (targetSideSign == 0 || !Double.isFinite(lastSideSwitchMs)) return 0;
        return Math.max(0, Math.max(0, BANK_AIM_SWITCH_HOLD_MS)
                - (clock.milliseconds() - lastSideSwitchMs));
    }
}
