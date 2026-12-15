package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;

/**
 * Corrects aim that drifts with how far the turret is turned. Observed: from the
 * corners (turret turned well left or right) shots landed on the inside, i.e. the
 * turret under-rotates as the angle grows. This pushes the aim outward in
 * proportion to the turret's angle from robot-forward, mirrored left/right.
 *
 * Replaces turretSubsystem.AIM_ANGLE_SCALE: FUDGE_FACTOR = AIM_ANGLE_SCALE - 1.
 */
@Config
public final class LaunchAngleCompensator {

    /**
     * Extra degrees of aim per degree the turret is turned from forward.
     * Raise it if corner shots still land on the inside (turned left -> hits right,
     * turned right -> hits left); lower it if they land on the outside.
     * 0 = no correction. Tuning step: 0.005.
     */
    public static double FUDGE_FACTOR = 0.01;

    private LaunchAngleCompensator() { }

    /**
     * Returns the compensated bearing (deg, positive = right of robot-forward).
     * The correction grows to +/-90 deg, then tapers back to zero behind the robot so
     * a bearing and its +/-360 equivalent always get the same aim.
     */
    public static double compensate(double bearingDeg) {
        double wrapped = ((bearingDeg + 540.0) % 360.0 + 360.0) % 360.0 - 180.0;
        double angleFromForwardDeg = Math.copySign(
                Math.min(Math.abs(wrapped), 180.0 - Math.abs(wrapped)), wrapped);
        return bearingDeg + FUDGE_FACTOR * angleFromForwardDeg;
    }
}
