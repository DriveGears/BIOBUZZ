package org.firstinspires.ftc.teamcode.subsystems.turret;

import org.firstinspires.ftc.teamcode.hardware.OdometryConfig;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

import java.util.Arrays;

/** Pure turret math: angles, field geometry, filters. No state, no hardware. */
public final class TurretMath {

    private TurretMath() { }

    /** Wraps any angle into [-180, 180) degrees. */
    public static double wrapDeg(double d) {
        return ((d + 540.0) % 360.0 + 360.0) % 360.0 - 180.0;
    }

    public static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public static double[] fieldVelocityToRobot(double fieldXInPerSec, double fieldYInPerSec,
                                                double headingRad) {
        if (!Double.isFinite(fieldXInPerSec) || !Double.isFinite(fieldYInPerSec)
                || !Double.isFinite(headingRad)) {
            return new double[]{Double.NaN, Double.NaN};
        }
        double cosine = Math.cos(headingRad);
        double sine = Math.sin(headingRad);
        return new double[]{
                fieldXInPerSec * cosine + fieldYInPerSec * sine,
                -fieldXInPerSec * sine + fieldYInPerSec * cosine};
    }

    /** Field position of the turret axis for a given robot pose {x, y, headingRad}. */
    public static double[] pivotOf(double[] pose) {
        double c = Math.cos(pose[2]), s = Math.sin(pose[2]);
        return new double[]{
                pose[0] + OdometryConfig.TURRET_PIVOT_FORWARD_IN * c - OdometryConfig.TURRET_PIVOT_LEFT_IN * s,
                pose[1] + OdometryConfig.TURRET_PIVOT_FORWARD_IN * s + OdometryConfig.TURRET_PIVOT_LEFT_IN * c,
                pose[2]};
    }

    /** Field point seen from a pose at this camera bearing (code convention) and range. */
    public static double[] fieldPointFromBearing(double[] pose, double bearingDeg, double distIn) {
        double[] p = pivotOf(pose);
        double m = Math.toRadians(turretSubsystem.ODOMETRY_BEARING_SIGN * bearingDeg);
        double fwd = distIn * Math.cos(m), left = distIn * Math.sin(m);
        double c = Math.cos(p[2]), s = Math.sin(p[2]);
        return new double[]{p[0] + fwd * c - left * s, p[1] + fwd * s + left * c};
    }

    /** {bearingDeg, distanceIn} from a pose to a field point (inverse of the above). */
    public static double[] bearingDistanceTo(double[] pose, double tx, double ty) {
        double[] p = pivotOf(pose);
        double dx = tx - p[0], dy = ty - p[1];
        double c = Math.cos(p[2]), s = Math.sin(p[2]);
        double fwd = dx * c + dy * s, left = -dx * s + dy * c;
        return new double[]{turretSubsystem.ODOMETRY_BEARING_SIGN * Math.toDegrees(Math.atan2(left, fwd)),
                Math.hypot(fwd, left)};
    }

    /** True when two tick targets are the same angle a whole number of turret turns apart. */
    public static boolean isEquivalentRevolution(double firstTicks, double secondTicks) {
        double turns = (secondTicks - firstTicks) / turretSubsystem.TURRET_TICKS_PER_REVOLUTION;
        return Double.isFinite(turns) && Math.abs(turns - Math.rint(turns)) < 1e-6;
    }

    /**
     * Equal-and-opposite aim correction for mirrored bearings. Folding the bias
     * back toward zero behind +/-90 degrees preserves full-turn equivalence.
     */
    public static double calibratedAimBearingDeg(
            double rawBearingDeg, double angleScale, double totalOffsetDeg) {
        double wrappedBearingDeg = wrapDeg(rawBearingDeg);
        double mirroredAngleDeg = Math.copySign(
                Math.min(Math.abs(wrappedBearingDeg),
                        180.0 - Math.abs(wrappedBearingDeg)),
                wrappedBearingDeg);
        return rawBearingDeg + (angleScale - 1.0) * mirroredAngleDeg + totalOffsetDeg;
    }

    /** Pushes value into the newest slot of history and returns the median of the first count+1. */
    public static double addAndMedian(double[] history, int count, double value) {
        for (int i = history.length - 1; i > 0; i--) history[i] = history[i - 1];
        history[0] = value;
        double[] sorted = Arrays.copyOf(history, Math.min(count + 1, history.length));
        Arrays.sort(sorted);
        return sorted[sorted.length / 2];
    }
}
