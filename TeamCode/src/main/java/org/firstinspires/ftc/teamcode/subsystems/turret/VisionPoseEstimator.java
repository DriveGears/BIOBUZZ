package org.firstinspires.ftc.teamcode.subsystems.turret;

import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTagMap.HiveState;
import org.firstinspires.ftc.teamcode.subsystems.turret.HiveTagMap.TagPose;

import java.util.Arrays;

/**
 * Robot field position from HIVE tag angles (decision 0003). Pure math, no hardware; same
 * method as tools/analyze_vision_vs_odom.py. LOGGING ONLY for now: nothing steers from it.
 *
 * Per tag: the camera ray from tx/ty, pitched up by the camera angle, reaches the tag's height
 * ({@link HiveTagMap}) at a known horizontal range; its robot-relative bearing is the turret
 * angle plus the ray's yaw (positive = right, like the turret code); field angle = heading -
 * bearing. Robot = tag - range * direction - turret-pivot offset. The median over the visible
 * tags is the estimate. Both HIVE tip states are tried and the one closer to odometry wins.
 */
public final class VisionPoseEstimator {
    private VisionPoseEstimator() { }

    /** Rays this close to horizontal (in the pitched-up frame) give no usable range. */
    private static final double MIN_UP_COMPONENT = 0.02;

    /** One frame's estimate. {@code valid} is false when no tag gave a usable ray. */
    public static final class Result {
        public final boolean valid;
        public final double xIn;
        public final double yIn;
        /** Distance from the odometry pose used as the reference (inches). */
        public final double errorIn;
        /** Largest distance of one tag's estimate from the median (inches). */
        public final double spreadIn;
        public final int tagsUsed;
        /** Which CELL of the HIVE was assumed raised (the better fit). */
        public final HiveState state;

        Result(boolean valid, double xIn, double yIn, double errorIn, double spreadIn,
               int tagsUsed, HiveState state) {
            this.valid = valid;
            this.xIn = xIn;
            this.yIn = yIn;
            this.errorIn = errorIn;
            this.spreadIn = spreadIn;
            this.tagsUsed = tagsUsed;
            this.state = state;
        }

        public static final Result NONE =
                new Result(false, Double.NaN, Double.NaN, Double.NaN, Double.NaN, 0, null);
    }

    /**
     * @param ids          tag IDs, first {@code count} entries used (non-HIVE IDs are skipped)
     * @param txDeg        corrected horizontal angles, positive = right in the image
     * @param tyDeg        corrected vertical angles, positive = up in the image
     * @param turretDeg    turret angle at the frame's capture time, positive = right
     * @param odoPose      odometry {x in, y in, heading rad} at capture time (Pedro frame)
     * @param cameraHeightIn   camera lens height above the TILES
     * @param cameraUpDeg      camera pitch above horizontal
     * @param pivotForwardIn   turret pivot ahead of the robot's tracking centre
     * @param pivotLeftIn      turret pivot left of the robot's tracking centre
     */
    public static Result estimate(int[] ids, double[] txDeg, double[] tyDeg, int count,
                                  double turretDeg, double[] odoPose,
                                  double cameraHeightIn, double cameraUpDeg,
                                  double pivotForwardIn, double pivotLeftIn) {
        if (odoPose == null || count <= 0 || !Double.isFinite(turretDeg)) return Result.NONE;
        Result best = Result.NONE;
        for (HiveState state : HiveState.values()) {
            Result r = estimateFor(state, ids, txDeg, tyDeg, count, turretDeg, odoPose,
                    cameraHeightIn, cameraUpDeg, pivotForwardIn, pivotLeftIn);
            if (r.valid && (!best.valid || r.errorIn < best.errorIn)) best = r;
        }
        return best;
    }

    private static Result estimateFor(HiveState state, int[] ids, double[] txDeg, double[] tyDeg,
                                      int count, double turretDeg, double[] odoPose,
                                      double cameraHeightIn, double cameraUpDeg,
                                      double pivotForwardIn, double pivotLeftIn) {
        double pitch = Math.toRadians(cameraUpDeg);
        double heading = odoPose[2];
        double[] xs = new double[count];
        double[] ys = new double[count];
        int n = 0;
        for (int i = 0; i < count; i++) {
            TagPose tag = HiveTagMap.tagPose(ids[i], state);
            if (tag == null || !Double.isFinite(txDeg[i]) || !Double.isFinite(tyDeg[i])) continue;
            double rx = Math.tan(Math.toRadians(txDeg[i]));
            double ry = Math.tan(Math.toRadians(tyDeg[i]));
            double fwd = Math.cos(pitch) - ry * Math.sin(pitch);
            double up = Math.sin(pitch) + ry * Math.cos(pitch);
            double dz = tag.position[2] - cameraHeightIn;
            if (up <= MIN_UP_COMPONENT || dz <= 0) continue;
            double t = dz / up;
            double forwardIn = fwd * t;
            double rightIn = rx * t;
            double bearingDeg = turretDeg + Math.toDegrees(Math.atan2(rightIn, forwardIn));
            double fieldAngle = heading - Math.toRadians(bearingDeg);
            double range = Math.hypot(forwardIn, rightIn);
            double camX = tag.position[0] - range * Math.cos(fieldAngle);
            double camY = tag.position[1] - range * Math.sin(fieldAngle);
            xs[n] = camX - (pivotForwardIn * Math.cos(heading) - pivotLeftIn * Math.sin(heading));
            ys[n] = camY - (pivotForwardIn * Math.sin(heading) + pivotLeftIn * Math.cos(heading));
            n++;
        }
        if (n == 0) return Result.NONE;
        double x = median(xs, n);
        double y = median(ys, n);
        double spread = 0;
        for (int i = 0; i < n; i++) spread = Math.max(spread, Math.hypot(xs[i] - x, ys[i] - y));
        double error = Math.hypot(x - odoPose[0], y - odoPose[1]);
        return new Result(true, x, y, error, spread, n, state);
    }

    static double median(double[] values, int n) {
        double[] sorted = Arrays.copyOf(values, n);
        Arrays.sort(sorted);
        return n % 2 == 1 ? sorted[n / 2] : 0.5 * (sorted[n / 2 - 1] + sorted[n / 2]);
    }
}
