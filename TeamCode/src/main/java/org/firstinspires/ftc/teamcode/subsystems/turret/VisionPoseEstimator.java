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
 * tags is the estimate. Each HIVE's tip state comes from {@link #raisedFromOuterTags} when the
 * caller knows it; an unknown HIVE tries both states and the one closer to the reference wins.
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
        /** Red HIVE's tip state used (the blue one is tracked by the caller). */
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

    /** True if the HIVE's red (or blue) side holds this tag. */
    static boolean isRed(int id) { return HiveTagMap.isRedTag(id); }

    /**
     * Raised or lowered CELL from one cluster's two OUTER tags (first and last ID, 13.0 in apart):
     * the angle between their rays gives the distance, the rays' elevation then gives the tag
     * height (raised about 48.5 in, lowered about 34.2 in). No odometry involved. Returns
     * null when the angle is too small to tell.
     */
    public static Boolean raisedFromOuterTags(double txA, double tyA, double txB, double tyB,
                                              double cameraHeightIn, double cameraUpDeg) {
        double pitch = Math.toRadians(cameraUpDeg);
        double[] a = levelRay(txA, tyA, pitch);
        double[] b = levelRay(txB, tyB, pitch);
        double cos = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        double angle = Math.acos(Math.max(-1, Math.min(1, cos)));
        if (angle < Math.toRadians(1.0)) return null;
        double spacing = HiveTagMap.TAG_OFFSETS_IN[3] - HiveTagMap.TAG_OFFSETS_IN[0];
        double slantIn = spacing / (2 * Math.tan(angle / 2));
        double midUp = (a[2] + b[2]) / Math.hypot(Math.hypot(a[0] + b[0], a[1] + b[1]), a[2] + b[2]);
        double heightIn = cameraHeightIn + slantIn * midUp;
        double raisedZ = HiveTagMap.tagPose(30, HiveState.NEAR_UP).position[2];
        double loweredZ = HiveTagMap.tagPose(30, HiveState.FAR_UP).position[2];
        return Math.abs(heightIn - raisedZ) < Math.abs(heightIn - loweredZ);
    }

    /** HIVE state that makes the cluster holding {@code id} raised (or lowered). */
    public static HiveState stateFor(int id, boolean raised) {
        boolean far = HiveTagMap.isFarCellTag(id);
        return raised == far ? HiveState.FAR_UP : HiveState.NEAR_UP;
    }

    /** Unit camera ray {forward, right, up} in the level (un-pitched) frame. */
    private static double[] levelRay(double txDeg, double tyDeg, double pitch) {
        double rx = Math.tan(Math.toRadians(txDeg));
        double ry = Math.tan(Math.toRadians(tyDeg));
        double f = Math.cos(pitch) - ry * Math.sin(pitch);
        double u = Math.sin(pitch) + ry * Math.cos(pitch);
        double n = Math.sqrt(f * f + rx * rx + u * u);
        return new double[] {f / n, rx / n, u / n};
    }

    /**
     * @param redState / blueState  each HIVE's tip state, or null if unknown (both are tried)
     * @param ids          tag IDs, first {@code count} entries used (non-HIVE IDs are skipped)
     * @param txDeg        corrected horizontal angles, positive = right in the image
     * @param tyDeg        corrected vertical angles, positive = up in the image
     * @param turretDeg    turret angle at the frame's capture time, positive = right
     * @param odoPose      odometry {x in, y in, heading rad} at capture time (Pedro frame)
     * @param refX / refY  best current guess of the robot position (fused if available),
     *                     used only to pick the state of a HIVE whose state is unknown
     * @param cameraHeightIn   camera lens height above the TILES
     * @param cameraUpDeg      camera pitch above horizontal
     * @param pivotForwardIn   turret pivot ahead of the robot's tracking centre
     * @param pivotLeftIn      turret pivot left of the robot's tracking centre
     */
    public static Result estimate(HiveState redState, HiveState blueState,
                                  int[] ids, double[] txDeg, double[] tyDeg, int count,
                                  double turretDeg, double[] odoPose, double refX, double refY,
                                  double cameraHeightIn, double cameraUpDeg,
                                  double pivotForwardIn, double pivotLeftIn) {
        if (odoPose == null || count <= 0 || !Double.isFinite(turretDeg)) return Result.NONE;
        HiveState[] reds = redState != null ? new HiveState[] {redState} : HiveState.values();
        HiveState[] blues = blueState != null ? new HiveState[] {blueState} : HiveState.values();
        double rx = Double.isFinite(refX) ? refX : odoPose[0];
        double ry = Double.isFinite(refY) ? refY : odoPose[1];
        Result best = Result.NONE;
        double bestDist = Double.POSITIVE_INFINITY;
        for (HiveState red : reds) {
            for (HiveState blue : blues) {
                Result r = estimateFor(red, blue, ids, txDeg, tyDeg, count, turretDeg, odoPose,
                        cameraHeightIn, cameraUpDeg, pivotForwardIn, pivotLeftIn);
                double d = r.valid ? Math.hypot(r.xIn - rx, r.yIn - ry) : Double.POSITIVE_INFINITY;
                if (d < bestDist) {
                    best = r;
                    bestDist = d;
                }
            }
        }
        return best;
    }

    /** Old single-state form: both HIVEs unknown, odometry as the reference. */
    public static Result estimate(int[] ids, double[] txDeg, double[] tyDeg, int count,
                                  double turretDeg, double[] odoPose,
                                  double cameraHeightIn, double cameraUpDeg,
                                  double pivotForwardIn, double pivotLeftIn) {
        return estimate(null, null, ids, txDeg, tyDeg, count, turretDeg, odoPose,
                Double.NaN, Double.NaN, cameraHeightIn, cameraUpDeg, pivotForwardIn, pivotLeftIn);
    }

    private static Result estimateFor(HiveState redState, HiveState blueState,
                                      int[] ids, double[] txDeg, double[] tyDeg,
                                      int count, double turretDeg, double[] odoPose,
                                      double cameraHeightIn, double cameraUpDeg,
                                      double pivotForwardIn, double pivotLeftIn) {
        double pitch = Math.toRadians(cameraUpDeg);
        double heading = odoPose[2];
        double[] xs = new double[count];
        double[] ys = new double[count];
        int n = 0;
        for (int i = 0; i < count; i++) {
            TagPose tag = HiveTagMap.tagPose(ids[i], isRed(ids[i]) ? redState : blueState);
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
        return new Result(true, x, y, error, spread, n, redState);
    }

    static double median(double[] values, int n) {
        double[] sorted = Arrays.copyOf(values, n);
        Arrays.sort(sorted);
        return n % 2 == 1 ? sorted[n / 2] : 0.5 * (sorted[n / 2 - 1] + sorted[n / 2]);
    }
}
