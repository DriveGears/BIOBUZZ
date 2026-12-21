package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_FORWARD_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_FUSION_ENABLED;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_HEADING_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_LEFT_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_READ_EVERY_N_LOOPS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.STOPPED_HEADING_DEG_PER_S;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.STOPPED_SPEED_IN_PER_S;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.hardware.Hardware;

import java.util.ArrayDeque;

/** Reads the Pinpoint, rejects impossible samples, and keeps a short pose history. */
public final class OdometryTracker {
    private static final double POSE_HISTORY_MS = 600.0;
    /**
     * Odometry sample guards (v5 calibration log: the X pod reported
     * FAULT_X_POD_NOT_DETECTED and caught up in 5-10 in jumps, plus BAD_READ blips).
     * A sample is rejected when the Pinpoint status is not READY, or the pose jumps
     * farther than physically possible between reads.
     */
    private static final double ODO_MAX_SPEED_IN_PER_S = 80.0;
    private static final double ODO_JUMP_SLACK_IN = 1.5;
    private static final double ODO_MAX_HEADING_DEG_PER_S = 720.0;
    private static final double ODO_HEADING_JUMP_SLACK_DEG = 5.0;
    private static final int ODO_RESYNC_AFTER_JUMPS = 3;
    /** Pose is declared invalid when no good sample arrived for this long. */
    private static final double ODO_STALE_MS = 300.0;

    private final Hardware robot;
    private final ElapsedTime clock;
    private final TurretEvents events;
    private final ArrayDeque<double[]> poseHistory = new ArrayDeque<>();

    private double forwardVelocityInPerSec;
    private double leftVelocityInPerSec;
    private double rawFieldVelocityXInPerSec;
    private double rawFieldVelocityYInPerSec;
    private boolean fieldVelocityConversionApplied;
    private double headingRateRadPerSec;
    private double fieldXIn;
    private double fieldYIn;
    private double fieldHeadingRad;
    private boolean rateValid;
    private boolean poseValid;
    private boolean everRead;
    private double readUs;
    private int statusOrdinal;
    private long statusRejects, jumpRejects;
    private int consecutiveJumps;
    private double lastGoodOdoMs = -1;
    private double lastGoodX = Double.NaN, lastGoodY = Double.NaN;
    private double lastGoodHeadingRad = Double.NaN, lastGoodReadMs;
    private int lastStatusForEvents = 1;
    private double lastReadMs;

    public OdometryTracker(Hardware robot, ElapsedTime clock, TurretEvents events) {
        this.robot = robot;
        this.clock = clock;
        this.events = events;
    }

    /**
     * Reads the Pinpoint (every Nth loop). Returns true when a forced resync
     * just changed the coordinate frame, so a saved field target must be dropped.
     */
    public boolean update(long loopCount) {
        if (robot.odo == null) return false;
        if (everRead && (loopCount % ODOMETRY_READ_EVERY_N_LOOPS) != 0) return false;
        everRead = true;
        double readStartMs = clock.milliseconds();
        lastReadMs = readStartMs;
        robot.odo.update();
        readUs = (clock.milliseconds() - readStartMs) * 1000.0;

        GoBildaPinpointDriver.DeviceStatus status = robot.odo.getDeviceStatus();
        statusOrdinal = status.ordinal();
        if (statusOrdinal != lastStatusForEvents) {
            lastStatusForEvents = statusOrdinal;
            events.event("ODO_STATUS " + status);
        }
        if (status != GoBildaPinpointDriver.DeviceStatus.READY) {
            statusRejects++;
            return false;                 // keep the last good pose; staleness is checked separately
        }
        double rawX = robot.odo.getPosX(DistanceUnit.INCH);
        double rawY = robot.odo.getPosY(DistanceUnit.INCH);
        double rawHeadingRad = robot.odo.getHeading(AngleUnit.RADIANS);
        if (!Double.isNaN(lastGoodX) && Double.isFinite(rawX) && Double.isFinite(rawY)) {
            double gapS = Math.max((readStartMs - lastGoodReadMs) / 1000.0, 0.001);
            double allowed = ODO_JUMP_SLACK_IN + ODO_MAX_SPEED_IN_PER_S * gapS;
            double jump = Math.hypot(rawX - lastGoodX, rawY - lastGoodY);
            double headingJumpDeg = Double.isFinite(rawHeadingRad)
                    && Double.isFinite(lastGoodHeadingRad)
                    ? Math.abs(Math.toDegrees(Math.atan2(
                    Math.sin(rawHeadingRad - lastGoodHeadingRad),
                    Math.cos(rawHeadingRad - lastGoodHeadingRad)))) : 0;
            double allowedHeadingDeg = ODO_HEADING_JUMP_SLACK_DEG
                    + ODO_MAX_HEADING_DEG_PER_S * gapS;
            if ((jump > allowed || headingJumpDeg > allowedHeadingDeg)
                    && consecutiveJumps < ODO_RESYNC_AFTER_JUMPS) {
                consecutiveJumps++;
                jumpRejects++;
                if (jumpRejects <= 25) {
                    events.event(String.format(java.util.Locale.US,
                            "ODO_JUMP_REJECTED pos=%.1f/%.1fin heading=%.1f/%.1fdeg gap=%.0fms",
                            jump, allowed, headingJumpDeg, allowedHeadingDeg, gapS * 1000));
                }
                return false;
            }
        }
        boolean resynced = consecutiveJumps >= ODO_RESYNC_AFTER_JUMPS;
        consecutiveJumps = 0;
        lastGoodX = rawX;
        lastGoodY = rawY;
        lastGoodHeadingRad = rawHeadingRad;
        lastGoodReadMs = readStartMs;
        lastGoodOdoMs = readStartMs;

        rawFieldVelocityXInPerSec = robot.odo.getVelX(DistanceUnit.INCH);
        rawFieldVelocityYInPerSec = robot.odo.getVelY(DistanceUnit.INCH);
        double headingRateDegPerSec = robot.odo.getHeadingVelocity(
                UnnormalizedAngleUnit.DEGREES);
        double fieldX = robot.odo.getPosX(DistanceUnit.INCH);
        double fieldY = robot.odo.getPosY(DistanceUnit.INCH);
        double headingRad = rawHeadingRad;

        rateValid = Double.isFinite(rawFieldVelocityXInPerSec)
                && Double.isFinite(rawFieldVelocityYInPerSec)
                && Double.isFinite(headingRateDegPerSec)
                && Double.isFinite(headingRad);
        poseValid = Double.isFinite(fieldX)
                && Double.isFinite(fieldY)
                && Double.isFinite(headingRad);
        if (poseValid) {
            fieldXIn = fieldX;
            fieldYIn = fieldY;
            fieldHeadingRad = headingRad;
            double sampleMs = readStartMs + (clock.milliseconds() - readStartMs) / 2.0;
            poseHistory.addLast(new double[]{sampleMs, fieldX, fieldY, headingRad});
            while (!poseHistory.isEmpty()
                    && sampleMs - poseHistory.peekFirst()[0] > POSE_HISTORY_MS) {
                poseHistory.removeFirst();
            }
        }
        if (!rateValid) return resynced;

        fieldVelocityConversionApplied = ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED;
        double[] robotVelocity = fieldVelocityConversionApplied
                ? TurretMath.fieldVelocityToRobot(rawFieldVelocityXInPerSec, rawFieldVelocityYInPerSec, headingRad)
                : new double[]{rawFieldVelocityXInPerSec, rawFieldVelocityYInPerSec};
        forwardVelocityInPerSec = ODOMETRY_FORWARD_SIGN * robotVelocity[0];
        leftVelocityInPerSec = ODOMETRY_LEFT_SIGN * robotVelocity[1];
        headingRateRadPerSec = ODOMETRY_HEADING_SIGN
                * Math.toRadians(headingRateDegPerSec);
        rateValid = Double.isFinite(forwardVelocityInPerSec) && Double.isFinite(leftVelocityInPerSec)
                && Double.isFinite(headingRateRadPerSec);
        return resynced;
    }

    /** Marks pose and rates invalid when no good sample arrived recently. */
    public void expireIfStale(double nowMs) {
        if (lastGoodOdoMs < 0 || nowMs - lastGoodOdoMs > ODO_STALE_MS) {
            poseValid = false;
            rateValid = false;
        }
    }

    /** Interpolated Pinpoint pose {x, y, heading} at a past time, or null if not covered. */
    // Vision correction (decision 0004): corrected = raw Pinpoint pose + this. 0 unless the
    // pose filter is applied (turretSubsystem.VISION_POSE_FUSION_ENABLED).
    private double corrXIn, corrYIn;

    public void setCorrection(double xIn, double yIn) {
        corrXIn = xIn;
        corrYIn = yIn;
    }
    public double getCorrectionXIn() { return corrXIn; }
    public double getCorrectionYIn() { return corrYIn; }

    /** Corrected pose at a past time (raw history + the current correction), or null. */
    public double[] poseAt(double timeMs) {
        double[] raw = rawPoseAt(timeMs);
        return raw == null ? null : new double[]{raw[0] + corrXIn, raw[1] + corrYIn, raw[2]};
    }

    /** RAW Pinpoint pose at a past time: the pose filter must only ever see raw odometry. */
    public double[] rawPoseAt(double timeMs) {
        double[] prev = null;
        for (double[] s : poseHistory) {
            if (s[0] >= timeMs) {
                if (prev == null) return null;      // older than our history
                double span = Math.max(s[0] - prev[0], 0.001);
                double f = (timeMs - prev[0]) / span;
                double dh = Math.atan2(Math.sin(s[3] - prev[3]), Math.cos(s[3] - prev[3]));
                return new double[]{prev[1] + f * (s[1] - prev[1]),
                        prev[2] + f * (s[2] - prev[2]), prev[3] + f * dh};
            }
            prev = s;
        }
        if (prev != null && timeMs - prev[0] < 40) {   // newer than the last sample: hold it
            return new double[]{prev[1], prev[2], prev[3]};
        }
        return null;
    }

    /** True while fusion is on and the robot is translating or turning faster than "stopped". */
    public boolean isMotionActive() {
        return ODOMETRY_FUSION_ENABLED && poseValid && rateValid
                && (Math.hypot(forwardVelocityInPerSec, leftVelocityInPerSec)
                > STOPPED_SPEED_IN_PER_S
                || Math.abs(Math.toDegrees(headingRateRadPerSec))
                > STOPPED_HEADING_DEG_PER_S);
    }

    /** Current pose {x, y, headingRad}. */
    public double[] currentPose() {
        return new double[]{fieldXIn + corrXIn, fieldYIn + corrYIn, fieldHeadingRad};
    }

    /** Corrected field position (what aiming uses). */
    public double getFieldXIn() { return fieldXIn + corrXIn; }
    public double getFieldYIn() { return fieldYIn + corrYIn; }
    /** Raw Pinpoint position, never corrected. */
    public double getRawFieldXIn() { return fieldXIn; }
    public double getRawFieldYIn() { return fieldYIn; }
    public double getFieldHeadingRad() { return fieldHeadingRad; }
    public double getForwardVelocityInPerSec() { return forwardVelocityInPerSec; }
    public double getLeftVelocityInPerSec() { return leftVelocityInPerSec; }
    public double getRawFieldVelocityXInPerSec() { return rawFieldVelocityXInPerSec; }
    public double getRawFieldVelocityYInPerSec() { return rawFieldVelocityYInPerSec; }
    public boolean isFieldVelocityConversionApplied() { return fieldVelocityConversionApplied; }
    public double getHeadingRateRadPerSec() { return headingRateRadPerSec; }
    public boolean isRateValid() { return rateValid; }
    public boolean isPoseValid() { return poseValid; }
    public double getLastReadMs() { return lastReadMs; }
    public double getReadUs() { return readUs; }
    public int getStatusOrdinal() { return statusOrdinal; }
    public long getStatusRejects() { return statusRejects; }
    public long getJumpRejects() { return jumpRejects; }
}
