package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.AIM_DIRECTION_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.FIELD_TARGET_FILTER_ALPHA;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.FUSION_CONFIRM_MATCH_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.FUSION_CONFIRM_MAX_GAP_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.FUSION_RATE_FILTER_ALPHA;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.FUSION_REJECT_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.FUSION_REJECT_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.FUSION_RESEED_CONFIRM_FRAMES;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_DISTANCE_IN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_TARGET_RATE_DEG_PER_SEC;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_BEARING_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TICKS_PER_DEGREE;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.VELOCITY_PREDICTION_ENABLED;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.VELOCITY_PREDICTION_LOOKAHEAD_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.VELOCITY_PREDICTION_TURN_LOOKAHEAD_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.SHOT_FLIGHT_TIME_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.SHOT_LEAD_MAX_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.VELOCITY_PREDICTION_MAX_LEAD_DEG;

import org.firstinspires.ftc.teamcode.hardware.OdometryConfig;

/**
 * The saved hive position in field coordinates. Vision refines it (with
 * outlier hold + multi-frame reseed); odometry turns it back into a live
 * turret bearing every loop, including while the tag is hidden.
 */
public final class FieldTargetFusion {
    private final OdometryTracker odometry;
    private final MotionDetector motion;
    private final BankAim bankAim;
    private final AimCalibration aimCalibration;
    private final TurretEvents events;

    private boolean valid;
    private double x, y;
    private int frames;
    private double measX = Double.NaN, measY = Double.NaN;
    private double residDeg = Double.NaN, residIn = Double.NaN;
    private double bearingDeg = Double.NaN, distanceIn = Double.NaN;
    private double targetTicks = Double.NaN;
    private double rateDps;
    private double prevBearingMs = -1;
    private long reseeds;
    private double pendingX = Double.NaN, pendingY = Double.NaN;
    private double pendingLastMs = -1;
    private int pendingFrames;
    private String pendingSource = "";
    private double minusMeasTicks = Double.NaN;
    private double predictionLeadDeg;
    /** Filtered part of rateDps caused by driving; the rest is turning. */
    private double translationRateDps;
    /** Part of predictionLeadDeg that aims for the ball's flight (SHOT_FLIGHT_TIME_MS). */
    private double shotLeadDeg;
    private long poseHistoryMisses;

    public FieldTargetFusion(OdometryTracker odometry, MotionDetector motion, BankAim bankAim,
                             AimCalibration aimCalibration, TurretEvents events) {
        this.odometry = odometry;
        this.motion = motion;
        this.bankAim = bankAim;
        this.aimCalibration = aimCalibration;
        this.events = events;
    }

    /** Field-space measurement made from the latency-aligned robot pose. */
    public double[] fieldMeasurementFromFrame(
            double captureTimeMs, double bearingDeg, double distIn) {
        double[] pose = odometry.poseAt(captureTimeMs);
        if (pose == null || !odometry.isPoseValid() || !Double.isFinite(distIn)
                || distIn < 1.0 || distIn > MAX_DISTANCE_IN) {
            poseHistoryMisses++;
            return null;
        }
        return TurretMath.fieldPointFromBearing(pose, bearingDeg, distIn);
    }

    /** Refines the field-anchored target with one field-space observation. */
    public boolean updateFromFieldMeasurement(double nowMs, double[] meas, String source) {
        if (meas == null || meas.length < 2
                || !Double.isFinite(meas[0]) || !Double.isFinite(meas[1])) {
            return false;
        }
        measX = meas[0];
        measY = meas[1];
        if (valid) {
            double[] currentPose = odometry.currentPose();
            double[] predicted = TurretMath.bearingDistanceTo(currentPose, x, y);
            double[] measured = TurretMath.bearingDistanceTo(currentPose, meas[0], meas[1]);
            residDeg = TurretMath.wrapDeg(measured[0] - predicted[0]);
            residIn = Math.hypot(meas[0] - x, meas[1] - y);
            if (Math.abs(residDeg) > FUSION_REJECT_DEG || residIn > FUSION_REJECT_IN) {
                boolean pendingExpired = pendingLastMs < 0
                        || nowMs - pendingLastMs > FUSION_CONFIRM_MAX_GAP_MS;
                boolean matchesPending = !pendingExpired
                        && source.equals(pendingSource)
                        && Double.isFinite(pendingX) && Double.isFinite(pendingY)
                        && Math.hypot(meas[0] - pendingX, meas[1] - pendingY)
                        <= FUSION_CONFIRM_MATCH_IN;
                if (!matchesPending) {
                    pendingX = meas[0];
                    pendingY = meas[1];
                    pendingFrames = 1;
                    pendingSource = source;
                } else {
                    pendingFrames++;
                    double pendingGain = 1.0 / pendingFrames;
                    pendingX += pendingGain * (meas[0] - pendingX);
                    pendingY += pendingGain * (meas[1] - pendingY);
                }
                pendingLastMs = nowMs;
                if (pendingFrames < FUSION_RESEED_CONFIRM_FRAMES) {
                    if (pendingFrames == 1) {
                        events.event(String.format(java.util.Locale.US,
                                "FUSION_OUTLIER_HELD source=%s residDeg=%+.1f residIn=%.1f",
                                source, residDeg, residIn));
                    }
                    return false;
                }
                reseeds++;
                events.event(String.format(java.util.Locale.US,
                        "FUSION_RESEED_CONFIRMED source=%s residDeg=%+.1f residIn=%.1f frames=%d speed=%.1f hdgRate=%.1f",
                        source, residDeg, residIn, pendingFrames, motion.getSpeedInPerSec(),
                        Math.toDegrees(odometry.getHeadingRateRadPerSec())));
                x = pendingX;
                y = pendingY;
                frames = 1;
                clearPending();
            } else {
                clearPending();
                x += FIELD_TARGET_FILTER_ALPHA * (meas[0] - x);
                y += FIELD_TARGET_FILTER_ALPHA * (meas[1] - y);
                frames++;
            }
        } else {
            x = meas[0];
            y = meas[1];
            frames = 1;
            valid = true;
            residDeg = Double.NaN;
            residIn = Double.NaN;
            clearPending();
            events.event(String.format(java.util.Locale.US,
                    "FUSION_SEED source=%s field=(%.1f, %.1f)", source, x, y));
        }
        return true;
    }

    /** Refines the target directly from the selected CELL at capture time. */
    public boolean updateFromFrame(
            double nowMs, double captureTimeMs, double bearingDeg, double distIn) {
        return updateFromFieldMeasurement(nowMs,
                fieldMeasurementFromFrame(captureTimeMs, bearingDeg, distIn),
                "target");
    }

    public void clearPending() {
        pendingX = Double.NaN;
        pendingY = Double.NaN;
        pendingLastMs = -1;
        pendingFrames = 0;
        pendingSource = "";
    }

    /** Forget the saved hive (new alliance, odometry resync, full re-calibration). */
    public void invalidate() {
        valid = false;
    }

    /** Logs how far the saved target is from the live vision target this frame. */
    public void noteVisionTargetTicks(double measuredTargetTicks) {
        minusMeasTicks = Double.isNaN(targetTicks)
                ? Double.NaN : targetTicks - measuredTargetTicks;
    }

    private double odometryBearingRateDegPerSec() {
        return odometryTranslationRateDegPerSec() + odometryTurnRateDegPerSec();
    }

    /** Part of the bearing rate caused by the robot driving (pivot translation). */
    private double odometryTranslationRateDegPerSec() {
        if (!odometry.isMotionActive() || !Double.isFinite(bearingDeg)
                || !Double.isFinite(distanceIn) || distanceIn < 1.0) {
            return 0;
        }
        double bearingRad = Math.toRadians(ODOMETRY_BEARING_SIGN * bearingDeg);
        double pivotForwardVelocity = odometry.getForwardVelocityInPerSec()
                - odometry.getHeadingRateRadPerSec() * OdometryConfig.TURRET_PIVOT_LEFT_IN;
        double pivotLeftVelocity = odometry.getLeftVelocityInPerSec()
                + odometry.getHeadingRateRadPerSec() * OdometryConfig.TURRET_PIVOT_FORWARD_IN;
        double translationRateRadPerSec = (Math.sin(bearingRad) * pivotForwardVelocity
                - Math.cos(bearingRad) * pivotLeftVelocity) / distanceIn;
        return Math.toDegrees(ODOMETRY_BEARING_SIGN * translationRateRadPerSec);
    }

    /** Part of the bearing rate caused by the robot turning. */
    private double odometryTurnRateDegPerSec() {
        if (!odometry.isMotionActive() || !Double.isFinite(bearingDeg)
                || !Double.isFinite(distanceIn) || distanceIn < 1.0) {
            return 0;
        }
        return Math.toDegrees(ODOMETRY_BEARING_SIGN * -odometry.getHeadingRateRadPerSec());
    }

    /** Every loop: where should the turret point RIGHT NOW according to odometry. */
    public void updatePrediction() {
        predictionLeadDeg = 0;
        // A bad/stale Pinpoint sample must pause field tracking, not erase the
        // field point. Tracking resumes automatically when odometry recovers.
        if (!valid || !odometry.isPoseValid()) {
            bearingDeg = distanceIn = targetTicks = Double.NaN;
            prevBearingMs = -1;
            rateDps = 0;
            minusMeasTicks = Double.NaN;
            return;
        }
        double[] bd = TurretMath.bearingDistanceTo(odometry.currentPose(), x, y);
        bearingDeg = bd[0];
        distanceIn = bd[1];
        if (!Double.isFinite(distanceIn)
                || distanceIn < 1.0 || distanceIn > MAX_DISTANCE_IN) {
            // Preserve the field anchor in case odometry becomes sane again.
            bearingDeg = distanceIn = targetTicks = Double.NaN;
            prevBearingMs = -1;
            rateDps = 0;
            return;
        }
        bankAim.updateCorrectionForDistance(distanceIn);

        boolean odometryMotionActive = odometry.isMotionActive();
        if (!odometryMotionActive) {
            rateDps = 0;
            translationRateDps = 0;
            prevBearingMs = odometry.getLastReadMs();
        } else if (prevBearingMs < 0 || odometry.getLastReadMs() > prevBearingMs) {
            double rate = TurretMath.clamp(odometryBearingRateDegPerSec(),
                    -MAX_TARGET_RATE_DEG_PER_SEC, MAX_TARGET_RATE_DEG_PER_SEC);
            double translationRate = TurretMath.clamp(odometryTranslationRateDegPerSec(),
                    -MAX_TARGET_RATE_DEG_PER_SEC, MAX_TARGET_RATE_DEG_PER_SEC);
            rateDps = prevBearingMs < 0 ? rate
                    : rateDps + FUSION_RATE_FILTER_ALPHA * (rate - rateDps);
            translationRateDps = prevBearingMs < 0 ? translationRate
                    : translationRateDps + FUSION_RATE_FILTER_ALPHA * (translationRate - translationRateDps);
            prevBearingMs = odometry.getLastReadMs();
        }

        predictionLeadDeg = 0;
        shotLeadDeg = 0;
        if (VELOCITY_PREDICTION_ENABLED && odometryMotionActive) {
            // Driving and turning need different leads (Turret Tracking Motion Test 2026-12-18):
            // strafes lagged at 20 ms but were centred at 80 ms; turns over-led at 80 ms.
            double lookaheadS = Math.max(0, VELOCITY_PREDICTION_LOOKAHEAD_MS) / 1000.0;
            double turnLookaheadS = Math.max(0, VELOCITY_PREDICTION_TURN_LOOKAHEAD_MS) / 1000.0;
            double turnRateDps = rateDps - translationRateDps;
            predictionLeadDeg = TurretMath.clamp(
                    translationRateDps * lookaheadS + turnRateDps * turnLookaheadS,
                    -Math.abs(VELOCITY_PREDICTION_MAX_LEAD_DEG),
                    Math.abs(VELOCITY_PREDICTION_MAX_LEAD_DEG));
            // Shoot-on-the-move: the ball keeps the robot's sideways speed, so aim at where the
            // hive appears to be heading by the ball's flight time. Only DRIVING moves the
            // ball sideways (turning in place does not), so only the translation part counts.
            shotLeadDeg = TurretMath.clamp(
                    translationRateDps * Math.max(0, SHOT_FLIGHT_TIME_MS) / 1000.0,
                    -Math.abs(SHOT_LEAD_MAX_DEG), Math.abs(SHOT_LEAD_MAX_DEG));
            predictionLeadDeg += shotLeadDeg;
        }
        targetTicks = AIM_DIRECTION_SIGN
                * (aimCalibration.calibratedBearingDeg(bearingDeg + predictionLeadDeg)
                + bankAim.getCorrectionDeg())
                * TICKS_PER_DEGREE;
    }

    public boolean isValid() { return valid; }
    /**
     * The odometry frame moved by (dx, dy) (vision correction applied): move the saved field
     * point with it so the robot-to-target vector, and so the aim, doesn't jump.
     */
    public void shiftBy(double dx, double dy) {
        if (valid) {
            x += dx;
            y += dy;
        }
        if (Double.isFinite(pendingX)) {
            pendingX += dx;
            pendingY += dy;
        }
    }

    public double getX() { return x; }
    public double getY() { return y; }
    public int getFrames() { return frames; }
    public long getReseeds() { return reseeds; }
    public int getPendingFrames() { return pendingFrames; }
    public double getMeasX() { return measX; }
    public double getMeasY() { return measY; }
    public double getResidDeg() { return residDeg; }
    public double getResidIn() { return residIn; }
    public double getBearingDeg() { return bearingDeg; }
    public double getDistanceIn() { return distanceIn; }
    public double getTargetTicks() { return targetTicks; }
    public double getMinusMeasTicks() { return minusMeasTicks; }
    public double getRateDps() { return rateDps; }
    public double getPredictionLeadDeg() { return predictionLeadDeg; }
    public double getShotLeadDeg() { return shotLeadDeg; }
    public long getPoseHistoryMisses() { return poseHistoryMisses; }
}
