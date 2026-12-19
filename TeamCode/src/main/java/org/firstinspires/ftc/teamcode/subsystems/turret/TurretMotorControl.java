package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.AIM_DIRECTION_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_RESULT_AGE_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_TARGET_RATE_DEG_PER_SEC;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_TURRET_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MOTOR_DIRECTION_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MOTOR_VELOCITY_FILTER_ALPHA;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_FUSION_ENABLED;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.POSITION_KP;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.POSITION_TOLERANCE_TICKS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.STATIC_FRICTION_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TICKS_PER_DEGREE;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.VELOCITY_KD;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TRACKING_FEEDFORWARD_POWER;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.VISUAL_READY_MAX_AGE_MS;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.subsystems.TurretPositionController;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TrackingState;

/**
 * Turns the active aim source into motor power: choose the target ticks,
 * keep them reachable, run the position controller, then apply the stall
 * guard and soft stops. Also owns manual power and the motor velocity filter.
 */
public final class TurretMotorControl {
    private final DcMotorEx motor;
    private final VisionTracker vision;
    private final FieldTargetFusion fusion;
    private final LandmarkTracker landmarks;
    private final OdometryTracker odometry;
    private final AimCalibration aimCalibration;
    private final TurretPositionController positionController = new TurretPositionController();
    private final StallGuard stallGuard;
    private final SoftLimits softLimits = new SoftLimits();

    private double manualPower;
    private double targetTicks;
    /** Reachable encoder representation of targetTicks, after wrapping/clamping. */
    private double controlTargetTicks;
    private double targetVelocityTicksPerSecond;
    private boolean targetTicksInitialized;
    private double appliedPower;
    private double filteredVelocityTps;
    private double rawVelocityTps;
    private boolean velocityInitialized;
    private double lastWrittenPower = Double.NaN;
    private boolean targetClamped;
    private boolean targetWrapped;
    private double dbgVisionMotionDeltaDeg;
    private double dbgRequestedTargetTicks;
    private double dbgP, dbgD, dbgStiction, dbgScale, dbgRawPower, dbgFeedforward;
    private double dbgDesiredPower;
    private boolean dbgSaturated;

    public TurretMotorControl(DcMotorEx motor, VisionTracker vision, FieldTargetFusion fusion,
                              LandmarkTracker landmarks, OdometryTracker odometry,
                              AimCalibration aimCalibration, TurretEvents events) {
        this.motor = motor;
        this.vision = vision;
        this.fusion = fusion;
        this.landmarks = landmarks;
        this.odometry = odometry;
        this.aimCalibration = aimCalibration;
        this.stallGuard = new StallGuard(events);
    }

    public void setManualPower(double power) {
        manualPower = TurretMath.clamp(power, -MAX_TURRET_POWER, MAX_TURRET_POWER);
    }

    public void updateFilteredVelocity() {
        double rawVelocity = motor.getVelocity();
        rawVelocityTps = rawVelocity;
        if (!velocityInitialized) {
            filteredVelocityTps = rawVelocity;
            velocityInitialized = true;
            return;
        }
        filteredVelocityTps += MOTOR_VELOCITY_FILTER_ALPHA
                * (rawVelocity - filteredVelocityTps);
    }

    public void applyAutomatic(double nowMs, int currentTicks, TrackingState trackingState) {
        if (!targetTicksInitialized) targetTicks = currentTicks;
        dbgVisionMotionDeltaDeg = 0;

        if (trackingState == TrackingState.FAULT) {
            targetTicks = currentTicks;
            targetTicksInitialized = true;
            targetVelocityTicksPerSecond = 0;
            controlTargetTicks = currentTicks;
            appliedPower = 0;
            writePower(0);
            return;
        }

        if (trackingState == TrackingState.VISION
                && Double.isFinite(vision.getVisionTargetTicks())) {
            targetTicks = vision.getVisionTargetTicks();
            targetTicksInitialized = true;
            targetVelocityTicksPerSecond = 0;
            if (vision.isDirectVisionFusionTrusted() && odometry.isMotionActive()
                    && vision.getVisionSolutionTimeMs() >= 0 && Double.isFinite(vision.getVisionSolutionBearingDeg())) {
                double solutionAgeSeconds = TurretMath.clamp((nowMs - vision.getVisionSolutionTimeMs()) / 1000.0,
                        0, MAX_RESULT_AGE_MS / 1000.0);
                dbgVisionMotionDeltaDeg = fusion.getRateDps() * solutionAgeSeconds + fusion.getPredictionLeadDeg();
                targetTicks += AIM_DIRECTION_SIGN * TICKS_PER_DEGREE
                        * (aimCalibration.calibratedBearingDeg(vision.getVisionSolutionBearingDeg() + dbgVisionMotionDeltaDeg)
                        - aimCalibration.calibratedBearingDeg(vision.getVisionSolutionBearingDeg()));
                targetVelocityTicksPerSecond = AIM_DIRECTION_SIGN
                        * TurretMath.clamp(fusion.getRateDps(), -MAX_TARGET_RATE_DEG_PER_SEC, MAX_TARGET_RATE_DEG_PER_SEC)
                        * TICKS_PER_DEGREE;
            }
        } else if (ODOMETRY_FUSION_ENABLED
                && (trackingState == TrackingState.LANDMARK
                || trackingState == TrackingState.ODOMETRY)
                && Double.isFinite(fusion.getTargetTicks())) {
            targetTicks = fusion.getTargetTicks();
            double lastVisualMs = Math.max(vision.getLastTargetSeenMs(), landmarks.getLastAssistMs());
            boolean recentVisualCorrection = lastVisualMs >= 0
                    && nowMs - lastVisualMs <= Math.max(0, VISUAL_READY_MAX_AGE_MS);
            if (trackingState == TrackingState.ODOMETRY && !recentVisualCorrection) {
                targetTicks = AIM_DIRECTION_SIGN * fusion.getBearingDeg() * TICKS_PER_DEGREE;
            }
            targetTicksInitialized = true;
            targetVelocityTicksPerSecond = !odometry.isMotionActive() ? 0 : AIM_DIRECTION_SIGN
                    * TurretMath.clamp(fusion.getRateDps(),
                    -MAX_TARGET_RATE_DEG_PER_SEC, MAX_TARGET_RATE_DEG_PER_SEC)
                    * TICKS_PER_DEGREE;
        } else {
            targetVelocityTicksPerSecond = 0;
        }

        dbgRequestedTargetTicks = targetTicks;
        controlTargetTicks = softLimits.resolveTarget(dbgRequestedTargetTicks, currentTicks);
        targetWrapped = TurretMath.isEquivalentRevolution(
                dbgRequestedTargetTicks, controlTargetTicks)
                && Math.abs(controlTargetTicks - dbgRequestedTargetTicks) > 1e-6;
        targetClamped = !targetWrapped
                && Math.abs(controlTargetTicks - dbgRequestedTargetTicks) > 1e-6;
        if (targetClamped) targetVelocityTicksPerSecond = 0;
        double positionError = controlTargetTicks - currentTicks;

        dbgP = dbgD = dbgStiction = dbgRawPower = dbgDesiredPower = dbgFeedforward = 0;
        dbgScale = 1;
        dbgSaturated = false;
        boolean stallSafetyHolding = stallGuard.update(positionError, controlTargetTicks,
                targetVelocityTicksPerSecond, filteredVelocityTps, nowMs, currentTicks);
        if (stallSafetyHolding) {
            appliedPower = 0;
        } else {
            TurretPositionController.Output output = positionController.calculate(
                    positionError,
                    targetVelocityTicksPerSecond,
                    filteredVelocityTps,
                    POSITION_KP,
                    VELOCITY_KD,
                    STATIC_FRICTION_POWER,
                    POSITION_TOLERANCE_TICKS,
                    TRACKING_FEEDFORWARD_POWER);
            dbgP = output.proportional;
            dbgD = output.damping;
            dbgStiction = output.staticFriction;
            dbgFeedforward = output.feedforward;
            dbgRawPower = output.power;
            appliedPower = MOTOR_DIRECTION_SIGN * output.power;
        }
        dbgDesiredPower = appliedPower;
        dbgSaturated = Math.abs(appliedPower) > MAX_TURRET_POWER;
        appliedPower = SoftLimits.limitPower(
                TurretMath.clamp(appliedPower, -MAX_TURRET_POWER, MAX_TURRET_POWER), currentTicks);
        writePower(appliedPower);
    }

    public void applyManual(int currentTicks) {
        dbgVisionMotionDeltaDeg = 0;
        targetTicksInitialized = false;
        softLimits.clearBlindSectorHold();
        stallGuard.reset();
        dbgP = dbgD = dbgStiction = dbgRawPower = dbgFeedforward = 0;
        dbgDesiredPower = manualPower;
        dbgScale = 1;
        appliedPower = SoftLimits.limitPower(manualPower, currentTicks);
        targetClamped = false;
        targetWrapped = false;
        dbgRequestedTargetTicks = currentTicks;
        controlTargetTicks = currentTicks;
        writePower(appliedPower);
    }

    /** Every setPower is a ~1-2 ms hub command; skip it when nothing meaningful changed. */
    private void writePower(double power) {
        if (Double.isNaN(lastWrittenPower)
                || Math.abs(power - lastWrittenPower) > 0.004
                || (power == 0) != (lastWrittenPower == 0)) {
            motor.setPower(power);
            lastWrittenPower = power;
        }
    }

    /** The next automatic loop starts again from the current position. */
    public void forgetTarget() {
        targetTicksInitialized = false;
    }

    /** Clears the blind-sector hold and the stall guard. */
    public void clearHolds() {
        softLimits.clearBlindSectorHold();
        stallGuard.reset();
    }

    /** forgetTarget() plus clearHolds(). */
    public void resetAim() {
        targetTicksInitialized = false;
        clearHolds();
    }

    /** Power off now (bypasses the write filter). */
    public void stopMotor() {
        motor.setPower(0);
        lastWrittenPower = 0;
    }

    /** After the encoder was re-zeroed: everything restarts at 0 ticks with no power. */
    public void resetAfterZero() {
        targetTicks = 0;
        controlTargetTicks = 0;
        targetVelocityTicksPerSecond = 0;
        resetAim();
        appliedPower = 0;
        manualPower = 0;
        velocityInitialized = false;
    }

    public double getManualPower() { return manualPower; }
    public double getTargetTicks() { return targetTicks; }
    public double getControlTargetTicks() { return controlTargetTicks; }
    public double getTargetVelocityTicksPerSecond() { return targetVelocityTicksPerSecond; }
    public double getAppliedPower() { return appliedPower; }
    public double getFilteredVelocityTps() { return filteredVelocityTps; }
    public double getRawVelocityTps() { return rawVelocityTps; }
    public boolean isTargetClamped() { return targetClamped; }
    public boolean isTargetWrapped() { return targetWrapped; }
    public boolean isStallHolding() { return stallGuard.isHolding(); }
    public double getVisionMotionDeltaDeg() { return dbgVisionMotionDeltaDeg; }
    public double getRequestedTargetTicks() { return dbgRequestedTargetTicks; }
    public double getP() { return dbgP; }
    public double getD() { return dbgD; }
    public double getStiction() { return dbgStiction; }
    public double getFeedforward() { return dbgFeedforward; }
    public double getScale() { return dbgScale; }
    public double getRawPower() { return dbgRawPower; }
    public double getDesiredPower() { return dbgDesiredPower; }
    public boolean isSaturated() { return dbgSaturated; }
}
