package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.AIM_STABLE_FRAMES;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.LANDMARK_STABLE_FRAMES;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_RESULT_AGE_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.READY_MAX_VELOCITY_TPS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.READY_POSITION_TOL_TICKS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.VISUAL_READY_MAX_AGE_MS;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TrackingState;

/**
 * Ready needs a recent visual correction, a stable source, and a settled
 * turret. Odometry keeps aiming through longer dropouts but is not allowed
 * to advertise shot readiness indefinitely. The feeder remains driver-owned.
 * Also times "auto-aim on -> ready" and "robot stopped -> ready".
 */
public final class AimReadiness {
    private final VisionTracker vision;
    private final ClusterSelector selector;
    private final LandmarkTracker landmarks;
    private final TurretMotorControl motor;
    private final MotionDetector motion;
    private final DistanceFilter distance;
    private final TurretEvents events;

    private boolean aimReady;
    private double autoAimOnMs = -1;
    private double readyAfterStopMs = Double.NaN;
    private double readyAfterEnableMs = Double.NaN;
    /** Last time a direct or landmark source had enough stable frames for readiness. */
    private double lastStableVisualMs = -1;
    private boolean readyReported;

    public AimReadiness(VisionTracker vision, ClusterSelector selector, LandmarkTracker landmarks,
                        TurretMotorControl motor, MotionDetector motion, DistanceFilter distance,
                        TurretEvents events) {
        this.vision = vision;
        this.selector = selector;
        this.landmarks = landmarks;
        this.motor = motor;
        this.motion = motion;
        this.distance = distance;
        this.events = events;
    }

    public void onAutoAimChanged(boolean enabled, double nowMs) {
        autoAimOnMs = enabled ? nowMs : -1;
        readyAfterEnableMs = Double.NaN;
        readyAfterStopMs = Double.NaN;
        readyReported = false;
    }

    public void onRobotStopped() {
        readyAfterStopMs = Double.NaN;
        readyReported = false;
    }

    public void clearReady() {
        aimReady = false;
    }

    public void reset() {
        aimReady = false;
        lastStableVisualMs = -1;
    }

    public void update(double nowMs, int currentTicks, boolean autoAimEnabled,
                       TrackingState trackingState) {
        boolean briefVisionDropout = trackingState == TrackingState.HOLD
                && selector.getPendingFrames() == 0
                && vision.getLastTargetSeenMs() >= 0
                && nowMs - vision.getLastTargetSeenMs() <= MAX_RESULT_AGE_MS;
        boolean targetKnown = trackingState == TrackingState.VISION
                || trackingState == TrackingState.LANDMARK
                || trackingState == TrackingState.ODOMETRY
                || briefVisionDropout;
        boolean currentVisualStable = (trackingState == TrackingState.LANDMARK
                && landmarks.getStableFrames() >= LANDMARK_STABLE_FRAMES)
                || (trackingState == TrackingState.VISION
                && vision.getStableAimFrames() >= AIM_STABLE_FRAMES);
        if (currentVisualStable) lastStableVisualMs = nowMs;
        boolean stableVisualRecent = lastStableVisualMs >= 0
                && nowMs - lastStableVisualMs <= Math.max(0, VISUAL_READY_MAX_AGE_MS);
        boolean sourceStable = currentVisualStable
                || ((trackingState == TrackingState.ODOMETRY || briefVisionDropout)
                && stableVisualRecent);
        boolean settled = !autoAimEnabled
                || (Math.abs(motor.getControlTargetTicks() - currentTicks) <= READY_POSITION_TOL_TICKS
                && Math.abs(motor.getFilteredVelocityTps()) <= READY_MAX_VELOCITY_TPS);
        double lastVisualCorrectionMs = Math.max(vision.getLastTargetSeenMs(), landmarks.getLastAssistMs());
        boolean visualCorrectionRecent = lastVisualCorrectionMs >= 0
                && nowMs - lastVisualCorrectionMs <= Math.max(0, VISUAL_READY_MAX_AGE_MS);
        boolean wasReady = aimReady;
        // Reaching a cable-safe soft stop is not the same as reaching the hive.
        // The transfer remains driver-owned, but the LED/telemetry must not claim
        // that an unreachable target is ready to shoot.
        aimReady = targetKnown && sourceStable && settled && visualCorrectionRecent
                && !motor.isTargetClamped();
        if (aimReady && !wasReady && autoAimEnabled) {
            if (autoAimOnMs >= 0 && Double.isNaN(readyAfterEnableMs)) {
                readyAfterEnableMs = nowMs - autoAimOnMs;
            }
            if (motion.isStopped() && motion.getStoppedSinceMs() >= 0 && Double.isNaN(readyAfterStopMs)) {
                readyAfterStopMs = nowMs - motion.getStoppedSinceMs();
            }
            if (!readyReported) {
                readyReported = true;
                events.event(String.format(java.util.Locale.US,
                        "AIM_READY sinceEnable=%.0fms afterStop=%.0fms ticks=%d err=%+.2fdeg dist=%.1f",
                        autoAimOnMs >= 0 ? nowMs - autoAimOnMs : Double.NaN, readyAfterStopMs, currentTicks,
                        vision.getLastVisionErrorDeg(), distance.getFilteredIn()));
            }
        } else if (!aimReady && wasReady) {
            events.event(String.format(java.util.Locale.US,
                    "AIM_LOST visible=%s visErr=%+.2f posErr=%+.1f vel=%+.0f",
                    vision.isTargetVisible(), vision.getLastVisionErrorDeg(), motor.getControlTargetTicks() - currentTicks,
                    motor.getFilteredVelocityTps()));
        }
    }

    public boolean isReady() { return aimReady; }
    public double getReadyAfterStopMs() { return readyAfterStopMs; }
    public double getReadyAfterEnableMs() { return readyAfterEnableMs; }
}
