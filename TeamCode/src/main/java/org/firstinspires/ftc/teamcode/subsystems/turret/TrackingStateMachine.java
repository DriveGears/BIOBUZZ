package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_RESULT_AGE_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_FUSION_ENABLED;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TrackingState;

/**
 * Selects exactly one command source. Vision always wins while visible.
 * A very short dropout holds the last vision setpoint so a single missed
 * camera frame cannot make the command chatter between vision and odometry.
 * A real loss then falls back to the saved field target through odometry.
 */
public final class TrackingStateMachine {
    private final VisionTracker vision;
    private final ClusterSelector selector;
    private final LandmarkTracker landmarks;
    private final FieldTargetFusion fusion;
    private final OdometryTracker odometry;

    private TrackingState state = TrackingState.MANUAL;
    private String reason = "manual control";
    /** True while a saved field-space hive is driving aim without live vision. */
    private boolean odometryTrackingActive;

    public TrackingStateMachine(VisionTracker vision, ClusterSelector selector,
                                LandmarkTracker landmarks, FieldTargetFusion fusion,
                                OdometryTracker odometry) {
        this.vision = vision;
        this.selector = selector;
        this.landmarks = landmarks;
        this.fusion = fusion;
        this.odometry = odometry;
    }

    public void update(double nowMs, boolean hardLimitFault, boolean autoAimEnabled) {
        if (hardLimitFault) {
            state = TrackingState.FAULT;
            reason = "encoder outside hard limit";
        } else if (!autoAimEnabled) {
            state = TrackingState.MANUAL;
            reason = "driver control";
        } else if (vision.isTargetVisible()) {
            state = TrackingState.VISION;
            reason = "fresh allowed AprilTag";
        } else if (selector.getPendingFrames() > 0) {
            state = TrackingState.HOLD;
            reason = "confirming upward CELL switch";
        } else if (ODOMETRY_FUSION_ENABLED
                && landmarks.isActive()
                && landmarks.getLastAssistMs() >= 0
                && nowMs - landmarks.getLastAssistMs() <= MAX_RESULT_AGE_MS
                && fusion.isValid() && odometry.isPoseValid() && Double.isFinite(fusion.getTargetTicks())) {
            state = TrackingState.LANDMARK;
            reason = "non-target tag correcting saved CELL";
        } else if (vision.getLastTargetSeenMs() >= 0
                && nowMs - vision.getLastTargetSeenMs() <= MAX_RESULT_AGE_MS
                && !odometry.isMotionActive()) {
            state = TrackingState.HOLD;
            reason = "brief vision dropout";
        } else if (ODOMETRY_FUSION_ENABLED
                && fusion.isValid()
                && odometry.isPoseValid() && Double.isFinite(fusion.getTargetTicks())) {
            state = TrackingState.ODOMETRY;
            reason = "reacquiring saved hive with odometry";
        } else {
            state = TrackingState.HOLD;
            if (!fusion.isValid()) {
                reason = "no saved hive";
            } else if (!odometry.isPoseValid()) {
                reason = "odometry unavailable";
            } else {
                reason = "fallback disabled or invalid";
            }
        }
        odometryTrackingActive = state == TrackingState.ODOMETRY;
    }

    public void clearOdometryTracking() {
        odometryTrackingActive = false;
    }

    public TrackingState getState() { return state; }
    public String getReason() { return reason; }
    public boolean isOdometryTrackingActive() { return odometryTrackingActive; }
}
