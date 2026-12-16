package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.AIM_DIRECTION_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_TURRET_TICKS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MIN_TURRET_TICKS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TICKS_PER_DEGREE;

import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TrackingState;

/** Logs one event each time a turret state flips (target seen, source, limits, faults). */
public final class TransitionEvents {
    private final VisionTracker vision;
    private final FieldTargetFusion fusion;
    private final TurretMotorControl motor;
    private final TurretEvents events;

    private boolean lastTargetVisible;
    private TrackingState lastTrackingState = TrackingState.MANUAL;
    private boolean lastAtLimit;
    private boolean lastClamped;
    private boolean lastWrapped;
    private boolean lastHardLimitFault;

    public TransitionEvents(VisionTracker vision, FieldTargetFusion fusion,
                            TurretMotorControl motor, TurretEvents events) {
        this.vision = vision;
        this.fusion = fusion;
        this.motor = motor;
        this.events = events;
    }

    public void update(int currentTicks, TrackingState trackingState,
                       String trackingStateReason, boolean hardLimitFault) {
        if (vision.isTargetVisible() != lastTargetVisible) {
            lastTargetVisible = vision.isTargetVisible();
            events.event("TARGET_" + (vision.isTargetVisible() ? "ACQUIRED tags=" + vision.getVisibleTagIds() : "LOST"));
        }
        if (trackingState != lastTrackingState) {
            events.event("TRACKING_STATE " + lastTrackingState + " -> "
                    + trackingState + " (" + trackingStateReason + ")");
            lastTrackingState = trackingState;
        }
        if (motor.isTargetClamped() != lastClamped) {
            lastClamped = motor.isTargetClamped();
            double eventBearingDeg = Double.isFinite(fusion.getBearingDeg())
                    ? fusion.getBearingDeg() : vision.getLastRobotBearingDeg();
            double firstLimitDeg = MIN_TURRET_TICKS
                    / (AIM_DIRECTION_SIGN * TICKS_PER_DEGREE);
            double secondLimitDeg = MAX_TURRET_TICKS
                    / (AIM_DIRECTION_SIGN * TICKS_PER_DEGREE);
            events.event(motor.isTargetClamped() ? String.format(java.util.Locale.US,
                    "TARGET_OUT_OF_RANGE bearing=%.1f deg reachable=[%.1f, %.1f] deg; turn robot toward hive",
                    eventBearingDeg,
                    Math.min(firstLimitDeg, secondLimitDeg),
                    Math.max(firstLimitDeg, secondLimitDeg))
                    : "TARGET_IN_RANGE");
        }
        if (motor.isTargetWrapped() != lastWrapped) {
            lastWrapped = motor.isTargetWrapped();
            if (motor.isTargetWrapped()) {
                events.event(String.format(java.util.Locale.US,
                        "TARGET_WRAPPED requested=%+.1f ticks resolved=%+.1f ticks",
                        motor.getRequestedTargetTicks(), motor.getControlTargetTicks()));
            }
        }
        boolean atLimit = currentTicks <= MIN_TURRET_TICKS || currentTicks >= MAX_TURRET_TICKS;
        if (atLimit != lastAtLimit) {
            lastAtLimit = atLimit;
            events.event("SOFT_LIMIT " + (atLimit ? "HIT ticks=" + currentTicks : "CLEARED"));
        }
        if (hardLimitFault != lastHardLimitFault) {
            lastHardLimitFault = hardLimitFault;
            events.event(hardLimitFault
                    ? "HARD_LIMIT_FAULT ticks=" + currentTicks + " AUTO_BLOCKED_MANUAL_INWARD_ONLY"
                    : "HARD_LIMIT_FAULT_CLEARED");
        }
    }
}
