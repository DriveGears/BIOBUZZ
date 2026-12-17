package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MOVING_HEADING_DEG_PER_S;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MOVING_SPEED_IN_PER_S;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.STOPPED_HEADING_DEG_PER_S;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.STOPPED_SPEED_IN_PER_S;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.STOP_DEBOUNCE_MS;

/** Robot stopped/moving from Pinpoint speeds, with hysteresis + debounce (times "stop -> ready"). */
public final class MotionDetector {
    private final TurretEvents events;
    private double speedInPerSec;
    private boolean stopped = true;
    private double stoppedSinceMs = -1;
    private double stopCandidateSinceMs = -1, moveCandidateSinceMs = -1;

    public MotionDetector(TurretEvents events) {
        this.events = events;
    }

    /** Returns true on the loop the robot is declared stopped. Logs ROBOT_MOVING itself. */
    public boolean update(double nowMs, OdometryTracker odometry) {
        if (!odometry.isRateValid()) return false;
        speedInPerSec = Math.hypot(odometry.getForwardVelocityInPerSec(),
                odometry.getLeftVelocityInPerSec());
        double hr = Math.abs(Math.toDegrees(odometry.getHeadingRateRadPerSec()));
        boolean stillNow = speedInPerSec < STOPPED_SPEED_IN_PER_S && hr < STOPPED_HEADING_DEG_PER_S;
        boolean movingNow = speedInPerSec > MOVING_SPEED_IN_PER_S || hr > MOVING_HEADING_DEG_PER_S;

        stopCandidateSinceMs = stillNow ? (stopCandidateSinceMs < 0 ? nowMs : stopCandidateSinceMs) : -1;
        moveCandidateSinceMs = movingNow ? (moveCandidateSinceMs < 0 ? nowMs : moveCandidateSinceMs) : -1;

        if (!stopped && stopCandidateSinceMs >= 0
                && nowMs - stopCandidateSinceMs >= STOP_DEBOUNCE_MS) {
            stopped = true;
            // Credit the stop to when it really began, not after the debounce.
            stoppedSinceMs = stopCandidateSinceMs;
            return true;
        } else if (stopped && moveCandidateSinceMs >= 0
                && nowMs - moveCandidateSinceMs >= STOP_DEBOUNCE_MS) {
            stopped = false;
            stoppedSinceMs = -1;
            events.event(String.format(java.util.Locale.US,
                    "ROBOT_MOVING speed=%.1f in/s hdgRate=%.1f", speedInPerSec, hr));
        }
        return false;
    }

    public double getSpeedInPerSec() { return speedInPerSec; }
    public boolean isStopped() { return stopped; }
    public double getStoppedSinceMs() { return stoppedSinceMs; }
}
