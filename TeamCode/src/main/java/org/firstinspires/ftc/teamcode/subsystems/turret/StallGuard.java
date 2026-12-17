package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.NEAR_TARGET_STALL_MAX_VELOCITY_TPS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.NEAR_TARGET_STALL_RETRY_DELTA_TICKS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.NEAR_TARGET_STALL_TIMEOUT_MS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.NEAR_TARGET_STALL_WINDOW_TICKS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.POSITION_TOLERANCE_TICKS;

/**
 * If the turret cannot move near the target, stop driving it instead of
 * heating the motor indefinitely. A moved setpoint automatically retries.
 * The limits are pinned safety values in turretSubsystem.
 */
public final class StallGuard {
    private final TurretEvents events;
    private double stallSinceMs = -1;
    private double stallSetpointTicks = Double.NaN;
    private boolean holding;

    public StallGuard(TurretEvents events) {
        this.events = events;
    }

    /** Returns true while the motor must be held at zero power. */
    public boolean update(double positionError, double controlTargetTicks,
                          double targetVelocityTps, double filteredVelocityTps,
                          double nowMs, int currentTicks) {
        double absError = Math.abs(positionError);
        if (holding) {
            boolean setpointMoved = Math.abs(
                    controlTargetTicks - stallSetpointTicks)
                    >= NEAR_TARGET_STALL_RETRY_DELTA_TICKS;
            if (!setpointMoved && absError > POSITION_TOLERANCE_TICKS
                    && absError <= NEAR_TARGET_STALL_WINDOW_TICKS) {
                return true;
            }
            reset();
        }

        boolean nearlyStalled = absError > POSITION_TOLERANCE_TICKS
                && absError <= NEAR_TARGET_STALL_WINDOW_TICKS
                && Math.abs(targetVelocityTps) < 2.0
                && Math.abs(filteredVelocityTps)
                <= NEAR_TARGET_STALL_MAX_VELOCITY_TPS;
        if (!nearlyStalled) {
            stallSinceMs = -1;
            stallSetpointTicks = Double.NaN;
            return false;
        }
        if (stallSinceMs < 0
                || Math.abs(controlTargetTicks - stallSetpointTicks)
                >= NEAR_TARGET_STALL_RETRY_DELTA_TICKS) {
            stallSinceMs = nowMs;
            stallSetpointTicks = controlTargetTicks;
            return false;
        }
        if (nowMs - stallSinceMs < NEAR_TARGET_STALL_TIMEOUT_MS) {
            return false;
        }

        holding = true;
        events.event(String.format(java.util.Locale.US,
                "NEAR_TARGET_STALL_HOLD error=%+.1f target=%.1f ticks=%d",
                positionError, controlTargetTicks, currentTicks));
        return true;
    }

    public void reset() {
        stallSinceMs = -1;
        stallSetpointTicks = Double.NaN;
        holding = false;
    }

    public boolean isHolding() { return holding; }
}
