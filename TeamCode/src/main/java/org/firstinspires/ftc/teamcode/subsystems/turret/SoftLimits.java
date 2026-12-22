package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.HARD_LIMIT_OVERRUN_TICKS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.LIMIT_SWING_HOLD_TICKS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.LIMIT_TARGET_INSET_TICKS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MAX_TURRET_TICKS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MIN_TURRET_TICKS;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.MOTOR_DIRECTION_SIGN;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TURRET_TICKS_PER_REVOLUTION;

/** Keeps turret power and targets inside the cable-safe encoder range (pinned in turretSubsystem). */
public final class SoftLimits {
    /** Stop selected while the requested bearing crosses the turret's unreachable sector. */
    private double blindSectorHoldTicks = Double.NaN;

    /** Blocks power that would push past a soft stop; past a hard limit, only inward power. */
    public static double limitPower(double power, int currentTicks) {
        double tickDirection = MOTOR_DIRECTION_SIGN * power;
        // Beyond a hard limit, block outward power but still allow a slow manual
        // recovery toward the legal range. Automatic control remains disabled.
        if (currentTicks < MIN_TURRET_TICKS - HARD_LIMIT_OVERRUN_TICKS) {
            return tickDirection > 0 ? power : 0;
        }
        if (currentTicks > MAX_TURRET_TICKS + HARD_LIMIT_OVERRUN_TICKS) {
            return tickDirection < 0 ? power : 0;
        }
        if (currentTicks >= MAX_TURRET_TICKS && tickDirection > 0) return 0;
        if (currentTicks <= MIN_TURRET_TICKS && tickDirection < 0) return 0;
        return power;
    }

    /** True when the encoder is past a soft limit by more than the allowed overrun. */
    public static boolean isHardLimitFault(int currentTicks) {
        return currentTicks < MIN_TURRET_TICKS - HARD_LIMIT_OVERRUN_TICKS
                || currentTicks > MAX_TURRET_TICKS + HARD_LIMIT_OVERRUN_TICKS;
    }

    /**
     * Maps an angular target to the closest equivalent encoder target inside
     * the physical soft stops, then keeps it LIMIT_TARGET_INSET_TICKS inside them
     * so the controller settles instead of bouncing off a stop. If no equivalent
     * revolution is reachable, hold the stop the turret is already near (unless
     * the aim is more than LIMIT_SWING_HOLD_TICKS from it), else the stop nearest
     * by angle: a target just past -390 holds near -390, never the opposite stop.
     */
    public double resolveTarget(double requestedTicks, double currentTicks) {
        if (!Double.isFinite(requestedTicks)) {
            blindSectorHoldTicks = Double.NaN;
            return TurretMath.clamp(currentTicks, MIN_TURRET_TICKS, MAX_TURRET_TICKS);
        }
        double revolution = Math.abs(TURRET_TICKS_PER_REVOLUTION);
        if (revolution < 1e-6) {
            blindSectorHoldTicks = Double.NaN;
            return TurretMath.clamp(requestedTicks, MIN_TURRET_TICKS, MAX_TURRET_TICKS);
        }

        long firstTurn = (long) Math.ceil(
                (MIN_TURRET_TICKS - requestedTicks) / revolution);
        long lastTurn = (long) Math.floor(
                (MAX_TURRET_TICKS - requestedTicks) / revolution);
        if (firstTurn <= lastTurn) {
            blindSectorHoldTicks = Double.NaN;
            double best = requestedTicks + firstTurn * revolution;
            double bestTravel = Math.abs(best - currentTicks);
            for (long turn = firstTurn + 1; turn <= lastTurn; turn++) {
                double candidate = requestedTicks + turn * revolution;
                double travel = Math.abs(candidate - currentTicks);
                if (travel < bestTravel) {
                    best = candidate;
                    bestTravel = travel;
                }
            }
            return insetClamp(best);
        }

        // No equivalent angle is physically reachable: the target is behind
        // the turret's cable-safe sector. Select the stop nearest by angle once
        // and hold it through the bearing's +/-360 representation change. This
        // prevents +MAX <-> MIN command flips while retaining full odometry
        // tracking as soon as the target re-enters the reachable sector.
        if (!Double.isFinite(blindSectorHoldTicks)) {
            // Pick the stop by angle, not by tick number: comparing ticks once chose +330 for
            // a target 2 deg past -390 and swung the turret ~340 deg (20261222_120217_auto).
            // Prefer the stop the turret is already near while the aim is within
            // LIMIT_SWING_HOLD_TICKS of it, so small aim changes don't swing it across.
            double toMin = angularDistanceTicks(requestedTicks, MIN_TURRET_TICKS, revolution);
            double toMax = angularDistanceTicks(requestedTicks, MAX_TURRET_TICKS, revolution);
            boolean nearMin = Math.abs(currentTicks - MIN_TURRET_TICKS)
                    <= Math.abs(currentTicks - MAX_TURRET_TICKS);
            double toNear = nearMin ? toMin : toMax;
            double stop;
            if (toNear <= LIMIT_SWING_HOLD_TICKS || Math.abs(toMin - toMax) < 1e-6) {
                stop = nearMin ? MIN_TURRET_TICKS : MAX_TURRET_TICKS;
            } else {
                stop = toMin < toMax ? MIN_TURRET_TICKS : MAX_TURRET_TICKS;
            }
            blindSectorHoldTicks = insetClamp(stop);
        }
        return blindSectorHoldTicks;
    }

    /** Clamps a target to the soft limits pulled in by LIMIT_TARGET_INSET_TICKS. */
    static double insetClamp(double ticks) {
        return TurretMath.clamp(ticks,
                MIN_TURRET_TICKS + LIMIT_TARGET_INSET_TICKS, MAX_TURRET_TICKS - LIMIT_TARGET_INSET_TICKS);
    }

    /** Shortest angular distance between two encoder targets, in ticks (0..revolution/2). */
    static double angularDistanceTicks(double aTicks, double bTicks, double revolution) {
        double d = Math.abs(aTicks - bTicks) % revolution;
        return Math.min(d, revolution - d);
    }

    public void clearBlindSectorHold() {
        blindSectorHoldTicks = Double.NaN;
    }
}
