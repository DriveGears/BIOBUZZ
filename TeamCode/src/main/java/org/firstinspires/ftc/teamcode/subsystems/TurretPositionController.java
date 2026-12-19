package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Pure turret motor controller. Target selection, vision, odometry, limits,
 * and hardware writes deliberately live outside this class.
 */
public final class TurretPositionController {

    public static final class Output {
        public final double proportional;
        public final double damping;
        public final double staticFriction;
        /** Tracking feedforward: power to keep the turret moving at the target's speed. */
        public final double feedforward;
        public final double power;

        Output(double proportional, double damping, double staticFriction, double power) {
            this(proportional, damping, staticFriction, 0, power);
        }

        Output(double proportional, double damping, double staticFriction, double feedforward,
               double power) {
            this.proportional = proportional;
            this.damping = damping;
            this.staticFriction = staticFriction;
            this.feedforward = feedforward;
            this.power = power;
        }
    }

    /** Below this target speed (ticks/s) there is no tracking feedforward. */
    public static final double FF_START_TPS = 15.0;
    /** Feedforward ramps to full by this target speed, so it never switches on with a jolt. */
    public static final double FF_FULL_TPS = 55.0;

    public Output calculate(
            double positionErrorTicks,
            double targetVelocityTicksPerSecond,
            double measuredVelocityTicksPerSecond,
            double positionKp,
            double velocityKd,
            double staticFrictionPower,
            double positionToleranceTicks) {
        return calculate(positionErrorTicks, targetVelocityTicksPerSecond,
                measuredVelocityTicksPerSecond, positionKp, velocityKd, staticFrictionPower,
                positionToleranceTicks, 0);
    }

    /**
     * @param trackingFeedforwardPower power that keeps the turret moving against its belt
     *        friction, applied in the direction of the target's motion. The belt drive is
     *        friction-dominated (2026-12-19 logs: ~0.14-0.25 power at every speed from 25 to
     *        500 tps), so it is a constant push, ramped in from FF_START_TPS to FF_FULL_TPS.
     */
    public Output calculate(
            double positionErrorTicks,
            double targetVelocityTicksPerSecond,
            double measuredVelocityTicksPerSecond,
            double positionKp,
            double velocityKd,
            double staticFrictionPower,
            double positionToleranceTicks,
            double trackingFeedforwardPower) {
        boolean withinPositionTolerance = Math.abs(positionErrorTicks)
                <= Math.max(0, positionToleranceTicks);
        if (withinPositionTolerance && Math.abs(targetVelocityTicksPerSecond) < 2.0
                && Math.abs(measuredVelocityTicksPerSecond) < 2.0) {
            return new Output(0, 0, 0, 0);
        }

        double proportional = withinPositionTolerance ? 0 : positionKp * positionErrorTicks;
        // Damping relative to the requested velocity both damps overshoot while stopped
        // and supplies the velocity feedforward needed to follow a moving target.
        double damping = velocityKd
                * (targetVelocityTicksPerSecond - measuredVelocityTicksPerSecond);
        double motionDemand = proportional + damping;
        // Breakaway power only when the turret really has to move: outside the tolerance,
        // or following a moving target. Inside the tolerance with a still target, damping
        // alone came from encoder noise and the full breakaway push in its direction kicked
        // the turret a tick away, then back (11 flips/s in 20261218_141230_teleop).
        boolean needsMotion = !withinPositionTolerance
                || Math.abs(targetVelocityTicksPerSecond) >= 2.0;
        double staticFriction = !needsMotion || staticFrictionPower == 0 || motionDemand == 0 ? 0
                : Math.copySign(Math.abs(staticFrictionPower), motionDemand);
        double speed = Math.abs(targetVelocityTicksPerSecond);
        double ramp = Math.max(0, Math.min(1, (speed - FF_START_TPS) / (FF_FULL_TPS - FF_START_TPS)));
        double feedforward = Math.copySign(Math.abs(trackingFeedforwardPower) * ramp,
                targetVelocityTicksPerSecond);
        if (ramp == 0) feedforward = 0;
        return new Output(
                proportional,
                damping,
                staticFriction,
                feedforward,
                proportional + damping + staticFriction + feedforward);
    }
}
