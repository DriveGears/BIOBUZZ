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
        public final double power;

        Output(double proportional, double damping, double staticFriction, double power) {
            this.proportional = proportional;
            this.damping = damping;
            this.staticFriction = staticFriction;
            this.power = power;
        }
    }

    public Output calculate(
            double positionErrorTicks,
            double targetVelocityTicksPerSecond,
            double measuredVelocityTicksPerSecond,
            double positionKp,
            double velocityKd,
            double staticFrictionPower,
            double positionToleranceTicks) {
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
        return new Output(
                proportional,
                damping,
                staticFriction,
                proportional + damping + staticFriction);
    }
}
