package org.firstinspires.ftc.teamcode.subsystems.turret;

import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.TrackingState;

/**
 * goBILDA RGB Indicator Light solid colors with Hardware's 600-2400 us range.
 * Every value is deliberately inside the approximately 1100-1900 us color
 * band rather than on an OFF boundary.
 *
 * Blue   = manual aim
 * Red    = auto aim is not settled
 * Yellow = settled using saved odometry target; no live Limelight confidence
 * Green  = settled with a stable live Limelight target
 */
public final class TurretIndicator {
    private static final double ALIGNING_POSITION = 0.300;    // ~1140 us: red
    private static final double ODOMETRY_POSITION = 0.389;    // ~1300 us: yellow
    private static final double VISION_LOCK_POSITION = 0.500; // 1500 us: green
    private static final double MIN_POSITION_CHANGE = 0.004;

    private final Hardware robot;
    private double position = Double.NaN;

    public TurretIndicator(Hardware robot) {
        this.robot = robot;
    }

    public void update(boolean autoAimEnabled, boolean aimReady, TrackingState state) {
        double next;
        if (!autoAimEnabled) {
            next = turretSubsystem.LED_MANUAL_POSITION;
        } else if (aimReady && state == TrackingState.VISION) {
            // Green is reserved for a stable, currently visible Limelight target.
            next = VISION_LOCK_POSITION;
        } else if (aimReady && (state == TrackingState.LANDMARK
                || state == TrackingState.ODOMETRY)) {
            // Settled from saved target state without direct target-tag confidence.
            next = ODOMETRY_POSITION;
        } else {
            next = ALIGNING_POSITION;
        }
        write(next);
    }

    public void write(double next) {
        position = next;
        if (!robot.isShooterIndicatorEnabled()) {
            if (robot.shooterLed.isPwmEnabled()) robot.shooterLed.setPwmDisable();
            return;
        }
        boolean pwmEnabled = robot.shooterLed.isPwmEnabled();
        if (pwmEnabled
                && Double.isFinite(position)
                && Math.abs(next - robot.shooterLed.getPosition()) < MIN_POSITION_CHANGE) {
            return;
        }
        if (!pwmEnabled) robot.shooterLed.setPwmEnable();
        robot.shooterLed.setPosition(next);
    }

    public double getPosition() { return position; }

    public double getPulseUs() {
        return Hardware.SHOOTER_LED_PWM_MIN_US
                + position * (Hardware.SHOOTER_LED_PWM_MAX_US
                - Hardware.SHOOTER_LED_PWM_MIN_US);
    }
}
