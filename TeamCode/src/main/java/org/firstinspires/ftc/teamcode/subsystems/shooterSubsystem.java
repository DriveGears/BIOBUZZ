package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.hardware.Hardware;

/**
 * Flywheel RPM control: battery-compensated feedforward + P + a small I near the target,
 * in software (RUN_WITHOUT_ENCODER).
 *
 * Simplified in clean-v34 from 75accbe: removed the 15000 RPM/s slew limit (never
 * limited anything), kD (was 0), distance bucketing (small RPM changes no longer reset
 * readiness instead), and the transfer-power coupling of the recovery boost.
 */
public class shooterSubsystem {

    /** Shown in logs so a run can be matched to its code. */
    public static final String TUNE_VERSION = "clean-v34-simplified-pidf";

    private static final double TICKS_PER_REV = 28.0;

    /** Fallback when there is no valid range. */
    public static final double COMPETITION_RPM = 2975;
    /** Distance to opening (in) -> RPM, linearly interpolated, held at the ends. */
    public static final double[] SHOT_DISTANCE_IN = {40, 60, 80};
    public static final double[] SHOT_RPM = {2975, 2975, 3000}; // 2925, 2950, 2975 was the original; Kayla Zhao

    public static final double DEFAULT_KP = 0.0018;
    /** Small trim only; a larger integral caused a +100 RPM rebound after each shot. */
    public static final double DEFAULT_KI = 0.00010;
    public static final double DEFAULT_KF = 0.000405;
    public static final double FEEDFORWARD_REFERENCE_VOLTS = 12.0;
    private static final double BATTERY_SAMPLE_SECONDS = 0.25;
    /** Velocity filter strength per 20 ms, so it behaves the same at any loop rate. */
    private static final double VELOCITY_FILTER_ALPHA = 0.65;
    private static final double VELOCITY_FILTER_PERIOD_SECONDS = 0.020;
    /** The encoder occasionally reports impossible upward jumps; hold the last good value. */
    public static final boolean SPIKE_REJECTION_ENABLED = true;
    private static final double MAX_PLAUSIBLE_RISE_RPM_PER_SECOND = 15000.0;
    private static final double SPIKE_QUANTUM_ALLOWANCE_RPM = 43.0;
    private static final int MAX_CONSECUTIVE_SPIKE_REJECTIONS = 3;
    /** Integral only trims small steady errors; it must not build during spin-up. */
    private static final double INTEGRAL_ZONE_RPM = 60.0;
    private static final double MAX_INTEGRAL_SUM = 150.0;
    /** Extra power after a shot drops RPM, on raw velocity, until nearly recovered. */
    public static final double FEED_RECOVERY_POWER_BOOST = 0.15;
    private static final double FEED_RECOVERY_FULL_ERROR_RPM = 250.0;
    private static final double FEED_RECOVERY_MIN_ERROR_RPM = 75.0;
    private static final double FEED_RECOVERY_EXIT_ERROR_RPM = 30.0;

    public static final double MAX_RPM = 3700.0;
    public static final double READY_TOLERANCE_RPM = 32.0;
    public static final double READY_RAW_TOLERANCE_RPM = 50.0;
    public static final double READY_STABLE_SECONDS = 0.16;

    private final Hardware robot;
    private boolean enabled;
    private double targetRpm = COMPETITION_RPM;
    private double kP = DEFAULT_KP, kI = DEFAULT_KI, kF = DEFAULT_KF;

    private double filteredTps;
    private boolean filterInitialized;
    private double lastAcceptedTps;
    private boolean lastAcceptedValid;
    private int consecutiveSpikeRejections, totalSpikeRejections;
    private boolean spikeRejectedThisLoop;
    private boolean fastRecoveryActive;
    private double integralSum, lastErrorTps;
    private double pTerm, iTerm, fTerm, recoveryBoostPower, appliedPower;
    private double batteryVolts = Double.NaN;
    private double voltageScale = 1.0;
    private double batterySampleSeconds = BATTERY_SAMPLE_SECONDS;
    private double readySeconds;
    private boolean atSpeed;

    public shooterSubsystem(Hardware robot) {
        if (SHOT_DISTANCE_IN.length != SHOT_RPM.length || SHOT_DISTANCE_IN.length == 0) {
            throw new IllegalStateException("SHOT_DISTANCE_IN and SHOT_RPM must have equal lengths");
        }
        this.robot = robot;
        robot.outtake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stopFlywheel();
    }

    public void setShooterEnabled(boolean enabled) {
        if (this.enabled == enabled) return;
        this.enabled = enabled;
        if (!enabled) stopFlywheel();
    }

    public boolean isEnabled() { return enabled; }

    public void setTargetForDistance(double distanceIn) {
        setTargetRpm(Double.isFinite(distanceIn) && distanceIn > 0
                ? rpmForDistance(distanceIn) : COMPETITION_RPM);
    }

    public void setTargetRpm(double rpm) {
        double requested = Double.isFinite(rpm) ? clamp(rpm, 0, MAX_RPM) : 0;
        // Range noise moves the table output a few RPM every frame; only a real
        // change in request should restart the ready timer and the integral.
        if (Math.abs(requested - targetRpm) > READY_TOLERANCE_RPM) {
            readySeconds = 0;
            atSpeed = false;
            integralSum = 0;
        }
        targetRpm = requested;
    }

    public double rpmForDistance(double distanceIn) {
        int last = SHOT_DISTANCE_IN.length - 1;
        if (distanceIn <= SHOT_DISTANCE_IN[0]) return SHOT_RPM[0];
        if (distanceIn >= SHOT_DISTANCE_IN[last]) return SHOT_RPM[last];
        for (int i = 0; i < last; i++) {
            if (distanceIn <= SHOT_DISTANCE_IN[i + 1]) {
                double f = (distanceIn - SHOT_DISTANCE_IN[i]) / (SHOT_DISTANCE_IN[i + 1] - SHOT_DISTANCE_IN[i]);
                return SHOT_RPM[i] + f * (SHOT_RPM[i + 1] - SHOT_RPM[i]);
            }
        }
        return SHOT_RPM[last];
    }

    /** Call once per OpMode loop. */
    public void update(double dtSeconds) {
        if (!enabled) return;
        if (targetRpm <= 0) {
            stopFlywheel();
            return;
        }
        double dt = clamp(dtSeconds, 0.001, 0.100);
        batterySampleSeconds += dt;
        if (batterySampleSeconds >= BATTERY_SAMPLE_SECONDS) {
            batterySampleSeconds = 0;
            double volts = robot.readBatteryVolts();
            if (Double.isFinite(volts) && volts >= 9.0 && volts <= 15.0) batteryVolts = volts;
        }
        voltageScale = Double.isFinite(batteryVolts) ? FEEDFORWARD_REFERENCE_VOLTS / batteryVolts : 1.0;

        double targetTps = rpmToTps(targetRpm);
        double rawTps = robot.outtake.getVelocity();
        spikeRejectedThisLoop = SPIKE_REJECTION_ENABLED && lastAcceptedValid
                && tpsToRpm(rawTps - lastAcceptedTps) > MAX_PLAUSIBLE_RISE_RPM_PER_SECOND * dt + SPIKE_QUANTUM_ALLOWANCE_RPM
                && consecutiveSpikeRejections < MAX_CONSECUTIVE_SPIKE_REJECTIONS;
        if (spikeRejectedThisLoop) {
            rawTps = lastAcceptedTps;
            consecutiveSpikeRejections++;
            totalSpikeRejections++;
        } else {
            lastAcceptedTps = rawTps;
            lastAcceptedValid = true;
            consecutiveSpikeRejections = 0;
        }

        // A shot is a sudden RPM drop: react on raw velocity until nearly recovered.
        double rawErrorRpm = tpsToRpm(targetTps - rawTps);
        boolean wasRecovering = fastRecoveryActive;
        if (!fastRecoveryActive && rawErrorRpm >= FEED_RECOVERY_MIN_ERROR_RPM) {
            fastRecoveryActive = true;
        } else if (fastRecoveryActive && rawErrorRpm <= FEED_RECOVERY_EXIT_ERROR_RPM) {
            fastRecoveryActive = false;
        }
        if (!filterInitialized || fastRecoveryActive || wasRecovering) {
            filteredTps = rawTps;
            filterInitialized = true;
        } else {
            double alpha = 1.0 - Math.pow(1.0 - VELOCITY_FILTER_ALPHA, dt / VELOCITY_FILTER_PERIOD_SECONDS);
            filteredTps += alpha * (rawTps - filteredTps);
        }

        double errorTps = targetTps - filteredTps;
        // Integrate only near the target, and drop it when the error changes sign so
        // stored torque doesn't carry the flywheel past the setpoint.
        if (fastRecoveryActive || Math.abs(tpsToRpm(errorTps)) > INTEGRAL_ZONE_RPM
                || errorTps * lastErrorTps < 0) {
            integralSum = 0;
        } else {
            integralSum = clamp(integralSum + errorTps * dt, -MAX_INTEGRAL_SUM, MAX_INTEGRAL_SUM);
        }
        lastErrorTps = errorTps;

        pTerm = kP * errorTps;
        iTerm = kI * integralSum;
        fTerm = kF * targetTps * voltageScale;
        recoveryBoostPower = fastRecoveryActive ? FEED_RECOVERY_POWER_BOOST * clamp(
                (rawErrorRpm - FEED_RECOVERY_EXIT_ERROR_RPM)
                        / (FEED_RECOVERY_FULL_ERROR_RPM - FEED_RECOVERY_EXIT_ERROR_RPM), 0, 1) : 0;
        // Never command reverse: negative power would brake the flywheel.
        appliedPower = clamp(pTerm + iTerm + fTerm + recoveryBoostPower, 0.0, 1.0);
        robot.outtake.setPower(appliedPower);

        boolean onTarget = Math.abs(tpsToRpm(filteredTps) - targetRpm) <= READY_TOLERANCE_RPM
                && Math.abs(tpsToRpm(rawTps) - targetRpm) <= READY_RAW_TOLERANCE_RPM;
        readySeconds = onTarget ? readySeconds + dt : 0;
        atSpeed = readySeconds >= READY_STABLE_SECONDS;
    }

    public boolean isAtSpeed() { return atSpeed; }
    public double getTargetRpm() { return targetRpm; }
    /** No slew limit any more: the commanded RPM is the target while enabled. */
    public double getCommandedRpm() { return enabled ? targetRpm : 0; }
    public double getActualRpm() { return tpsToRpm(robot.outtake.getVelocity()); }
    public double getAppliedPower() { return appliedPower; }
    public double getPTerm() { return pTerm; }
    public double getITerm() { return iTerm; }
    public double getFTerm() { return fTerm; }
    public double getRecoveryBoostPower() { return recoveryBoostPower; }
    public double getKp() { return kP; }
    public double getKi() { return kI; }
    public double getKf() { return kF; }

    /** For the tuning OpMode: changes this instance's gains immediately. */
    public void setPidfGains(double kP, double kI, double kF) {
        this.kP = nonNegative(kP);
        this.kI = nonNegative(kI);
        this.kF = nonNegative(kF);
        resetController();
    }

    public java.util.Map<String, String> configSnapshot() {
        java.util.Map<String, String> c = new java.util.LinkedHashMap<>();
        c.put("shooter.TUNE_VERSION", TUNE_VERSION);
        c.put("shooter.kp", String.valueOf(kP));
        c.put("shooter.ki", String.valueOf(kI));
        c.put("shooter.kf", String.valueOf(kF));
        c.put("shooter.feedforward_reference_volts", String.valueOf(FEEDFORWARD_REFERENCE_VOLTS));
        c.put("shooter.velocity_filter_alpha", String.valueOf(VELOCITY_FILTER_ALPHA));
        c.put("shooter.spike_rejection_enabled", String.valueOf(SPIKE_REJECTION_ENABLED));
        c.put("shooter.integral_zone_rpm", String.valueOf(INTEGRAL_ZONE_RPM));
        c.put("shooter.recovery_boost", String.valueOf(FEED_RECOVERY_POWER_BOOST));
        c.put("shooter.recovery_full_error_rpm", String.valueOf(FEED_RECOVERY_FULL_ERROR_RPM));
        c.put("shooter.recovery_entry_error_rpm", String.valueOf(FEED_RECOVERY_MIN_ERROR_RPM));
        c.put("shooter.recovery_exit_error_rpm", String.valueOf(FEED_RECOVERY_EXIT_ERROR_RPM));
        c.put("shooter.ready_tolerance_rpm", String.valueOf(READY_TOLERANCE_RPM));
        c.put("shooter.ready_raw_tolerance_rpm", String.valueOf(READY_RAW_TOLERANCE_RPM));
        c.put("shooter.ready_stable_seconds", String.valueOf(READY_STABLE_SECONDS));
        c.put("shooter.shot_distance_in", java.util.Arrays.toString(SHOT_DISTANCE_IN));
        c.put("shooter.shot_rpm", java.util.Arrays.toString(SHOT_RPM));
        return c;
    }

    /** Column names match 75accbe so older analysis sheets still import. */
    public void logTo(FlightRecorder r) {
        double actualRpm = getActualRpm();
        r.put("shoot_enabled", enabled);
        r.put("shoot_target_rpm", targetRpm);
        r.put("shoot_cmd_rpm", getCommandedRpm());
        r.put("shoot_actual_rpm", actualRpm);
        r.put("shoot_accepted_rpm", lastAcceptedValid ? tpsToRpm(lastAcceptedTps) : Double.NaN);
        r.put("shoot_spike_rejected", spikeRejectedThisLoop);
        r.put("shoot_spike_rejections_total", totalSpikeRejections);
        r.put("shoot_control_rpm", tpsToRpm(filteredTps));
        r.put("shoot_error_rpm", targetRpm - actualRpm);
        r.put("shoot_at_speed", atSpeed);
        r.put("shoot_ready_ms", readySeconds * 1000.0);
        r.put("shoot_power", appliedPower);
        r.put("shoot_p", pTerm);
        r.put("shoot_i", iTerm);
        r.put("shoot_f", fTerm);
        r.put("shoot_fast_recovery", fastRecoveryActive);
        r.put("shoot_recovery_boost", recoveryBoostPower);
        r.put("shoot_kp_micro", kP * 1e6);
        r.put("shoot_ki_micro", kI * 1e6);
        r.put("shoot_kf_micro", kF * 1e6);
        r.put("shoot_batt_v", batteryVolts);
        r.put("shoot_voltage_scale", voltageScale);
    }

    public void stop() {
        enabled = false;
        stopFlywheel();
    }

    private void stopFlywheel() {
        robot.outtake.setPower(0);
        pTerm = iTerm = fTerm = recoveryBoostPower = appliedPower = 0;
        batterySampleSeconds = BATTERY_SAMPLE_SECONDS;
        voltageScale = 1.0;
        resetController();
    }

    private void resetController() {
        integralSum = lastErrorTps = 0;
        filteredTps = 0;
        filterInitialized = false;
        lastAcceptedTps = 0;
        lastAcceptedValid = false;
        consecutiveSpikeRejections = 0;
        spikeRejectedThisLoop = false;
        fastRecoveryActive = false;
        readySeconds = 0;
        atSpeed = false;
    }

    private static double rpmToTps(double rpm) { return rpm * TICKS_PER_REV / 60.0; }
    private static double tpsToRpm(double tps) { return tps * 60.0 / TICKS_PER_REV; }
    private static double clamp(double v, double min, double max) { return Math.max(min, Math.min(max, v)); }
    private static double nonNegative(double v) { return Double.isFinite(v) ? Math.max(0, v) : 0; }
}
