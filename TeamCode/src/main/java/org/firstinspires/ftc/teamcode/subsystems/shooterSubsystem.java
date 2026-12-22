package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.hardware.Hardware;

/** Controls flywheel RPM using software PIDF in RUN_WITHOUT_ENCODER mode. */
public class shooterSubsystem {

    // ========================= VALUES TO CALIBRATE =========================

    /** Encoder ticks per motor revolution. Common bare goBILDA/REV encoder value is 28. */
    public static final double MOTOR_TICKS_PER_REVOLUTION = 28.0;

    /** Motor revolutions per OUTTAKE revolution. Use 1.0 for a direct drive. */
    public static final double MOTOR_REVS_PER_OUTTAKE_REV = 1.0;

    /** Normal field baseline used as a reference for the calibrated table below. */
    public static final double COMPETITION_RPM = 2975;//2900
 //
    /**
     * Exponential-like calibration: RPM rises gently through normal shooting
     * positions, then the slope increases toward the far corners. Linear interpolation
     * between these points approximates the curve without adding another tuning model.
     */
    public static final double[] SHOT_DISTANCE_IN = {
            // Was 40, 60, 80 with tag height 50.9; remapped for 48.2 so each spot keeps its RPM.
            35, 45, 55, 70 // 36.45, 54.95, 73.44
    };
    public static final double[]
            SHOT_RPM = {
            3000, 3000, 3150, 3325 // 2975, 2975, 3000
    };

    // Competition PIDF defaults (RUN_WITHOUT_ENCODER motor mode).
    public static final double DEFAULT_KP = 0.0018;
    /** Small trim only; a larger integral caused a +100 RPM rebound after each shot. */
    public static final double DEFAULT_KI = 0.00010;
    public static final double DEFAULT_KD = 0.0; // 0.0001
    public static final double DEFAULT_KF = 0.000405;
    public static final double FEEDFORWARD_REFERENCE_VOLTS = 12.0;
    public static final double BATTERY_SAMPLE_SECONDS = 0.25;
    public static final double VELOCITY_FILTER_ALPHA = 0.65;
    public static final double VELOCITY_FILTER_PERIOD_SECONDS = 0.020;
    public static final boolean SPIKE_REJECTION_ENABLED = true;
    public static final double MAX_PLAUSIBLE_RISE_RPM_PER_SECOND = 15000.0;
    public static final double SPIKE_QUANTUM_ALLOWANCE_RPM = 43.0;
    public static final int MAX_CONSECUTIVE_SPIKE_REJECTIONS = 3;
    /** Integral only corrects small steady errors; it must not build during spin-up. */
    public static final double INTEGRAL_ZONE_RPM = 60.0;
    private static final double MAX_INTEGRAL_SUM = 150.0;

    public static final double FEED_RECOVERY_POWER_BOOST = 0.15;
    public static final double FEED_RECOVERY_FULL_ERROR_RPM = 250.0;
    /** Avoid entering fast recovery for ordinary encoder quantization near the setpoint. */
    public static final double FEED_RECOVERY_MIN_ERROR_RPM = 75.0;
    /** Hysteresis prevents fast recovery from switching off until the wheel is nearly back. */
    public static final double FEED_RECOVERY_EXIT_ERROR_RPM = 30.0;
    /**
     * Also use fast recovery for the last part of a spin-up, not only after a shot. Without it
     * the wheel reached 100 RPM short in ~3.0 s, then crept ~1 s more to ready (2026-12-18 logs).
     * false = old behaviour.
     */
    public static final boolean SPIN_UP_RECOVERY_BOOST = true;

    /** Maximum allowed request and how quickly the commanded RPM may change. */
    public static final double MAX_RPM = 3700.0;
    public static final double SPIN_UP_RPM_PER_SECOND = 15000.0;
    public static final double SPIN_DOWN_RPM_PER_SECOND = 10000.0;

    public static final double READY_TOLERANCE_RPM = 50.0;
    public static final double READY_RAW_TOLERANCE_RPM = 65.0; // one encoder step is ~43 RPM: 50 rejected a wheel one step low
    public static final double READY_STABLE_SECONDS = 0.16;

    /** Prevents tiny distance changes from constantly changing the requested RPM. */
    public static final double DISTANCE_BUCKET_IN = 2.0;
    public static final double DISTANCE_HYSTERESIS_IN = 1.5;

    // ========================= STATE =========================

    private final Hardware robot;
    private boolean enabled;
    private double targetRpm = COMPETITION_RPM;
    private double commandedRpm;
    private double distanceBucketIn = Double.NaN;
    private double readySeconds;
    private boolean atSpeed;

    private double integralSum = 0.0;
    private double lastError = 0.0;
    private double filteredActualTps;
    private boolean velocityFilterInitialized;
    private double lastAcceptedTps;
    private boolean lastAcceptedValid;
    private int consecutiveSpikeRejections;
    private boolean spikeRejectedThisLoop;
    private int totalSpikeRejections;
    private boolean fastRecoveryActive;
    private double kP = DEFAULT_KP;
    private double kI = DEFAULT_KI;
    private double kD = DEFAULT_KD;
    private double kF = DEFAULT_KF;

    private double pTerm;
    private double iTerm;
    private double dTerm;
    private double fTerm;
    private double recoveryBoostPower;
    private double appliedPower;
    private double batteryVolts = Double.NaN;
    private double batterySampleSeconds = BATTERY_SAMPLE_SECONDS;
    private double voltageScale = 1.0;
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

        if (!enabled) {
            commandedRpm = 0;
            readySeconds = 0;
            atSpeed = false;
            stopFlywheel();
        }
    }

    public boolean isEnabled() {
        return enabled;
    }

    /** Uses the calibration table to select an RPM for a measured/predicted distance. */
    public void setTargetForDistance(double distanceIn) {
        if (!Double.isFinite(distanceIn) || distanceIn <= 0) {
            distanceBucketIn = Double.NaN;
            setTargetRpm(COMPETITION_RPM);
            return;
        }

        if (!Double.isFinite(distanceBucketIn)
                || Math.abs(distanceIn - distanceBucketIn) > DISTANCE_HYSTERESIS_IN) {
            distanceBucketIn = Math.round(distanceIn / DISTANCE_BUCKET_IN)
                    * DISTANCE_BUCKET_IN;
        }
        setTargetRpm(rpmForDistance(distanceBucketIn));
    }

    /** Useful for test tuning without the camera. */
    public void setTargetRpm(double rpm) {
        double requestedRpm = Double.isFinite(rpm) ? clamp(rpm, 0, MAX_RPM) : 0;
        if (Math.abs(requestedRpm - targetRpm) > 0.001) {
            readySeconds = 0;
            atSpeed = false;
            integralSum = 0;
        }
        targetRpm = requestedRpm;
    }

    /** Linear interpolation between measured points in SHOT_DISTANCE_IN/SHOT_RPM. */
    public double rpmForDistance(double distanceIn) {
        int last = SHOT_DISTANCE_IN.length - 1;
        if (distanceIn <= SHOT_DISTANCE_IN[0]) return SHOT_RPM[0];
        if (distanceIn >= SHOT_DISTANCE_IN[last]) return SHOT_RPM[last];

        for (int i = 0; i < last; i++) {
            double nearDistance = SHOT_DISTANCE_IN[i];
            double farDistance = SHOT_DISTANCE_IN[i + 1];
            if (distanceIn >= nearDistance && distanceIn <= farDistance) {
                double fraction = (distanceIn - nearDistance)
                        / (farDistance - nearDistance);
                return SHOT_RPM[i] + fraction * (SHOT_RPM[i + 1] - SHOT_RPM[i]);
            }
        }
        return SHOT_RPM[last];
    }

    /** Call once per OpMode loop. */
    public void update(double dtSeconds) {
        if (!enabled) {
            return;
        }

        if (targetRpm <= 0) {
            commandedRpm = 0;
            stopFlywheel();
            return;
        }

        double dt = clamp(dtSeconds, 0.001, 0.100);
        batterySampleSeconds += dt;
        if (batterySampleSeconds >= BATTERY_SAMPLE_SECONDS) {
            batterySampleSeconds = 0;
            double measuredVolts = robot.readBatteryVolts();
            if (Double.isFinite(measuredVolts) && measuredVolts >= 9.0 && measuredVolts <= 15.0) {
                batteryVolts = measuredVolts;
            }
        }
        voltageScale = Double.isFinite(batteryVolts)
                ? FEEDFORWARD_REFERENCE_VOLTS / batteryVolts : 1.0;
        double slewRate = targetRpm >= commandedRpm
                ? SPIN_UP_RPM_PER_SECOND : SPIN_DOWN_RPM_PER_SECOND;
        double maxChange = slewRate * dt;
        commandedRpm += clamp(targetRpm - commandedRpm, -maxChange, maxChange);

        double targetTPS = rpmToTicksPerSecond(commandedRpm);
        double actualTPS = robot.outtake.getVelocity();
        if (SPIKE_REJECTION_ENABLED && lastAcceptedValid
                && ticksPerSecondToRpm(actualTPS - lastAcceptedTps)
                > MAX_PLAUSIBLE_RISE_RPM_PER_SECOND * dt + SPIKE_QUANTUM_ALLOWANCE_RPM
                && consecutiveSpikeRejections < MAX_CONSECUTIVE_SPIKE_REJECTIONS) {
            actualTPS = lastAcceptedTps;
            consecutiveSpikeRejections++;
            totalSpikeRejections++;
            spikeRejectedThisLoop = true;
        } else {
            lastAcceptedTps = actualTPS;
            lastAcceptedValid = true;
            consecutiveSpikeRejections = 0;
            spikeRejectedThisLoop = false;
        }
        double rawErrorRpm = ticksPerSecondToRpm(targetTPS - actualTPS);
        boolean transferFeeding = robot.transfer.getPower() > 0.05;
        boolean commandAtRequestedSpeed = Math.abs(commandedRpm - targetRpm)
                <= FEED_RECOVERY_MIN_ERROR_RPM;
        boolean wasFastRecoveryActive = fastRecoveryActive;

        // A shot is a fast downward velocity step. Use the raw encoder velocity
        // immediately for that event, then keep doing so after the transfer stops
        // until RPM is nearly restored. Normal holding remains filtered.
        if (!fastRecoveryActive
                && (transferFeeding || SPIN_UP_RECOVERY_BOOST)
                && commandAtRequestedSpeed
                && rawErrorRpm >= FEED_RECOVERY_MIN_ERROR_RPM) {
            fastRecoveryActive = true;
        } else if (fastRecoveryActive
                && rawErrorRpm <= FEED_RECOVERY_EXIT_ERROR_RPM) {
            fastRecoveryActive = false;
        }

        if (!velocityFilterInitialized || fastRecoveryActive || wasFastRecoveryActive) {
            filteredActualTps = actualTPS;
            velocityFilterInitialized = true;
        } else {
            double filterAlpha = 1.0 - Math.pow(1.0 - VELOCITY_FILTER_ALPHA,
                    dt / VELOCITY_FILTER_PERIOD_SECONDS);
            filteredActualTps += filterAlpha * (actualTPS - filteredActualTps);
        }
        double errorTPS = targetTPS - filteredActualTps;
        double errorRpm = ticksPerSecondToRpm(errorTPS);

        // Do not carry positive recovery torque past the setpoint. Flywheel inertia
        // already continues accelerating briefly after the error changes sign.
        if (errorTPS * lastError < 0.0) {
            integralSum = 0.0;
        }

        pTerm = kP * errorTPS;
        double derivative = (errorTPS - lastError) / dt;
        dTerm = kD * derivative;
        fTerm = kF * targetTPS * voltageScale;

        // Reset stored torque outside the narrow steady-state zone. Inside the
        // zone, accept integration only when it does not push farther into a
        // saturated output. This removes the slow +RPM settle after spin-up.
        if (fastRecoveryActive || Math.abs(errorRpm) > INTEGRAL_ZONE_RPM) {
            integralSum = 0.0;
        } else {
            double candidateIntegralSum = clamp(
                    integralSum + errorTPS * dt,
                    -MAX_INTEGRAL_SUM, MAX_INTEGRAL_SUM);
            double candidateITerm = kI * candidateIntegralSum;
            double candidatePower = pTerm + candidateITerm + dTerm + fTerm;
            boolean pushesHighSaturation = candidatePower > 1.0 && errorTPS > 0;
            boolean pushesLowSaturation = candidatePower < 0.0 && errorTPS < 0;
            if (!pushesHighSaturation && !pushesLowSaturation) {
                integralSum = candidateIntegralSum;
            }
        }
        iTerm = kI * integralSum;

        double recoveryFraction = clamp(
                (rawErrorRpm - FEED_RECOVERY_EXIT_ERROR_RPM)
                        / (FEED_RECOVERY_FULL_ERROR_RPM - FEED_RECOVERY_EXIT_ERROR_RPM),
                0.0, 1.0);
        recoveryBoostPower = fastRecoveryActive
                ? FEED_RECOVERY_POWER_BOOST * recoveryFraction : 0.0;
        double motorPower = pTerm + iTerm + dTerm + fTerm + recoveryBoostPower;
        // A flywheel only needs forward power. Negative PID output would actively brake it.
        appliedPower = clamp(motorPower, 0.0, 1.0);
        robot.outtake.setPower(appliedPower);
        lastError = errorTPS;

        double actualRpm = ticksPerSecondToRpm(filteredActualTps);
        if (Math.abs(commandedRpm - targetRpm) <= 0.001
                && Math.abs(actualRpm - targetRpm) <= READY_TOLERANCE_RPM
                && Math.abs(ticksPerSecondToRpm(actualTPS) - targetRpm)
                <= READY_RAW_TOLERANCE_RPM) {
            readySeconds += dt;
        } else {
            readySeconds = 0;
        }
        atSpeed = readySeconds >= READY_STABLE_SECONDS;
    }

    public boolean isAtSpeed() {
        return atSpeed;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getCommandedRpm() {
        return commandedRpm;
    }

    public double getActualRpm() {
        return ticksPerSecondToRpm(robot.outtake.getVelocity());
    }

    public double getDistanceBucketIn() {
        return distanceBucketIn;
    }

    /** Changes this instance's gains immediately; intended for the temporary tuning OpMode. */
    public void setPidfGains(double kP, double kI, double kD, double kF) {
        this.kP = nonNegativeFinite(kP);
        this.kI = nonNegativeFinite(kI);
        this.kD = nonNegativeFinite(kD);
        this.kF = nonNegativeFinite(kF);
        resetPID();
    }

    public void resetPidfGains() {
        setPidfGains(DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, DEFAULT_KF);
    }

    public double getKp() {
        return kP;
    }

    public double getKi() {
        return kI;
    }

    public double getKd() {
        return kD;
    }

    public double getKf() {
        return kF;
    }

    public double getPTerm() {
        return pTerm;
    }

    public double getITerm() {
        return iTerm;
    }

    public double getDTerm() {
        return dTerm;
    }

    public double getFTerm() {
        return fTerm;
    }

    public double getRecoveryBoostPower() {
        return recoveryBoostPower;
    }

    public boolean isFastRecoveryActive() {
        return fastRecoveryActive;
    }

    public double getAppliedPower() {
        return appliedPower;
    }

    public java.util.Map<String, String> configSnapshot() {
        java.util.Map<String, String> config = new java.util.LinkedHashMap<>();
        config.put("shooter.shot_distance_in", java.util.Arrays.toString(SHOT_DISTANCE_IN));
        config.put("shooter.shot_rpm", java.util.Arrays.toString(SHOT_RPM));
        config.put("shooter.kp", String.valueOf(kP));
        config.put("shooter.ki", String.valueOf(kI));
        config.put("shooter.kd", String.valueOf(kD));
        config.put("shooter.kf", String.valueOf(kF));
        config.put("shooter.feedforward_reference_volts", String.valueOf(FEEDFORWARD_REFERENCE_VOLTS));
        config.put("shooter.velocity_filter_alpha", String.valueOf(VELOCITY_FILTER_ALPHA));
        config.put("shooter.velocity_filter_period_seconds", String.valueOf(VELOCITY_FILTER_PERIOD_SECONDS));
        config.put("shooter.spike_rejection_enabled", String.valueOf(SPIKE_REJECTION_ENABLED));
        config.put("shooter.max_plausible_rise_rpm_per_second",
                String.valueOf(MAX_PLAUSIBLE_RISE_RPM_PER_SECOND));
        config.put("shooter.spike_quantum_allowance_rpm", String.valueOf(SPIKE_QUANTUM_ALLOWANCE_RPM));
        config.put("shooter.max_consecutive_spike_rejections",
                String.valueOf(MAX_CONSECUTIVE_SPIKE_REJECTIONS));
        config.put("shooter.recovery_boost", String.valueOf(FEED_RECOVERY_POWER_BOOST));
        config.put("shooter.recovery_full_error_rpm", String.valueOf(FEED_RECOVERY_FULL_ERROR_RPM));
        config.put("shooter.recovery_entry_error_rpm", String.valueOf(FEED_RECOVERY_MIN_ERROR_RPM));
        config.put("shooter.recovery_exit_error_rpm", String.valueOf(FEED_RECOVERY_EXIT_ERROR_RPM));
        config.put("shooter.spin_up_recovery_boost", String.valueOf(SPIN_UP_RECOVERY_BOOST));
        config.put("shooter.ready_tolerance_rpm", String.valueOf(READY_TOLERANCE_RPM));
        config.put("shooter.ready_raw_tolerance_rpm", String.valueOf(READY_RAW_TOLERANCE_RPM));
        config.put("shooter.ready_stable_seconds", String.valueOf(READY_STABLE_SECONDS));
        return config;
    }

    /** Adds the complete controller state to a flight-recorder row for PIDF tuning. */
    public void logTo(FlightRecorder recorder) {
        double actualRpm = getActualRpm();
        recorder.put("shoot_enabled", enabled);
        recorder.put("shoot_target_rpm", targetRpm);
        recorder.put("shoot_distance_bucket_in", distanceBucketIn);
        recorder.put("shoot_cmd_rpm", commandedRpm);
        recorder.put("shoot_actual_rpm", actualRpm);
        recorder.put("shoot_accepted_rpm", lastAcceptedValid
                ? ticksPerSecondToRpm(lastAcceptedTps) : Double.NaN);
        recorder.put("shoot_accepted_valid", lastAcceptedValid);
        recorder.put("shoot_spike_rejected", spikeRejectedThisLoop);
        recorder.put("shoot_spike_rejections_consecutive", consecutiveSpikeRejections);
        recorder.put("shoot_spike_rejections_total", totalSpikeRejections);
        recorder.put("shoot_control_rpm", ticksPerSecondToRpm(filteredActualTps));
        recorder.put("shoot_error_rpm", targetRpm - actualRpm);
        recorder.put("shoot_at_speed", atSpeed);
        recorder.put("shoot_power", appliedPower);
        recorder.put("shoot_p", pTerm);
        recorder.put("shoot_i", iTerm);
        recorder.put("shoot_d", dTerm);
        recorder.put("shoot_f", fTerm);
        recorder.put("shoot_fast_recovery", fastRecoveryActive);
        recorder.put("shoot_recovery_boost", recoveryBoostPower);
        recorder.put("shoot_kp", kP);
        recorder.put("shoot_ki", kI);
        recorder.put("shoot_kd", kD);
        recorder.put("shoot_kf", kF);
        recorder.put("shoot_kp_micro", kP * 1e6);
        recorder.put("shoot_ki_micro", kI * 1e6);
        recorder.put("shoot_kd_micro", kD * 1e6);
        recorder.put("shoot_kf_micro", kF * 1e6);
        recorder.put("shoot_batt_v", batteryVolts);
        recorder.put("shoot_voltage_scale", voltageScale);
        recorder.put("shoot_ready_ms", readySeconds * 1000.0);
    }

    public void stop() {
        enabled = false;
        commandedRpm = 0;
        readySeconds = 0;
        atSpeed = false;
        stopFlywheel();
    }

    private void stopFlywheel() {
        robot.outtake.setPower(0);
        pTerm = 0;
        iTerm = 0;
        dTerm = 0;
        fTerm = 0;
        recoveryBoostPower = 0;
        fastRecoveryActive = false;
        appliedPower = 0;
        batterySampleSeconds = BATTERY_SAMPLE_SECONDS;
        voltageScale = 1.0;
        resetPID();
    }

    private void resetPID() {
        integralSum = 0.0;
        lastError = 0.0;
        filteredActualTps = 0.0;
        velocityFilterInitialized = false;
        lastAcceptedTps = 0.0;
        lastAcceptedValid = false;
        consecutiveSpikeRejections = 0;
        spikeRejectedThisLoop = false;
        fastRecoveryActive = false;
        readySeconds = 0;
        atSpeed = false;
    }

    private double rpmToTicksPerSecond(double rpm) {
        return rpm * MOTOR_REVS_PER_OUTTAKE_REV
                * MOTOR_TICKS_PER_REVOLUTION / 60.0;
    }

    private double ticksPerSecondToRpm(double ticksPerSecond) {
        return ticksPerSecond * 60.0
                / (MOTOR_TICKS_PER_REVOLUTION * MOTOR_REVS_PER_OUTTAKE_REV);
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private double nonNegativeFinite(double value) {
        return Double.isFinite(value) ? Math.max(0, value) : 0;
    }

}
