package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

@TeleOp(name = "biobuzz turret testing teleop", group = "Testing")
public class turretTest extends LinearOpMode {

    private static final double DRIVE_SPEED = 0.80;
    private static final double STRAFE_MULTIPLIER = 1.10;
    private static final double MANUAL_TURRET_POWER = 0.60;
    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_POWER = 1.0;
    private boolean lastShooterButton = false;
    private boolean lastTurretZeroButton = false;
    private boolean lastFusionToggle = false;
    private boolean lastCalibrationDecrease = false;
    private boolean lastCalibrationIncrease = false;
    private boolean lastCalibrationReset = false;
    private boolean lastCalibrationNext = false;
    private boolean lastCalibrationPrevious = false;

    @Override
    public void runOpMode() {
        Hardware.resetInstance();
        // Every test starts with the competition fusion path enabled. D-pad up
        // can still toggle it during a run for a vision-only comparison.
        turretSubsystem.ODOMETRY_FUSION_ENABLED = true;
        Hardware robot = Hardware.getInstance(hardwareMap);
        turretSubsystem turret = new turretSubsystem(robot);
        shooterSubsystem shooter = new shooterSubsystem(robot);
        ElapsedTime loopTimer = new ElapsedTime();
        robot.intake.setPower(0);
        robot.transfer.setPower(0);

        FlightRecorder rec = FlightRecorder.start("testteleop");
        java.util.Map<String, String> cfg = turretSubsystem.configSnapshot();
        cfg.put("opmode", "turret_biobuzzTestTeleOp");
        cfg.put("tune_version", turretSubsystem.TUNE_VERSION);
        cfg.putAll(shooter.configSnapshot());
        rec.writeConfig(cfg);
        turret.setRecorder(rec);
        rec.event("--- ODOMETRY INIT ---\n" + robot.getOdometryReport());
        robot.enableManualBulkReads();
        telemetry.setMsTransmissionInterval(100);

        for (String line : robot.getOdometryReport().split("\n")) {
            if (line.startsWith("ODO_CONFIGURED") || line.startsWith("ODO_WARNING")
                    || line.startsWith("ODO_LEAN") || line.startsWith("ODO_FIRMWARE")) telemetry.addLine(line);
        }
        telemetry.addLine("BioBuzz TeleOp Ready");
        addControlsTelemetry();
        telemetry.addLine("LED: blue=manual, red=aligning, yellow=odometry lock, green=direct target lock");
        turretSubsystem.Alliance testAlliance = turretSubsystem.Alliance.BLUE;
        while (!isStarted() && !isStopRequested()) {
            turret.refreshVisionPipeline();
            telemetry.addData("Limelight Pipeline", turret.getVisionPipelineStatus());
            if (gamepad1.x) testAlliance = turretSubsystem.Alliance.RED;
            if (gamepad1.b) testAlliance = turretSubsystem.Alliance.BLUE;
            turret.setAlliance(testAlliance);
            telemetry.addData("TEST ALLIANCE", testAlliance);
            telemetry.addLine("Before START: X = RED, B = BLUE");
            telemetry.update();
            idle();
        }
        if (isStopRequested()) {
            turret.stop();
            shooter.stop();
            robot.intake.setPower(0);
            robot.transfer.setPower(0);
            rec.close();
            return;
        }

        rec.event("OPMODE_START tune=" + turretSubsystem.TUNE_VERSION
                + " alliance=" + testAlliance);
        AimTuner tuner = new AimTuner(turret, rec);
        lastCalibrationDecrease = gamepad1.left_bumper;
        lastCalibrationIncrease = gamepad1.right_bumper;
        lastCalibrationReset = gamepad1.y;
        lastCalibrationNext = gamepad1.x;
        lastCalibrationPrevious = gamepad1.dpad_down;
        lastTurretZeroButton = gamepad1.start;
        loopTimer.reset();
        try {
            while (opModeIsActive()) {
                robot.beginLoop();
                double dtSeconds = loopTimer.seconds();
                loopTimer.reset();

                // 1. Mecanum Drive
                double forward = -applyDeadband(gamepad1.left_stick_y) * DRIVE_SPEED;
                double strafe = applyDeadband(gamepad1.left_stick_x) * STRAFE_MULTIPLIER * DRIVE_SPEED;
                double turn = applyDeadband(gamepad1.right_stick_x) * DRIVE_SPEED;

                double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1.0);
                robot.lf.setPower((forward + strafe + turn) / denominator);
                robot.lb.setPower((forward - strafe + turn) / denominator);
                robot.rf.setPower((forward - strafe - turn) / denominator);
                robot.rb.setPower((forward + strafe - turn) / denominator);

                // 2. Shooter / Outtake Controls (A to toggle, B to stop)
                boolean aPressed = gamepad1.a;
                if (gamepad1.b) {
                    setShooterAndFeeders(robot, shooter, false);
                } else if (aPressed && !lastShooterButton) {
                    setShooterAndFeeders(robot, shooter, !shooter.isEnabled());
                }
                lastShooterButton = aPressed;

                // Set target RPM for distance if turret has distance, otherwise default
                if (turret.hasDistance()) {
                    shooter.setTargetForDistance(turret.getShooterDistanceIn());
                } else {
                    shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
                }
                shooter.update(dtSeconds);

                // D-pad up toggles odometry fusion so a run can compare it against vision-only aiming.
                if (gamepad1.dpad_up && !lastFusionToggle) {
                    turretSubsystem.ODOMETRY_FUSION_ENABLED = !turretSubsystem.ODOMETRY_FUSION_ENABLED;
                    rec.event("FUSION_TOGGLE enabled=" + turretSubsystem.ODOMETRY_FUSION_ENABLED);
                }
                lastFusionToggle = gamepad1.dpad_up;

                // Select and adjust every robot-specific aim geometry value. Values
                // are restored in finally so a test cannot leak into competition.
                boolean calibrationDecrease = gamepad1.left_bumper;
                boolean calibrationIncrease = gamepad1.right_bumper;
                boolean calibrationReset = gamepad1.y;
                boolean calibrationNext = gamepad1.x;
                boolean calibrationPrevious = gamepad1.dpad_down;
                if (calibrationNext && !lastCalibrationNext) {
                    tuner.next();
                } else if (calibrationPrevious && !lastCalibrationPrevious) {
                    tuner.previous();
                } else if (calibrationReset && !lastCalibrationReset) {
                    tuner.reset();
                } else if (calibrationDecrease && !lastCalibrationDecrease) {
                    tuner.decrease();
                } else if (calibrationIncrease && !lastCalibrationIncrease) {
                    tuner.increase();
                }
                lastCalibrationDecrease = calibrationDecrease;
                lastCalibrationIncrease = calibrationIncrease;
                lastCalibrationReset = calibrationReset;
                lastCalibrationNext = calibrationNext;
                lastCalibrationPrevious = calibrationPrevious;

                // 3. Turret Auto-Aim & Manual Control
                boolean turretZeroPressed = gamepad1.start;
                if (turretZeroPressed && !lastTurretZeroButton) {
                    turret.zeroAtCurrentPosition();
                }
                lastTurretZeroButton = turretZeroPressed;

                // Do not allow auto aim in the same loop as a zero operation.
                boolean autoAim = gamepad1.right_trigger > 0.20 && !turretZeroPressed;
                double manualTurret = (gamepad1.dpad_right ? 1.0 : 0.0) - (gamepad1.dpad_left ? 1.0 : 0.0);
                turret.update(dtSeconds, autoAim,
                        manualTurret * MANUAL_TURRET_POWER);

                // 4. Flight recorder row + telemetry
                turret.logTo(rec);
                rec.put("op_dt_ms", dtSeconds * 1000.0);
                rec.put("in_forward", forward);
                rec.put("in_strafe", strafe);
                rec.put("in_turn", turn);
                rec.put("in_autoaim", autoAim);
                rec.put("in_dpad_manual", manualTurret);
                tuner.logTo(rec);
                shooter.logTo(rec);
                rec.endRow();

                addControlsTelemetry();
                telemetry.addData("FUSION (D-pad up)", turretSubsystem.ODOMETRY_FUSION_ENABLED ? "ON" : "OFF (vision only)");
                telemetry.addData("Log", rec.getStatus());
                telemetry.addData("Loop", "%.1f ms (turret %.0f us)", dtSeconds * 1000.0,
                        turret.getUpdateMicros());
                telemetry.addData("Drive", "Fwd=%.2f, Strafe=%.2f, Turn=%.2f", forward, strafe, turn);
                telemetry.addData("Turret Mode", autoAim ? "AUTO-AIM" : "MANUAL");
                telemetry.addData("Limelight Pipeline", turret.getVisionPipelineStatus());
                telemetry.addData("Aim Source", "%s (%s)",
                        turret.getTrackingState(), turret.getTrackingStateReason());
                telemetry.addData("LED Command", shooter.isEnabled()
                                ? "position=%.3f, pulse=%.0f us" : "OFF (outtake disabled)",
                        turret.getIndicatorPosition(), turret.getIndicatorPulseUs());
                telemetry.addData("Turret Tune", turretSubsystem.TUNE_VERSION);
                tuner.addTelemetry(telemetry);
                telemetry.addLine("Official CELL/tag geometry is fixed and is not tuned here.");
                telemetry.addData("Alliance / CELL", "%s / %s",
                        turret.getAlliance(), turret.getSelectedClusterName());
                telemetry.addData("Target Visible", turret.hasTarget()
                        ? "YES (tag " + turret.getSelectedTagId() + ")"
                        : turret.isOdometryTrackingActive() ? "ODOMETRY (vision lost)" : "NO");
                telemetry.addData("All BIOBUZZ Tags", turret.getVisibleTagIds());
                telemetry.addData("Hive Field Point", turret.hasFieldTargetMemory()
                        ? String.format(java.util.Locale.US, "x=%.1f y=%.1f in (odometry %s)",
                                turret.getFieldTargetXIn(), turret.getFieldTargetYIn(),
                                turret.isOdometryPoseValid() ? "OK" : "INVALID")
                        : "EMPTY");
                telemetry.addData("Turret Reachability", turret.isTargetClamped()
                        ? String.format(java.util.Locale.US,
                                "UNREACHABLE: requested %.1f -> stop %.1f ticks; TURN ROBOT TOWARD HIVE",
                                turret.getRequestedTargetTicks(), turret.getTargetTicks())
                        : "reachable");
                telemetry.addData("Aim Ready?", turret.isAimReady() ? "READY" : "ALIGNING");
                telemetry.addData("Turret Position", "%d -> %.1f ticks [%d, %d]",
                        turret.getCurrentTicks(), turret.getTargetTicks(),
                        turretSubsystem.MIN_TURRET_TICKS,
                        turretSubsystem.MAX_TURRET_TICKS);
                telemetry.addData("Turret Encoder", "relative=%d = raw %d - saved zero %d",
                        turret.getCurrentTicks(), robot.getTurretRawEncoderTicks(),
                        robot.getTurretEncoderZeroTicks());
                telemetry.addData("Turret Safety", turret.hasHardLimitFault()
                        ? "HARD LIMIT: auto blocked; use manual only toward center, then START"
                        : "relative limits OK");
                telemetry.addData("Turret Limit",
                        turret.getCurrentTicks() <= turretSubsystem.MIN_TURRET_TICKS
                                ? "LEFT SOFT LIMIT"
                                : turret.getCurrentTicks() >= turretSubsystem.MAX_TURRET_TICKS
                                  ? "RIGHT SOFT LIMIT" : "clear");
                telemetry.addData("Turret PD", "err=%+.1f tk, vel=%+.1f tk/s, pwr=%+.3f",
                        turret.getPositionErrorTicks(),
                        turret.getFilteredMotorVelocityTicksPerSecond(),
                        turret.getAppliedPower());
                telemetry.addData("Controller Gains", "P=%.4f D=%.4f kS=%.3f",
                        turretSubsystem.POSITION_KP,
                        turretSubsystem.VELOCITY_KD,
                        turretSubsystem.STATIC_FRICTION_POWER);
                telemetry.addData("Turret Vision", "tx=%+.2f deg, err=%+.2f deg",
                        turret.getFilteredTxDeg(), turret.getLastVisionErrorDeg());
                telemetry.addData("Range", "used=%.1f raw=%.1f in",
                        turret.getShooterDistanceIn(), turret.getRawDistanceIn());
                telemetry.addData("Shooter", "Enabled=%s, Actual RPM=%.0f", shooter.isEnabled() ? "ON" : "OFF", shooter.getActualRpm());
                telemetry.update();
            }
        } catch (Throwable t) {
            rec.exception("turret_biobuzzTestTeleOp loop", t);
            throw t;
        } finally {
            tuner.restore();
            rec.event("OPMODE_END");
            rec.close();
            robot.lf.setPower(0);
            robot.lb.setPower(0);
            robot.rf.setPower(0);
            robot.rb.setPower(0);
            turret.stop();
            shooter.stop();
            robot.intake.setPower(0);
            robot.transfer.setPower(0);
        }
    }

    private void setShooterAndFeeders(
            Hardware robot, shooterSubsystem shooter, boolean enabled) {
        shooter.setShooterEnabled(enabled);
        robot.intake.setPower(enabled ? INTAKE_POWER : 0);
        robot.transfer.setPower(enabled ? TRANSFER_POWER : 0);
    }

    private void addControlsTelemetry() {
        telemetry.addLine("=== TURRET TEST CONTROLS ===");
        telemetry.addLine("Drive: left stick move | right stick X turn");
        telemetry.addLine("Aim: hold RT auto | D-pad L/R manual | START zero");
        telemetry.addLine("Shooter/feeders: A toggle ON | B OFF");
        telemetry.addLine("Tune select: X next | D-pad DOWN previous");
        telemetry.addLine("Tune value: LB decrease | RB increase | Y reset selected");
        telemetry.addLine("Compare aiming: D-pad UP toggles odometry fusion");
    }

    private double applyDeadband(double value) {
        return Math.abs(value) < 0.05 ? 0 : value;
    }
}
