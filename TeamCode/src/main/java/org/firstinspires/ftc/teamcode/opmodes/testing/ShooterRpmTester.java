package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

@Config
@TeleOp(name = "Shooter RPM Tester", group = "Testing")
public class ShooterRpmTester extends LinearOpMode {

    public static double SHOOTER_KP = shooterSubsystem.DEFAULT_KP;
    public static double SHOOTER_KI = shooterSubsystem.DEFAULT_KI;
    public static double SHOOTER_KF = shooterSubsystem.DEFAULT_KF;

    private static final double INTAKE_POWER = 1.0;
    private static final double TICKS_PER_REV = 28.0;
    private static final double KP = 0.0020;
    private static final double KF = 0.000435;
    private static final double SHOOTER_RPM_STEP = 25.0;
    private static final double TRANSFER_RPM_STEP = 100.0;
    private static final double DASHBOARD_PERIOD_SECONDS = 0.05;

    @Override
    public void runOpMode() {
        Hardware.resetInstance();
        // A turretTest run may have toggled this static; aim tuning here uses the competition path.
        turretSubsystem.ODOMETRY_FUSION_ENABLED = true;
        Hardware robot = Hardware.getInstance(hardwareMap);
        robot.enableManualBulkReads();
        shooterSubsystem shooter = new shooterSubsystem(robot);
        shooter.setPidfGains(SHOOTER_KP, SHOOTER_KI, SHOOTER_KF);
        turretSubsystem turret = new turretSubsystem(robot);
        FtcDashboard dashboard = FtcDashboard.getInstance();
        FlightRecorder recorder = FlightRecorder.start("shooter_rpm_test");
        java.util.Map<String, String> config = turretSubsystem.configSnapshot();
        config.putAll(shooter.configSnapshot());
        config.put("opmode", "ShooterRpmTester");
        config.put("shooter_rpm_step", String.valueOf(SHOOTER_RPM_STEP));
        config.put("transfer_rpm_step", String.valueOf(TRANSFER_RPM_STEP));
        recorder.writeConfig(config);
        turret.setRecorder(recorder);
        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime dashboardTimer = new ElapsedTime();

        double targetRpm = shooterSubsystem.COMPETITION_RPM;
        double targetTransferRpm = 1500.0;
        shooter.setTargetRpm(targetRpm);

        boolean intakeOn = false;
        boolean shooterOn = false;

        boolean lastRightTrigger = false;
        boolean lastLeftTrigger = false;
        boolean lastDpadUp = false;
        boolean lastDpadDown = false;
        boolean lastDpadLeft = false;
        boolean lastDpadRight = false;
        boolean lastB = false;
        boolean lastY = false;
        boolean lastStart = false;
        boolean autoAim = false;

        while (!isStarted() && !isStopRequested()) {
            turret.refreshVisionPipeline();
            telemetry.addLine("Shooter & Transfer RPM Tester Ready");
            telemetry.addData("Limelight Pipeline", turret.getVisionPipelineStatus());
            telemetry.addLine("LT (tap): Toggle Shooter | RT (tap): Toggle Intake");
            telemetry.addLine("A (hold): Transfer | D-pad Up/Down: Shooter +/-25 RPM");
            telemetry.addLine("D-pad L/R: Transfer +/-100 RPM | X: RED tags | Y: BLUE tags");
            telemetry.addLine("B (tap): Turret auto-aim on/off (starts OFF) | START: zero turret");
            telemetry.addLine("Aim tuning, hold LB: D-pad L/R select | D-pad Up/Down +/- | Y reset");
            telemetry.addLine("Turret stays still until B. Hands clear once auto-aim is on.");
            telemetry.update();
            idle();
        }
        if (isStopRequested()) {
            turret.stop();
            shooter.stop();
            recorder.close();
            return;
        }

        loopTimer.reset();
        dashboardTimer.reset();
        AimTuner tuner = new AimTuner(turret, recorder);
        lastB = gamepad1.b;
        lastY = gamepad1.y;
        lastStart = gamepad1.start;

        try {
            while (opModeIsActive()) {
                robot.beginLoop();
                double dtSeconds = loopTimer.seconds();
                loopTimer.reset();

                // LB is a "shift" for aim tuning: while held, the D-pad and Y tune
                // instead of changing RPM/transfer/alliance.
                boolean tuneShift = gamepad1.left_bumper;
                if (!tuneShift && gamepad1.x) turret.setAlliance(turretSubsystem.Alliance.RED);
                if (!tuneShift && gamepad1.y) turret.setAlliance(turretSubsystem.Alliance.BLUE);
                if (tuneShift && gamepad1.y && !lastY) tuner.reset();
                lastY = gamepad1.y;

                // The turret only moves while auto-aim is toggled on with B; manual power is
                // always zero here.
                if (gamepad1.b && !lastB) {
                    autoAim = !autoAim;
                    recorder.event("TEST_AUTOAIM " + (autoAim ? "ON" : "OFF"));
                }
                lastB = gamepad1.b;
                boolean zeroPressed = gamepad1.start;
                if (zeroPressed && !lastStart) turret.zeroAtCurrentPosition();
                lastStart = zeroPressed;
                turret.update(dtSeconds, autoAim && !zeroPressed, 0.0);

                // 1. Intake Toggle (RT)
                boolean currentRightTrigger = gamepad1.right_trigger > 0.5;
                if (currentRightTrigger && !lastRightTrigger) {
                    intakeOn = !intakeOn;
                }
                lastRightTrigger = currentRightTrigger;

                if (gamepad1.right_bumper) {
                    robot.intake.setPower(-INTAKE_POWER);
                } else {
                    robot.intake.setPower(intakeOn ? INTAKE_POWER : 0.0);
                }

                // 2. Shooter Toggle (LT)
                boolean currentLeftTrigger = gamepad1.left_trigger > 0.5;
                if (currentLeftTrigger && !lastLeftTrigger) {
                    shooterOn = !shooterOn;
                }
                lastLeftTrigger = currentLeftTrigger;

                // 3. Shooter RPM Adjustments (D-pad Up/Down +/- 25 RPM)
                boolean currentDpadUp = gamepad1.dpad_up;
                if (currentDpadUp && !lastDpadUp) {
                    if (tuneShift) {
                        tuner.increase();
                    } else {
                        targetRpm += SHOOTER_RPM_STEP;
                        shooter.setTargetRpm(targetRpm);
                    }
                }
                lastDpadUp = currentDpadUp;

                boolean currentDpadDown = gamepad1.dpad_down;
                if (currentDpadDown && !lastDpadDown) {
                    if (tuneShift) {
                        tuner.decrease();
                    } else {
                        targetRpm = Math.max(0, targetRpm - SHOOTER_RPM_STEP);
                        shooter.setTargetRpm(targetRpm);
                    }
                }
                lastDpadDown = currentDpadDown;

                if (validGain(SHOOTER_KP) && validGain(SHOOTER_KI) && validGain(SHOOTER_KF)
                        && (shooter.getKp() != SHOOTER_KP || shooter.getKi() != SHOOTER_KI
                        || shooter.getKf() != SHOOTER_KF)) {
                    shooter.setPidfGains(SHOOTER_KP, SHOOTER_KI, SHOOTER_KF);
                    config.putAll(shooter.configSnapshot());
                    recorder.writeConfig(config);
                    recorder.event("SHOOTER_PIDF " + shooter.configSnapshot());
                }
                shooter.setShooterEnabled(shooterOn);
                shooter.update(dtSeconds);

                // 4. Transfer RPM Adjustments (D-pad Left/Right +/- 100 RPM)
                boolean currentDpadLeft = gamepad1.dpad_left;
                if (currentDpadLeft && !lastDpadLeft) {
                    if (tuneShift) {
                        tuner.previous();
                    } else {
                        targetTransferRpm = Math.max(0, targetTransferRpm - TRANSFER_RPM_STEP);
                    }
                }
                lastDpadLeft = currentDpadLeft;

                boolean currentDpadRight = gamepad1.dpad_right;
                if (currentDpadRight && !lastDpadRight) {
                    if (tuneShift) {
                        tuner.next();
                    } else {
                        targetTransferRpm += TRANSFER_RPM_STEP;
                    }
                }
                lastDpadRight = currentDpadRight;

                // 5. Transfer Feed (A hold) with RPM PIDF
                boolean transferFeeding = gamepad1.a;
                double transferPower = 0.0;
                double actualTransferTps = robot.transfer.getVelocity();
                double actualTransferRpm = (actualTransferTps * 60.0) / TICKS_PER_REV;
                if (transferFeeding) {
                    double targetTransferTps = targetTransferRpm * TICKS_PER_REV / 60.0;
                    double errorTps = targetTransferTps - actualTransferTps;

                    transferPower = (KP * errorTps) + (KF * targetTransferTps);
                    transferPower = Math.max(-1.0, Math.min(1.0, transferPower));
                }
                robot.transfer.setPower(transferFeeding ? transferPower : 0.0);

                // Save the same numeric channels used for Dashboard graphs. The files
                // remain on the Control Hub even when Dashboard has no download button.
                turret.logTo(recorder);
                shooter.logTo(recorder);
                recorder.put("test_selected_rpm", targetRpm);
                recorder.put("test_distance_used_in",
                        turret.hasDistance() ? turret.getShooterDistanceIn() : Double.NaN);
                recorder.put("test_transfer_target_rpm", targetTransferRpm);
                recorder.put("test_transfer_actual_rpm", actualTransferRpm);
                recorder.put("test_transfer_power", transferPower);
                recorder.put("test_transfer_feeding", transferFeeding);
                recorder.put("test_autoaim", autoAim);
                tuner.logTo(recorder);
                recorder.endRow();

                // Telemetry
                telemetry.addData("Shooter Status", shooterOn ? (shooter.isAtSpeed() ? "READY" : "SPINNING UP") : "OFF");
                telemetry.addData("Shooter Target RPM", "%.0f", targetRpm);
                telemetry.addData("Shooter Actual RPM", "%.0f", shooter.getActualRpm());
                telemetry.addData("Shooter PIF", "P=%.6f I=%.6f F=%.6f",
                        shooter.getKp(), shooter.getKi(), shooter.getKf());
                telemetry.addData("Turret", autoAim
                        ? "AUTO-AIM " + (turret.isAimReady() ? "READY" : "ALIGNING")
                                + " (" + turret.getTrackingState() + ")"
                        : "OFF (B to aim)");
                telemetry.addData("Aim Error", "vision=%+.2f deg, turret=%+.1f ticks",
                        turret.getLastVisionErrorDeg(), turret.getPositionErrorTicks());
                telemetry.addData("CELL Face Angle", "%+.1f deg (%s) -> correction %+.2f deg",
                        turret.getCellFaceAngleDeg(), turret.getCellFaceAngleSource(),
                        turret.getLaunchAngleCorrectionDeg());
                tuner.addTelemetry(telemetry);
                telemetry.addLine("Tune: hold LB + D-pad L/R select, Up/Down +/-, Y reset");
                telemetry.addData("Selected Alliance", turret.getAlliance());
                telemetry.addData("Limelight Pipeline", turret.getVisionPipelineStatus());
                telemetry.addData("Visible Tags", "%s", turret.getVisibleTagIds());
                telemetry.addData("TARGET DISTANCE", formatUsedDistance(turret));
                telemetry.addData("Raw Vision Distance", formatDistance(
                        turret.getRawDistanceIn()));
                telemetry.addData("Tracked Distance", formatDistance(
                        turret.hasDistance() ? turret.getDistanceIn() : Double.NaN));
                telemetry.addData("Distance Status", distanceStatus(turret));
                telemetry.addLine();
                telemetry.addData("Transfer Status", transferFeeding ? "FEEDING" : "OFF");
                telemetry.addData("Transfer Target RPM", "%.0f", targetTransferRpm);
                telemetry.addData("Transfer Actual RPM", "%.0f", actualTransferRpm);
                telemetry.addData("Transfer Power", "%.2f", transferPower);
                telemetry.update();

                if (dashboardTimer.seconds() >= DASHBOARD_PERIOD_SECONDS) {
                    dashboardTimer.reset();
                    TelemetryPacket packet = new TelemetryPacket();
                    double actualShooterRpm = shooter.getActualRpm();
                    packet.put("shooter.target_rpm", shooter.getTargetRpm());
                    packet.put("shooter.commanded_rpm", shooter.getCommandedRpm());
                    packet.put("shooter.actual_rpm", actualShooterRpm);
                    packet.put("shooter.error_rpm", shooter.getTargetRpm() - actualShooterRpm);
                    packet.put("shooter.power", shooter.getAppliedPower());
                    packet.put("shooter.p_term", shooter.getPTerm());
                    packet.put("shooter.i_term", shooter.getITerm());
                    packet.put("shooter.f_term", shooter.getFTerm());
                    packet.put("shooter.recovery_boost", shooter.getRecoveryBoostPower());
                    packet.put("shooter.ready", shooter.isAtSpeed() ? 1.0 : 0.0);

                    packet.put("transfer.target_rpm", targetTransferRpm);
                    packet.put("transfer.actual_rpm", actualTransferRpm);
                    packet.put("transfer.power", transferPower);
                    packet.put("transfer.feeding", transferFeeding ? 1.0 : 0.0);

                    putIfFinite(packet, "distance.used_in",
                            turret.hasDistance() ? turret.getShooterDistanceIn() : Double.NaN);
                    putIfFinite(packet, "distance.raw_vision_in", turret.getRawDistanceIn());
                    putIfFinite(packet, "distance.tracked_in",
                            turret.hasDistance() ? turret.getDistanceIn() : Double.NaN);
                    packet.put("vision.target_visible", turret.hasTarget() ? 1.0 : 0.0);
                    packet.put("vision.tx_deg", turret.getFilteredTxDeg());
                    packet.put("vision.selected_tag_id", turret.getSelectedTagId());
                    packet.put("vision.cluster_first_id", turret.getSelectedClusterFirstId());

                    packet.put("turret.current_ticks", turret.getCurrentTicks());
                    packet.put("turret.power", turret.getAppliedPower());
                    dashboard.sendTelemetryPacket(packet);
                }
            }
        } finally {
            tuner.restore();
            turret.stop();
            shooter.stop();
            robot.intake.setPower(0);
            robot.transfer.setPower(0);
            recorder.close();
        }
    }

    private void putIfFinite(TelemetryPacket packet, String key, double value) {
        if (Double.isFinite(value)) packet.put(key, value);
    }

    private boolean validGain(double gain) {
        return Double.isFinite(gain) && gain >= 0;
    }

    private String formatUsedDistance(turretSubsystem turret) {
        double distance = turret.getShooterDistanceIn();
        return turret.hasDistance() && Double.isFinite(distance) && distance > 0
                ? formatDistance(distance) : "NO VALID DISTANCE";
    }

    private String formatDistance(double distance) {
        return Double.isFinite(distance) && distance > 0
                ? String.format(java.util.Locale.US, "%.1f in", distance) : "N/A";
    }

    private String distanceStatus(turretSubsystem turret) {
        if (turret.hasDistance() && Double.isFinite(turret.getShooterDistanceIn())) {
            return turret.hasTarget()
                    ? "SELECTED TARGET CELL TAG RANGE"
                    : "HELD LAST TARGET-TAG RANGE (NO HELPER/ODO RPM UPDATE)";
        }
        if (turret.hasTarget()) {
            return "TAG FOUND, BUT CAMERA HEIGHT/ANGLE DID NOT PRODUCE A RANGE";
        }
        String ids = turret.getVisibleTagIds();
        if (ids != null && !ids.equals("none") && !ids.equals("none BIOBUZZ")) {
            return "TAG SEEN, BUT CELL ORIENTATION WAS REJECTED";
        }
        return "NO TARGET CELL: aim camera at HIVE; X=RED, Y=BLUE";
    }
}
