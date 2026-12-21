package org.firstinspires.ftc.teamcode.opmodes.competitionTeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turret.PoseFusionFilter;
import org.firstinspires.ftc.teamcode.subsystems.turret.ShotGate;
import org.firstinspires.ftc.teamcode.subsystems.turret.VisionPoseEstimator;

import java.util.Map;

/** Shared implementation for the alliance-specific competition TeleOps. */
public abstract class biobuzzTeleop extends LinearOpMode {

    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_POWER = 1.0;
    private static final double TRANSFER_TICKS_PER_REVOLUTION = 28.0;
    private static final double MANUAL_TURRET_POWER = 0.60;
    private static final double DRIVE_STICK_DEADBAND = 0.05;
    private static final double DASHBOARD_PERIOD_SECONDS = 0.050;
    private static final double OUTTAKE_CURRENT_SAMPLE_SECONDS = 0.100;
    private static final double TELEOP_DURATION_SECONDS = 120.0;
    private static final double ENDGAME_WARNING_REMAINING_SECONDS = 30.0;
    private static final double FINAL_COUNTDOWN_REMAINING_SECONDS = 10.0;

    private FlightRecorder rec;
    private turretSubsystem turret;
    private shooterSubsystem shooter;
    private ElapsedTime loopTimer;
    private ElapsedTime matchTimer;
    private ElapsedTime dashboardTimer;
    private ElapsedTime outtakeCurrentTimer;
    private FtcDashboard dashboard;
    private double outtakeCurrentAmps = Double.NaN;

    private boolean intakeToggle = false;
    private boolean outtakeToggle = false;
    private boolean lastRightTrigger = false;
    private boolean lastLeftTrigger = false;
    private boolean lastManualAimButton = false;
    private boolean lastTurretZeroButton = false;
    private boolean lastLimelightBroken = false;
    private boolean lastTransferFeeding = false;
    /** Bump protection: A feeds only while the turret is on its aim point. */
    private final ShotGate shotGate = new ShotGate();
    private boolean lastShotGatePaused = false;
    private boolean autoAimEnabled = true;
    private boolean endgameWarningTriggered = false;
    private boolean finalWarningTriggered = false;

    protected abstract turretSubsystem.Alliance competitionAlliance();

    @Override
    public void runOpMode() {
        Hardware.resetInstance();
        Hardware robot = Hardware.getInstance(hardwareMap);
        // Test OpModes can toggle this static setting. Competition TeleOp always
        // starts with field-relative hive memory enabled and cannot disable it accidentally.
        turretSubsystem.ODOMETRY_FUSION_ENABLED = true;

        // The Pedro Follower was only used for a pose readout and cost a second Pinpoint I2C read every
        // loop (the turret already reads Pinpoint). Pose now comes from the Pinpoint via Hardware.
        turret = new turretSubsystem(robot);
        shooter = new shooterSubsystem(robot);
        loopTimer = new ElapsedTime();
        matchTimer = new ElapsedTime();
        dashboardTimer = new ElapsedTime();
        outtakeCurrentTimer = new ElapsedTime();
        dashboard = FtcDashboard.getInstance();
        robot.intake.setPower(0);
        robot.transfer.setPower(0);

        rec = FlightRecorder.start("teleop");
        Map<String, String> cfg = turretSubsystem.configSnapshot();
        cfg.putAll(shooter.configSnapshot());
        cfg.put("opmode", getClass().getSimpleName());
        cfg.put("tune_version", turretSubsystem.TUNE_VERSION);
        rec.writeConfig(cfg);
        rec.event("--- ODOMETRY INIT ---\n" + robot.getOdometryReport());
        turret.setRecorder(rec);
        robot.enableManualBulkReads();     // one hub read per loop; beginLoop() below refreshes it
        telemetry.setMsTransmissionInterval(100);

        turret.setAlliance(competitionAlliance());
        turret.setAutoAimEnabled(true);
        shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);

        while (!isStarted() && !isStopRequested()) {
            turret.refreshVisionPipeline();
            telemetry.addLine("Robot Initialized with Turret & Robot-Centric Drive");
            telemetry.addData("Limelight Pipeline", turret.getVisionPipelineStatus());
            telemetry.addData("Fixed Alliance", turret.getAlliance());
            telemetry.addLine("Auto-aim will start ENABLED");
            addControlsTelemetry();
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

        rec.event("OPMODE_START tune=" + turretSubsystem.TUNE_VERSION + " alliance=" + competitionAlliance());
        loopTimer.reset();
        matchTimer.reset();
        dashboardTimer.reset();
        outtakeCurrentTimer.reset();
        endgameWarningTriggered = false;
        finalWarningTriggered = false;
        lastLimelightBroken = false;
        lastTransferFeeding = false;
        lastRightTrigger = gamepad1.right_trigger > 0.5;
        lastLeftTrigger = gamepad1.left_trigger > 0.5;
        lastManualAimButton = gamepad1.y;
        lastTurretZeroButton = gamepad1.start;

        try {
            while (opModeIsActive()) {
                robot.beginLoop();
                double dtSeconds = loopTimer.seconds();
                loopTimer.reset();

                double forward = -applyDeadband(gamepad1.left_stick_y);
                double lateral = applyDeadband(gamepad1.left_stick_x);
                double turn = applyDeadband(gamepad1.right_stick_x);

                boolean currentRightTrigger = gamepad1.right_trigger > 0.5;
                if (currentRightTrigger && !lastRightTrigger) {
                    intakeToggle = !intakeToggle;
                    if (intakeToggle) {
                        gamepad1.rumbleBlips(1);
                    }
                }
                lastRightTrigger = currentRightTrigger;

                boolean currentLeftTrigger = gamepad1.left_trigger > 0.5;
                if (currentLeftTrigger && !lastLeftTrigger) {
                    outtakeToggle = !outtakeToggle;
                    if (outtakeToggle) {
                        gamepad1.rumbleBlips(1);
                    }
                }
                lastLeftTrigger = currentLeftTrigger;

                boolean spit = gamepad1.right_bumper;

                if (spit) {
                    robot.intake.setPower(-INTAKE_POWER);
                } else {
                    robot.intake.setPower(intakeToggle ? INTAKE_POWER : 0.0);
                }

                if (turret.hasDistance()) {
                    shooter.setTargetForDistance(turret.getShooterDistanceIn());
                } else {
                    shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
                }
                shooter.setShooterEnabled(outtakeToggle);
                shooter.update(dtSeconds);

                boolean transferRequested = gamepad1.a;
                boolean transferReverse = gamepad1.x;

                // Auto-aim starts enabled. Tap Y to switch to/from manual aiming.
                boolean manualAimButton = gamepad1.y;
                if (manualAimButton && !lastManualAimButton) {
                    autoAimEnabled = !autoAimEnabled;
                }
                lastManualAimButton = manualAimButton;

                // START only redefines the current physical turret position as zero.
                // It preserves whichever auto/manual mode the driver already selected.
                boolean turretZeroPressed = gamepad1.start;
                if (turretZeroPressed && !lastTurretZeroButton) {
                    turret.zeroAtCurrentPosition();
                    rec.event("TURRET_ZERO raw=" + robot.getTurretRawEncoderTicks()
                            + " zero=" + robot.getTurretEncoderZeroTicks());
                }
                lastTurretZeroButton = turretZeroPressed;
                turret.setAutoAimEnabled(autoAimEnabled);

                double manualTurretCommand = (gamepad1.dpad_right ? 1.0 : 0.0)
                        - (gamepad1.dpad_left ? 1.0 : 0.0);
                turret.setManualPower(manualTurretCommand * MANUAL_TURRET_POWER);
                turret.update(dtSeconds);

                // Keep readiness as telemetry for the driver/log, but A always owns
                // forward transfer directly. The driver decides when to release a shot.
                boolean shotReady = shooter.isAtSpeed()
                        && (!autoAimEnabled || turret.isAimReady());
                double percentErrorShooter = Math.abs(shooter.getCommandedRpm() - shooter.getActualRpm()) / 100.0;
                double percentErrorTurret = Math.abs(turret.getTargetTicks() - turret.getCurrentTicks()) / 100.0;
                // Bump protection: while A is held, feed only while the turret is on its aim
                // point (which already includes the driving + ball-flight lead, so it works
                // while moving). A bump knocks it off; feeding pauses and resumes by itself.
                // A + B forces feeding anyway. Manual aim (Y) always feeds.
                boolean feedOverride = gamepad1.b;
                boolean onAim = shotGate.update(autoAimEnabled, feedOverride,
                        turret.getPositionErrorTicks(),
                        turret.getFilteredMotorVelocityTicksPerSecond(),
                        turret.getTargetVelocityTicksPerSecond());
                boolean shotGatePaused = transferRequested && !onAim;
                if (shotGatePaused && !lastShotGatePaused) {
                    rec.event(String.format(java.util.Locale.US,
                            "SHOT_GATE_PAUSE reason=%s posErr=%.1f vel=%.0f targetVel=%.0f",
                            shotGate.getReason(), turret.getPositionErrorTicks(),
                            turret.getFilteredMotorVelocityTicksPerSecond(),
                            turret.getTargetVelocityTicksPerSecond()));
                } else if (!shotGatePaused && lastShotGatePaused && transferRequested) {
                    rec.event("SHOT_GATE_RESUME");
                }
                lastShotGatePaused = shotGatePaused;
                boolean transferFeeding = transferRequested && onAim;
                if (transferFeeding && !lastTransferFeeding) {
                    gamepad1.rumbleBlips(1);
                }
                lastTransferFeeding = transferFeeding;

                if (transferFeeding) {
                    robot.transfer.setPower(TRANSFER_POWER);
                } else if (transferReverse) {
                    robot.transfer.setPower(-TRANSFER_POWER);
                } else {
                    robot.transfer.setPower(0);
                }

                if (outtakeCurrentTimer.seconds() >= OUTTAKE_CURRENT_SAMPLE_SECONDS) {
                    outtakeCurrentTimer.reset();
                    try {
                        outtakeCurrentAmps = robot.readOuttakeCurrentAmps();
                    } catch (Throwable ignored) { }
                }

                // Treat Limelight as "broken" if its status indicates an error/disconnected state.
                String visionStatus = turret.getVisionPipelineStatus();
                boolean limelightBroken = visionStatus == null
                        || visionStatus.toLowerCase(java.util.Locale.US).contains("error")
                        || visionStatus.toLowerCase(java.util.Locale.US).contains("fail")
                        || visionStatus.toLowerCase(java.util.Locale.US).contains("offline")
                        || visionStatus.toLowerCase(java.util.Locale.US).contains("disconnect");

                if (limelightBroken && !lastLimelightBroken) {
                    gamepad1.rumbleBlips(3);
                }
                lastLimelightBroken = limelightBroken;

                if (limelightBroken) {
                    // Red: Limelight is broken / offline
                    gamepad1.setLedColor(1.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
                } else if (shotReady) {
                    // Green: Both turret and shooter are ready
                    gamepad1.setLedColor(0.0, 1.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
                } else if (turret.isAimReady() && !shooter.isAtSpeed()) {
                    // Yellow: Turret is aligned, flywheel still spinning up
                    gamepad1.setLedColor(1.0, 1.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
                } else {
                    // Off when still aligning / idle
                    gamepad1.setLedColor(0.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
                }

                double remainingSeconds = Math.max(0.0, TELEOP_DURATION_SECONDS - matchTimer.seconds());
                if (!endgameWarningTriggered && remainingSeconds <= ENDGAME_WARNING_REMAINING_SECONDS) {
                    endgameWarningTriggered = true;
                    gamepad1.rumbleBlips(1);
                }
                if (!finalWarningTriggered && remainingSeconds <= FINAL_COUNTDOWN_REMAINING_SECONDS) {
                    finalWarningTriggered = true;
                    gamepad1.rumbleBlips(2);
                }

                double transferCommand = transferFeeding ? TRANSFER_POWER
                        : transferReverse ? -TRANSFER_POWER : 0.0;
                double transferRpm = robot.transfer.getVelocity() * 60.0
                        / TRANSFER_TICKS_PER_REVOLUTION;

                // Auto-aim moves only the turret. Chassis rotation is always the
                // driver's right-stick command.
                double driveTurn = turn;

                double denominator = Math.max(
                        Math.abs(forward) + Math.abs(lateral) + Math.abs(driveTurn), 1.0);
                robot.lf.setPower((forward + lateral + driveTurn) / denominator);
                robot.lb.setPower((forward - lateral + driveTurn) / denominator);
                robot.rf.setPower((forward - lateral - driveTurn) / denominator);
                robot.rb.setPower((forward + lateral - driveTurn) / denominator);

                // ---- flight recorder row ----
                turret.logTo(rec);
                rec.put("op_dt_ms", dtSeconds * 1000.0);
                rec.put("in_forward", forward);
                rec.put("in_lateral", lateral);
                rec.put("in_turn", turn);
                rec.put("in_autoaim", autoAimEnabled);
                rec.put("in_dpad_manual", manualTurretCommand);
                rec.put("in_intake_on", intakeToggle);
                rec.put("in_outtake_on", outtakeToggle);
                rec.put("in_transfer_requested", transferRequested);
                rec.put("shot_ready", shotReady);
                rec.put("shoot_gate_on_aim", onAim);
                rec.put("shoot_gate_paused", shotGatePaused);
                rec.put("in_feed_override", feedOverride);
                rec.put("in_transfer_command", transferCommand);
                rec.put("transfer_actual_rpm", transferRpm);
                rec.put("shoot_current_a", outtakeCurrentAmps);
                shooter.logTo(rec);
                rec.endRow();

                sendDashboardTelemetry(
                        dtSeconds, transferRequested, shotReady,
                        transferCommand, transferRpm);

                telemetry.addData("Match Time Left", "%.1f s", remainingSeconds);
                telemetry.addData("Turret Mode", autoAimEnabled ? "AUTO-AIM" : "MANUAL");
                telemetry.addData("Limelight Pipeline", turret.getVisionPipelineStatus());
                telemetry.addData("Aim Source", "%s (%s)",
                        turret.getTrackingState(), turret.getTrackingStateReason());
                telemetry.addData("Target Visible", turret.hasTarget()
                        ? "YES (ID: " + turret.getSelectedTagId() + ")"
                        : turret.isLandmarkTrackingActive()
                        ? "LANDMARK TAGS (target IDs hidden)"
                        : turret.isOdometryTrackingActive()
                        ? "ODOMETRY MEMORY" : "NO");
                telemetry.addData("Landmark Assist", "links=%d sourceCluster=%d active=%s",
                        turret.getLandmarkLinkCount(),
                        turret.getLandmarkSourceClusterFirstId(),
                        turret.isLandmarkTrackingActive());
                telemetry.addData("Velocity Prediction", "rate=%+.1f deg/s lead=%+.2f deg",
                        turret.getTargetBearingRateDegPerSec(),
                        turret.getPredictionLeadDeg());
                telemetry.addData("Visual Correction Age", "%.0f / %.0f ms ready window",
                        turret.getVisualCorrectionAgeMs(),
                        turretSubsystem.VISUAL_READY_MAX_AGE_MS);
                telemetry.addData("Hive Field Memory",
                        !turret.hasFieldTargetMemory() ? "EMPTY"
                                : turret.isOdometryPoseValid()
                                ? "SAVED / TRACKING"
                                : "SAVED / ODOMETRY INVALID");
                telemetry.addData("Hive Field Point", turret.hasFieldTargetMemory()
                        ? String.format(java.util.Locale.US, "x=%.1f y=%.1f in",
                        turret.getFieldTargetXIn(), turret.getFieldTargetYIn())
                        : "EMPTY");
                telemetry.addData("Turret Reachability", turret.isTargetClamped()
                        ? String.format(java.util.Locale.US,
                        "UNREACHABLE %.1f -> %.1f ticks; TURN ROBOT TOWARD HIVE",
                        turret.getRequestedTargetTicks(), turret.getTargetTicks())
                        : "reachable");
                telemetry.addData("Turret Ticks", "current=%d target=%.1f limits=[%d, %d]",
                        turret.getCurrentTicks(), turret.getTargetTicks(),
                        turretSubsystem.MIN_TURRET_TICKS,
                        turretSubsystem.MAX_TURRET_TICKS);
                telemetry.addData("Turret Encoder", "relative=%d = raw %d - saved zero %d",
                        turret.getCurrentTicks(), robot.getTurretRawEncoderTicks(),
                        robot.getTurretEncoderZeroTicks());
                telemetry.addData("Turret Safety", turret.hasHardLimitFault()
                        ? "HARD LIMIT: auto blocked; use manual only toward center, then START"
                        : "relative limits OK");
                telemetry.addData("Turret Zero", "press START only while mechanically centered");
                telemetry.addData("All BIOBUZZ IDs", turret.getVisibleTagIds());
                telemetry.addData("Alliance / CELL", "%s / %s",
                        turret.getAlliance(), turret.getSelectedClusterName());
                telemetry.addData("CELL Roll", Double.isFinite(turret.getSelectedClusterRollDeg())
                        ? String.format("%.1f deg (UP)", turret.getSelectedClusterRollDeg())
                        : "no scorable CELL");
                telemetry.addData("Side Aim", "camera=%+.1f shooter=%+.1f, offset=%+.1f in (%+.2f deg)",
                        turret.getCameraSideOfClusterIn(), turret.getShooterSideOfClusterIn(),
                        turret.getBankAimOffsetIn(), turret.getBankAimCorrectionDeg());
                telemetry.addData("Bank Target", "%s side of hive",
                        turret.getBankAimSide());
                telemetry.addData("Bank Switch Guard", "cross=%.1f in hold=%.0f ms remaining=%.0f ms",
                        turretSubsystem.BANK_AIM_SWITCH_HYSTERESIS_IN,
                        turretSubsystem.BANK_AIM_SWITCH_HOLD_MS,
                        turret.getBankAimSwitchRemainingMs());
                telemetry.addData("RGB Command", outtakeToggle
                                ? "position=%.3f, pulse=%.0f us" : "OFF (outtake disabled)",
                        turret.getIndicatorPosition(), turret.getIndicatorPulseUs());
                double shooterDistanceIn = turret.getShooterDistanceIn();
                telemetry.addData("Shooter Range",
                        turret.hasDistance() && Double.isFinite(shooterDistanceIn)
                                && shooterDistanceIn > 0
                                ? String.format(java.util.Locale.US, "%.1f in", shooterDistanceIn)
                                : "NO VALID RANGE (RPM fallback active)");
                telemetry.addData("Range Source",
                        turret.hasDistance() && Double.isFinite(shooterDistanceIn)
                                ? turret.isDistanceFrozenAfterShot()
                                ? "HELD TARGET-TAG RANGE (SHOT)"
                                : turret.hasTarget()
                                ? "SELECTED TARGET CELL TAGS"
                                : "HELD LAST TARGET-TAG RANGE"
                                : turret.hasTarget()
                                ? "TAG VISIBLE; CAMERA GEOMETRY INVALID"
                                : "NO ALLOWED TAG");
                telemetry.addData("Range Protection", "shotFreeze=%s raw=%.1f disagreement=%+.1f in",
                        turret.isDistanceFrozenAfterShot(), turret.getRawDistanceIn(),
                        turret.getRangeDisagreementIn());
                telemetry.addData("Chassis Aim Assist", "DISABLED");
                telemetry.addData("Aim Ready?", turret.isAimReady() ? "READY" : "ALIGNING");
                telemetry.addData("Intake Toggle", intakeToggle ? "ON" : "OFF");
                telemetry.addData("Outtake Toggle", outtakeToggle ? "ON" : "OFF");
                telemetry.addData("Shooter RPM", "target=%.0f actual=%.0f %s",
                        shooter.getTargetRpm(), shooter.getActualRpm(),
                        !outtakeToggle ? "OFF"
                                : shooter.isAtSpeed() ? "READY" : "SPINNING UP");
                telemetry.addData("Transfer", shotGatePaused
                        ? "PAUSED: turret " + shotGate.getReason() + " (A+B forces)"
                        : transferFeeding ? "FEEDING (A)"
                        : transferReverse ? "REVERSING (X)" : "OFF");
                telemetry.addData("Odo pose", "x=%.1f y=%.1f hdg=%.1f",
                        robot.odo.getPosX(DistanceUnit.INCH),
                        robot.odo.getPosY(DistanceUnit.INCH),
                        Math.toDegrees(robot.odo.getHeading(
                                AngleUnit.RADIANS)));
                telemetry.addData("FUSION", "ON (competition locked)");
                telemetry.addData("Ready after stop (ms)", "%.0f", turret.getReadyAfterStopMs());
                telemetry.addData("Log", rec.getStatus());
                addControlsTelemetry();

                telemetry.update();
            }
        } catch (Throwable t) {
            rec.exception("biobuzzTeleop loop", t);
            throw t;
        } finally {
            robot.lf.setPower(0);
            robot.lb.setPower(0);
            robot.rf.setPower(0);
            robot.rb.setPower(0);
            turret.stop();
            shooter.stop();
            robot.intake.setPower(0);
            robot.transfer.setPower(0);
            rec.event("OPMODE_END");
            rec.close();
        }
    }

    /** Numeric-only packet: each stable key can be selected directly in Dashboard graphs. */
    private void sendDashboardTelemetry(
            double dtSeconds, boolean transferRequested, boolean shotReady,
            double transferCommand, double transferRpm) {
        if (dashboardTimer.seconds() < DASHBOARD_PERIOD_SECONDS) return;
        dashboardTimer.reset();

        double actualRpm = shooter.getActualRpm();
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("shooter.target_rpm", shooter.getTargetRpm());
        packet.put("shooter.commanded_rpm", shooter.getCommandedRpm());
        packet.put("shooter.actual_rpm", actualRpm);
        packet.put("shooter.error_rpm", shooter.getTargetRpm() - actualRpm);
        packet.put("shooter.power", shooter.getAppliedPower());
        packet.put("shooter.p_term", shooter.getPTerm());
        packet.put("shooter.i_term", shooter.getITerm());
        packet.put("shooter.d_term", shooter.getDTerm());
        packet.put("shooter.f_term", shooter.getFTerm());
        packet.put("shooter.recovery_boost", shooter.getRecoveryBoostPower());
        packet.put("shooter.ready", shooter.isAtSpeed() ? 1.0 : 0.0);
        putIfFinite(packet, "shooter.distance_bucket_in", shooter.getDistanceBucketIn());
        putIfFinite(packet, "shooter.current_a", outtakeCurrentAmps);

        packet.put("transfer.command", transferCommand);
        packet.put("transfer.actual_rpm", transferRpm);
        packet.put("transfer.requested", transferRequested ? 1.0 : 0.0);
        packet.put("transfer.shot_ready", shotReady ? 1.0 : 0.0);

        packet.put("turret.current_ticks", turret.getCurrentTicks());
        packet.put("turret.raw_encoder_ticks", turret.getRawEncoderTicks());
        packet.put("turret.zero_offset_ticks", turret.getEncoderZeroTicks());
        packet.put("turret.requested_target_ticks", turret.getRequestedTargetTicks());
        packet.put("turret.target_ticks", turret.getTargetTicks());
        packet.put("turret.target_clamped", turret.isTargetClamped() ? 1.0 : 0.0);
        packet.put("turret.field_target_x_in", turret.getFieldTargetXIn());
        packet.put("turret.field_target_y_in", turret.getFieldTargetYIn());
        packet.put("turret.error_ticks", turret.getPositionErrorTicks());
        packet.put("turret.velocity_tps", turret.getFilteredMotorVelocityTicksPerSecond());
        packet.put("turret.power", turret.getAppliedPower());
        packet.put("turret.tx_deg", turret.getFilteredTxDeg());
        packet.put("turret.aim_ready", turret.isAimReady() ? 1.0 : 0.0);
        packet.put("turret.visual_correction_age_ms", turret.getVisualCorrectionAgeMs());
        packet.put("turret.target_visible", turret.hasTarget() ? 1.0 : 0.0);
        packet.put("turret.landmark_active",
                turret.isLandmarkTrackingActive() ? 1.0 : 0.0);
        packet.put("turret.landmark_links", turret.getLandmarkLinkCount());
        packet.put("turret.landmark_source_cluster",
                turret.getLandmarkSourceClusterFirstId());
        packet.put("turret.target_rate_deg_s",
                turret.getTargetBearingRateDegPerSec());
        packet.put("turret.prediction_lead_deg", turret.getPredictionLeadDeg());
        packet.put("turret.field_memory_valid", turret.hasFieldTargetMemory() ? 1.0 : 0.0);
        packet.put("turret.hard_limit_fault", turret.hasHardLimitFault() ? 1.0 : 0.0);
        packet.put("turret.odometry_pose_valid", turret.isOdometryPoseValid() ? 1.0 : 0.0);
        packet.put("turret.range_valid", turret.hasDistance() ? 1.0 : 0.0);
        packet.put("turret.selected_tag_id", turret.getSelectedTagId());
        packet.put("turret.cluster_first_id", turret.getSelectedClusterFirstId());
        putIfFinite(packet, "turret.distance_in", turret.getDistanceIn());
        putIfFinite(packet, "turret.raw_distance_in", turret.getRawDistanceIn());
        putIfFinite(packet, "turret.fused_distance_in", turret.getFusedDistanceIn());
        putIfFinite(packet, "turret.shooter_distance_in", turret.getShooterDistanceIn());
        putIfFinite(packet, "turret.range_disagreement_in", turret.getRangeDisagreementIn());
        packet.put("turret.distance_shot_freeze",
                turret.isDistanceFrozenAfterShot() ? 1.0 : 0.0);
        packet.put("turret.fused_distance_valid", turret.hasFusedDistance() ? 1.0 : 0.0);
        packet.put("turret.robot_speed_in_s", turret.getRobotSpeedInPerSec());
        packet.put("turret.geometry_valid", turret.isClusterGeometryValid() ? 1.0 : 0.0);
        putIfFinite(packet, "battery.volts", turret.getBatteryVolts());
        packet.put("loop.ms", dtSeconds * 1000.0);
        drawFieldPoses(packet);

        dashboard.sendTelemetryPacket(packet);
    }

    // Last vision pose, held briefly so the dashboard dot doesn't flicker between frames.
    private double shownVisionX = Double.NaN, shownVisionY = Double.NaN;
    private long shownVisionMs;
    private static final long VISION_DOT_HOLD_MS = 500;

    /**
     * Display only (decision 0004): odometry robot in white, fused robot in green, vision pose
     * in magenta, and the HIVE pivots, on the FTC Dashboard field. Dashboard is centre-origin,
     * so Pedro - 72. The pose.* numbers feed tools/live_pose_view.py.
     */
    private void drawFieldPoses(TelemetryPacket packet) {
        final double c = 72.0;
        Canvas field = packet.fieldOverlay();
        field.setStroke("#888888");
        field.strokeLine(59.25 - c, 58 - c, 59.25 - c, 86 - c);
        field.strokeLine(84.75 - c, 58 - c, 84.75 - c, 86 - c);
        double[] odo = turret.getRawOdometryPose();   // raw Pinpoint; fused is drawn separately
        if (odo != null && Double.isFinite(odo[0])) {
            double x = odo[0] - c, y = odo[1] - c, h = odo[2];
            field.setStroke("#ffffff");
            field.strokeCircle(x, y, 9);
            field.strokeLine(x, y, x + 9 * Math.cos(h), y + 9 * Math.sin(h));
            // Pedro-frame numbers for tools/live_pose_view.py (odometry / vision / fused).
            packet.put("pose.odo_x", odo[0]);
            packet.put("pose.odo_y", odo[1]);
            packet.put("pose.odo_h_deg", Math.toDegrees(h));
            PoseFusionFilter pf = turret.getPoseFilter();
            if (pf.isSeeded()) {
                double fx = pf.fusedX(odo[0]), fy = pf.fusedY(odo[1]);
                packet.put("pose.fused_x", fx);
                packet.put("pose.fused_y", fy);
                packet.put("pose.fused_sigma", pf.getSigmaIn());
                field.setStroke("#00a05a");
                field.strokeCircle(fx - c, fy - c, 9);
                field.strokeLine(fx - c, fy - c, fx - c + 9 * Math.cos(h), fy - c + 9 * Math.sin(h));
            }
        }
        VisionPoseEstimator.Result vp = turret.getVisionPose();
        long nowMs = System.currentTimeMillis();
        if (vp.valid) {
            shownVisionX = vp.xIn;
            shownVisionY = vp.yIn;
            shownVisionMs = nowMs;
            packet.put("pose.vision_x", vp.xIn);
            packet.put("pose.vision_y", vp.yIn);
            packet.put("vision_pose.err_in", vp.errorIn);
            packet.put("vision_pose.tags", vp.tagsUsed);
        }
        if (Double.isFinite(shownVisionX) && nowMs - shownVisionMs < VISION_DOT_HOLD_MS) {
            field.setFill("#e0115f");
            field.fillCircle(shownVisionX - c, shownVisionY - c, 3);
        }
    }

    private void putIfFinite(TelemetryPacket packet, String key, double value) {
        if (Double.isFinite(value)) packet.put(key, value);
    }

    private static double applyDeadband(double value) {
        return Math.abs(value) < DRIVE_STICK_DEADBAND ? 0.0 : value;
    }

    private void addControlsTelemetry() {
        telemetry.addLine();
        telemetry.addLine("=== GAMEPAD 1 CONTROLS ===");
        telemetry.addData("Alliance", competitionAlliance());
        telemetry.addLine("Left Stick: Drive/strafe | Right Stick X: Turn");
        telemetry.addLine("RT (tap): Toggle intake | RB (hold): Reverse intake");
        telemetry.addLine("LT (tap): Toggle flywheel | A (hold): Transfer forward | X (hold): Reverse transfer");
        telemetry.addLine("Y (tap): Toggle auto/manual aiming (starts AUTO)");
        telemetry.addLine("D-pad L/R (hold): Move turret while in MANUAL");
        telemetry.addLine("START: set current turret position to 0 (mode unchanged)");
        telemetry.addLine("Keep a HIVE in camera view; right stick owns chassis turn");
        telemetry.addLine("A always feeds; Aim Ready is advisory only");
        telemetry.addLine("LED: red=limelight error, yellow=spinning up, green=shot ready | Rumble: intake/outtake/transfer ON");
    }
}
//package org.firstinspires.ftc.teamcode.opmodes.competitionTeleOp;
//
//import com.acmerobotics.dashboard.FtcDashboard;
//import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.hardware.Gamepad;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
//import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
//import org.firstinspires.ftc.teamcode.hardware.Hardware;
//import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
//import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
//
//import java.util.Map;
//
///** Shared implementation for the alliance-specific competition TeleOps. */
//public abstract class biobuzzTeleop extends LinearOpMode {
//
//    private static final double INTAKE_POWER = 1.0;
//    private static final double TRANSFER_POWER = 1.0;
//    private static final double TRANSFER_TICKS_PER_REVOLUTION = 28.0;
//    private static final double MANUAL_TURRET_POWER = 0.60;
//    private static final double DRIVE_STICK_DEADBAND = 0.05;
//    private static final double DASHBOARD_PERIOD_SECONDS = 0.050;
//    private static final double OUTTAKE_CURRENT_SAMPLE_SECONDS = 0.100;
//
//    private FlightRecorder rec;
//    private turretSubsystem turret;
//    private shooterSubsystem shooter;
//    private ElapsedTime loopTimer;
//    private ElapsedTime dashboardTimer;
//    private ElapsedTime outtakeCurrentTimer;
//    private FtcDashboard dashboard;
//    private double outtakeCurrentAmps = Double.NaN;
//
//    private boolean intakeToggle = false;
//    private boolean outtakeToggle = false;
//    private boolean lastRightTrigger = false;
//    private boolean lastLeftTrigger = false;
//    private boolean lastManualAimButton = false;
//    private boolean lastTurretZeroButton = false;
//    private boolean autoAimEnabled = true;
//
//    protected abstract turretSubsystem.Alliance competitionAlliance();
//
//    @Override
//    public void runOpMode() {
//        Hardware.resetInstance();
//        Hardware robot = Hardware.getInstance(hardwareMap);
//        // Test OpModes can toggle this static setting. Competition TeleOp always
//        // starts with field-relative hive memory enabled and cannot disable it accidentally.
//        turretSubsystem.ODOMETRY_FUSION_ENABLED = true;
//
//        // The Pedro Follower was only used for a pose readout and cost a second Pinpoint I2C read every
//        // loop (the turret already reads Pinpoint). Pose now comes from the Pinpoint via Hardware.
//        turret = new turretSubsystem(robot);
//        shooter = new shooterSubsystem(robot);
//        loopTimer = new ElapsedTime();
//        dashboardTimer = new ElapsedTime();
//        outtakeCurrentTimer = new ElapsedTime();
//        dashboard = FtcDashboard.getInstance();
//        robot.intake.setPower(0);
//        robot.transfer.setPower(0);
//
//        rec = FlightRecorder.start("teleop");
//        Map<String, String> cfg = turretSubsystem.configSnapshot();
//        cfg.putAll(shooter.configSnapshot());
//        cfg.put("opmode", getClass().getSimpleName());
//        cfg.put("tune_version", turretSubsystem.TUNE_VERSION);
//        rec.writeConfig(cfg);
//        rec.event("--- ODOMETRY INIT ---\n" + robot.getOdometryReport());
//        turret.setRecorder(rec);
//        robot.enableManualBulkReads();     // one hub read per loop; beginLoop() below refreshes it
//        telemetry.setMsTransmissionInterval(100);
//
//        turret.setAlliance(competitionAlliance());
//        turret.setAutoAimEnabled(true);
//        shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
//
//        while (!isStarted() && !isStopRequested()) {
//            turret.refreshVisionPipeline();
//            telemetry.addLine("Robot Initialized with Turret & Robot-Centric Drive");
//            telemetry.addData("Limelight Pipeline", turret.getVisionPipelineStatus());
//            telemetry.addData("Fixed Alliance", turret.getAlliance());
//            telemetry.addLine("Auto-aim will start ENABLED");
//            addControlsTelemetry();
//            telemetry.update();
//            idle();
//        }
//
//        if (isStopRequested()) {
//            turret.stop();
//            shooter.stop();
//            robot.intake.setPower(0);
//            robot.transfer.setPower(0);
//            rec.close();
//            return;
//        }
//
//        rec.event("OPMODE_START tune=" + turretSubsystem.TUNE_VERSION + " alliance=" + competitionAlliance());
//        loopTimer.reset();
//        dashboardTimer.reset();
//        outtakeCurrentTimer.reset();
//        lastRightTrigger = gamepad1.right_trigger > 0.5;
//        lastLeftTrigger = gamepad1.left_trigger > 0.5;
//        lastManualAimButton = gamepad1.y;
//        lastTurretZeroButton = gamepad1.start;
//
//        try {
//            while (opModeIsActive()) {
//                robot.beginLoop();
//                double dtSeconds = loopTimer.seconds();
//                loopTimer.reset();
//
//                double forward = -applyDeadband(gamepad1.left_stick_y);
//                double lateral = applyDeadband(gamepad1.left_stick_x);
//                double turn = applyDeadband(gamepad1.right_stick_x);
//
//                boolean currentRightTrigger = gamepad1.right_trigger > 0.5;
//                if (currentRightTrigger && !lastRightTrigger) {
//                    intakeToggle = !intakeToggle;
//                }
//                lastRightTrigger = currentRightTrigger;
//
//                boolean currentLeftTrigger = gamepad1.left_trigger > 0.5;
//                if (currentLeftTrigger && !lastLeftTrigger) {
//                    outtakeToggle = !outtakeToggle;
//                }
//                lastLeftTrigger = currentLeftTrigger;
//
//                boolean spit = gamepad1.right_bumper;
//
//                if (spit) {
//                    robot.intake.setPower(-INTAKE_POWER);
//                } else {
//                    robot.intake.setPower(intakeToggle ? INTAKE_POWER : 0.0);
//                }
//
//                if (turret.hasDistance()) {
//                    shooter.setTargetForDistance(turret.getShooterDistanceIn());
//                } else {
//                    shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
//                }
//                shooter.setShooterEnabled(outtakeToggle);
//                shooter.update(dtSeconds);
//
//                boolean transferRequested = gamepad1.a;
//                boolean transferReverse = gamepad1.x;
//
//                // Auto-aim starts enabled. Tap Y to switch to/from manual aiming.
//                boolean manualAimButton = gamepad1.y;
//                if (manualAimButton && !lastManualAimButton) {
//                    autoAimEnabled = !autoAimEnabled;
//                }
//                lastManualAimButton = manualAimButton;
//
//                // START only redefines the current physical turret position as zero.
//                // It preserves whichever auto/manual mode the driver already selected.
//                boolean turretZeroPressed = gamepad1.start;
//                if (turretZeroPressed && !lastTurretZeroButton) {
//                    turret.zeroAtCurrentPosition();
//                    rec.event("TURRET_ZERO raw=" + robot.getTurretRawEncoderTicks()
//                            + " zero=" + robot.getTurretEncoderZeroTicks());
//                }
//                lastTurretZeroButton = turretZeroPressed;
//                turret.setAutoAimEnabled(autoAimEnabled);
//
//                double manualTurretCommand = (gamepad1.dpad_right ? 1.0 : 0.0)
//                        - (gamepad1.dpad_left ? 1.0 : 0.0);
//                turret.setManualPower(manualTurretCommand * MANUAL_TURRET_POWER);
//                turret.update(dtSeconds);
//
//                // Keep readiness as telemetry for the driver/log, but A always owns
//                // forward transfer directly. The driver decides when to release a shot.
//                boolean shotReady = shooter.isAtSpeed()
//                        && (!autoAimEnabled || turret.isAimReady());
//                double percentErrorShooter = Math.abs(shooter.getCommandedRpm() - shooter.getActualRpm()) / 100.0;
//                double percentErrorTurret = Math.abs(turret.getTargetTicks() - turret.getCurrentTicks()) / 100.0;
//                boolean transferFeeding = transferRequested;
//                if (transferFeeding) {
//                    robot.transfer.setPower(TRANSFER_POWER);
//                } else if (transferReverse) {
//                    robot.transfer.setPower(-TRANSFER_POWER);
//                } else {
//                    robot.transfer.setPower(0);
//                }
//
//                if (outtakeCurrentTimer.seconds() >= OUTTAKE_CURRENT_SAMPLE_SECONDS) {
//                    outtakeCurrentTimer.reset();
//                    try {
//                        outtakeCurrentAmps = robot.readOuttakeCurrentAmps();
//                    } catch (Throwable ignored) { }
//                }
//
//                if (percentErrorTurret < 0.10) {
//                    gamepad1.setLedColor(0.0, 1.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
//                    gamepad1.rumble(1.0 - (Math.min(1.0, percentErrorShooter)), 1.0 - (Math.min(1.0, percentErrorShooter)), Gamepad.RUMBLE_DURATION_CONTINUOUS);
//                } else {
//                    gamepad1.setLedColor(0.0, 0.0, 0.0, Gamepad.LED_DURATION_CONTINUOUS);
//                    gamepad1.stopRumble();
//                }
//
//                double transferCommand = transferFeeding ? TRANSFER_POWER
//                        : transferReverse ? -TRANSFER_POWER : 0.0;
//                double transferRpm = robot.transfer.getVelocity() * 60.0
//                        / TRANSFER_TICKS_PER_REVOLUTION;
//
//                // Auto-aim moves only the turret. Chassis rotation is always the
//                // driver's right-stick command.
//                double driveTurn = turn;
//
//                double denominator = Math.max(
//                        Math.abs(forward) + Math.abs(lateral) + Math.abs(driveTurn), 1.0);
//                robot.lf.setPower((forward + lateral + driveTurn) / denominator);
//                robot.lb.setPower((forward - lateral + driveTurn) / denominator);
//                robot.rf.setPower((forward - lateral - driveTurn) / denominator);
//                robot.rb.setPower((forward + lateral - driveTurn) / denominator);
//
//                // ---- flight recorder row ----
//                turret.logTo(rec);
//                rec.put("op_dt_ms", dtSeconds * 1000.0);
//                rec.put("in_forward", forward);
//                rec.put("in_lateral", lateral);
//                rec.put("in_turn", turn);
//                rec.put("in_autoaim", autoAimEnabled);
//                rec.put("in_dpad_manual", manualTurretCommand);
//                rec.put("in_intake_on", intakeToggle);
//                rec.put("in_outtake_on", outtakeToggle);
//                rec.put("in_transfer_requested", transferRequested);
//                rec.put("shot_ready", shotReady);
//                rec.put("in_transfer_command", transferCommand);
//                rec.put("transfer_actual_rpm", transferRpm);
//                rec.put("shoot_current_a", outtakeCurrentAmps);
//                shooter.logTo(rec);
//                rec.endRow();
//
//                sendDashboardTelemetry(
//                        dtSeconds, transferRequested, shotReady,
//                        transferCommand, transferRpm);
//
//                telemetry.addData("Turret Mode", autoAimEnabled ? "AUTO-AIM" : "MANUAL");
//                telemetry.addData("Limelight Pipeline", turret.getVisionPipelineStatus());
//                telemetry.addData("Aim Source", "%s (%s)",
//                        turret.getTrackingState(), turret.getTrackingStateReason());
//                telemetry.addData("Target Visible", turret.hasTarget()
//                        ? "YES (ID: " + turret.getSelectedTagId() + ")"
//                        : turret.isLandmarkTrackingActive()
//                          ? "LANDMARK TAGS (target IDs hidden)"
//                        : turret.isOdometryTrackingActive()
//                          ? "ODOMETRY MEMORY" : "NO");
//                telemetry.addData("Landmark Assist", "links=%d sourceCluster=%d active=%s",
//                        turret.getLandmarkLinkCount(),
//                        turret.getLandmarkSourceClusterFirstId(),
//                        turret.isLandmarkTrackingActive());
//                telemetry.addData("Velocity Prediction", "rate=%+.1f deg/s lead=%+.2f deg",
//                        turret.getTargetBearingRateDegPerSec(),
//                        turret.getPredictionLeadDeg());
//                telemetry.addData("Visual Correction Age", "%.0f / %.0f ms ready window",
//                        turret.getVisualCorrectionAgeMs(),
//                        turretSubsystem.VISUAL_READY_MAX_AGE_MS);
//                telemetry.addData("Hive Field Memory",
//                        !turret.hasFieldTargetMemory() ? "EMPTY"
//                                : turret.isOdometryPoseValid()
//                                  ? "SAVED / TRACKING"
//                                  : "SAVED / ODOMETRY INVALID");
//                telemetry.addData("Hive Field Point", turret.hasFieldTargetMemory()
//                        ? String.format(java.util.Locale.US, "x=%.1f y=%.1f in",
//                                turret.getFieldTargetXIn(), turret.getFieldTargetYIn())
//                        : "EMPTY");
//                telemetry.addData("Turret Reachability", turret.isTargetClamped()
//                        ? String.format(java.util.Locale.US,
//                                "UNREACHABLE %.1f -> %.1f ticks; TURN ROBOT TOWARD HIVE",
//                                turret.getRequestedTargetTicks(), turret.getTargetTicks())
//                        : "reachable");
//                telemetry.addData("Turret Ticks", "current=%d target=%.1f limits=[%d, %d]",
//                        turret.getCurrentTicks(), turret.getTargetTicks(),
//                        turretSubsystem.MIN_TURRET_TICKS,
//                        turretSubsystem.MAX_TURRET_TICKS);
//                telemetry.addData("Turret Encoder", "relative=%d = raw %d - saved zero %d",
//                        turret.getCurrentTicks(), robot.getTurretRawEncoderTicks(),
//                        robot.getTurretEncoderZeroTicks());
//                telemetry.addData("Turret Safety", turret.hasHardLimitFault()
//                        ? "HARD LIMIT: auto blocked; use manual only toward center, then START"
//                        : "relative limits OK");
//                telemetry.addData("Turret Zero", "press START only while mechanically centered");
//                telemetry.addData("All BIOBUZZ IDs", turret.getVisibleTagIds());
//                telemetry.addData("Alliance / CELL", "%s / %s",
//                        turret.getAlliance(), turret.getSelectedClusterName());
//                telemetry.addData("CELL Roll", Double.isFinite(turret.getSelectedClusterRollDeg())
//                        ? String.format("%.1f deg (UP)", turret.getSelectedClusterRollDeg())
//                        : "no scorable CELL");
//                telemetry.addData("Side Aim", "camera=%+.1f shooter=%+.1f, offset=%+.1f in (%+.2f deg)",
//                        turret.getCameraSideOfClusterIn(), turret.getShooterSideOfClusterIn(),
//                        turret.getBankAimOffsetIn(), turret.getBankAimCorrectionDeg());
//                telemetry.addData("Bank Target", "%s side of hive",
//                        turret.getBankAimSide());
//                telemetry.addData("Bank Switch Guard", "cross=%.1f in hold=%.0f ms remaining=%.0f ms",
//                        turretSubsystem.BANK_AIM_SWITCH_HYSTERESIS_IN,
//                        turretSubsystem.BANK_AIM_SWITCH_HOLD_MS,
//                        turret.getBankAimSwitchRemainingMs());
//                telemetry.addData("RGB Command", outtakeToggle
//                                ? "position=%.3f, pulse=%.0f us" : "OFF (outtake disabled)",
//                        turret.getIndicatorPosition(), turret.getIndicatorPulseUs());
//                double shooterDistanceIn = turret.getShooterDistanceIn();
//                telemetry.addData("Shooter Range",
//                        turret.hasDistance() && Double.isFinite(shooterDistanceIn)
//                                && shooterDistanceIn > 0
//                                ? String.format(java.util.Locale.US, "%.1f in", shooterDistanceIn)
//                                : "NO VALID RANGE (RPM fallback active)");
//                telemetry.addData("Range Source",
//                        turret.hasDistance() && Double.isFinite(shooterDistanceIn)
//                                ? turret.isDistanceFrozenAfterShot()
//                                  ? "HELD TARGET-TAG RANGE (SHOT)"
//                                  : turret.hasTarget()
//                                    ? "SELECTED TARGET CELL TAGS"
//                                    : "HELD LAST TARGET-TAG RANGE"
//                                : turret.hasTarget()
//                                  ? "TAG VISIBLE; CAMERA GEOMETRY INVALID"
//                                  : "NO ALLOWED TAG");
//                telemetry.addData("Range Protection", "shotFreeze=%s raw=%.1f disagreement=%+.1f in",
//                        turret.isDistanceFrozenAfterShot(), turret.getRawDistanceIn(),
//                        turret.getRangeDisagreementIn());
//                telemetry.addData("Chassis Aim Assist", "DISABLED");
//                telemetry.addData("Aim Ready?", turret.isAimReady() ? "READY" : "ALIGNING");
//                telemetry.addData("Intake Toggle", intakeToggle ? "ON" : "OFF");
//                telemetry.addData("Outtake Toggle", outtakeToggle ? "ON" : "OFF");
//                telemetry.addData("Shooter RPM", "target=%.0f actual=%.0f %s",
//                        shooter.getTargetRpm(), shooter.getActualRpm(),
//                        !outtakeToggle ? "OFF"
//                                : shooter.isAtSpeed() ? "READY" : "SPINNING UP");
//                telemetry.addData("Transfer", transferFeeding ? "FEEDING (A)"
//                        : transferReverse ? "REVERSING (X)" : "OFF");
//                telemetry.addData("Odo pose", "x=%.1f y=%.1f hdg=%.1f",
//                        robot.odo.getPosX(DistanceUnit.INCH),
//                        robot.odo.getPosY(DistanceUnit.INCH),
//                        Math.toDegrees(robot.odo.getHeading(
//                                AngleUnit.RADIANS)));
//                telemetry.addData("FUSION", "ON (competition locked)");
//                telemetry.addData("Ready after stop (ms)", "%.0f", turret.getReadyAfterStopMs());
//                telemetry.addData("Log", rec.getStatus());
//                addControlsTelemetry();
//
//                telemetry.update();
//            }
//        } catch (Throwable t) {
//            rec.exception("biobuzzTeleop loop", t);
//            throw t;
//        } finally {
//            robot.lf.setPower(0);
//            robot.lb.setPower(0);
//            robot.rf.setPower(0);
//            robot.rb.setPower(0);
//            turret.stop();
//            shooter.stop();
//            robot.intake.setPower(0);
//            robot.transfer.setPower(0);
//            rec.event("OPMODE_END");
//            rec.close();
//        }
//    }
//
//    /** Numeric-only packet: each stable key can be selected directly in Dashboard graphs. */
//    private void sendDashboardTelemetry(
//            double dtSeconds, boolean transferRequested, boolean shotReady,
//            double transferCommand, double transferRpm) {
//        if (dashboardTimer.seconds() < DASHBOARD_PERIOD_SECONDS) return;
//        dashboardTimer.reset();
//
//        double actualRpm = shooter.getActualRpm();
//        TelemetryPacket packet = new TelemetryPacket();
//        packet.put("shooter.target_rpm", shooter.getTargetRpm());
//        packet.put("shooter.commanded_rpm", shooter.getCommandedRpm());
//        packet.put("shooter.actual_rpm", actualRpm);
//        packet.put("shooter.error_rpm", shooter.getTargetRpm() - actualRpm);
//        packet.put("shooter.power", shooter.getAppliedPower());
//        packet.put("shooter.p_term", shooter.getPTerm());
//        packet.put("shooter.i_term", shooter.getITerm());
//        packet.put("shooter.d_term", shooter.getDTerm());
//        packet.put("shooter.f_term", shooter.getFTerm());
//        packet.put("shooter.recovery_boost", shooter.getRecoveryBoostPower());
//        packet.put("shooter.ready", shooter.isAtSpeed() ? 1.0 : 0.0);
//        putIfFinite(packet, "shooter.distance_bucket_in", shooter.getDistanceBucketIn());
//        putIfFinite(packet, "shooter.current_a", outtakeCurrentAmps);
//
//        packet.put("transfer.command", transferCommand);
//        packet.put("transfer.actual_rpm", transferRpm);
//        packet.put("transfer.requested", transferRequested ? 1.0 : 0.0);
//        packet.put("transfer.shot_ready", shotReady ? 1.0 : 0.0);
//
//        packet.put("turret.current_ticks", turret.getCurrentTicks());
//        packet.put("turret.raw_encoder_ticks", turret.getRawEncoderTicks());
//        packet.put("turret.zero_offset_ticks", turret.getEncoderZeroTicks());
//        packet.put("turret.requested_target_ticks", turret.getRequestedTargetTicks());
//        packet.put("turret.target_ticks", turret.getTargetTicks());
//        packet.put("turret.target_clamped", turret.isTargetClamped() ? 1.0 : 0.0);
//        packet.put("turret.field_target_x_in", turret.getFieldTargetXIn());
//        packet.put("turret.field_target_y_in", turret.getFieldTargetYIn());
//        packet.put("turret.error_ticks", turret.getPositionErrorTicks());
//        packet.put("turret.velocity_tps", turret.getFilteredMotorVelocityTicksPerSecond());
//        packet.put("turret.power", turret.getAppliedPower());
//        packet.put("turret.tx_deg", turret.getFilteredTxDeg());
//        packet.put("turret.aim_ready", turret.isAimReady() ? 1.0 : 0.0);
//        packet.put("turret.visual_correction_age_ms", turret.getVisualCorrectionAgeMs());
//        packet.put("turret.target_visible", turret.hasTarget() ? 1.0 : 0.0);
//        packet.put("turret.landmark_active",
//                turret.isLandmarkTrackingActive() ? 1.0 : 0.0);
//        packet.put("turret.landmark_links", turret.getLandmarkLinkCount());
//        packet.put("turret.landmark_source_cluster",
//                turret.getLandmarkSourceClusterFirstId());
//        packet.put("turret.target_rate_deg_s",
//                turret.getTargetBearingRateDegPerSec());
//        packet.put("turret.prediction_lead_deg", turret.getPredictionLeadDeg());
//        packet.put("turret.field_memory_valid", turret.hasFieldTargetMemory() ? 1.0 : 0.0);
//        packet.put("turret.hard_limit_fault", turret.hasHardLimitFault() ? 1.0 : 0.0);
//        packet.put("turret.odometry_pose_valid", turret.isOdometryPoseValid() ? 1.0 : 0.0);
//        packet.put("turret.range_valid", turret.hasDistance() ? 1.0 : 0.0);
//        packet.put("turret.selected_tag_id", turret.getSelectedTagId());
//        packet.put("turret.cluster_first_id", turret.getSelectedClusterFirstId());
//        putIfFinite(packet, "turret.distance_in", turret.getDistanceIn());
//        putIfFinite(packet, "turret.raw_distance_in", turret.getRawDistanceIn());
//        putIfFinite(packet, "turret.fused_distance_in", turret.getFusedDistanceIn());
//        putIfFinite(packet, "turret.shooter_distance_in", turret.getShooterDistanceIn());
//        putIfFinite(packet, "turret.range_disagreement_in", turret.getRangeDisagreementIn());
//        packet.put("turret.distance_shot_freeze",
//                turret.isDistanceFrozenAfterShot() ? 1.0 : 0.0);
//        packet.put("turret.fused_distance_valid", turret.hasFusedDistance() ? 1.0 : 0.0);
//        packet.put("turret.robot_speed_in_s", turret.getRobotSpeedInPerSec());
//        packet.put("turret.geometry_valid", turret.isClusterGeometryValid() ? 1.0 : 0.0);
//        putIfFinite(packet, "battery.volts", turret.getBatteryVolts());
//        packet.put("loop.ms", dtSeconds * 1000.0);
//
//        dashboard.sendTelemetryPacket(packet);
//    }
//
//    private void putIfFinite(TelemetryPacket packet, String key, double value) {
//        if (Double.isFinite(value)) packet.put(key, value);
//    }
//
//    private static double applyDeadband(double value) {
//        return Math.abs(value) < DRIVE_STICK_DEADBAND ? 0.0 : value;
//    }
//
//    private void addControlsTelemetry() {
//        telemetry.addLine();
//        telemetry.addLine("=== GAMEPAD 1 CONTROLS ===");
//        telemetry.addData("Alliance", competitionAlliance());
//        telemetry.addLine("Left Stick: Drive/strafe | Right Stick X: Turn");
//        telemetry.addLine("RT (tap): Toggle intake | RB (hold): Reverse intake");
//        telemetry.addLine("LT (tap): Toggle flywheel | A (hold): Transfer forward | X (hold): Reverse transfer");
//        telemetry.addLine("Y (tap): Toggle auto/manual aiming (starts AUTO)");
//        telemetry.addLine("D-pad L/R (hold): Move turret while in MANUAL");
//        telemetry.addLine("START: set current turret position to 0 (mode unchanged)");
//        telemetry.addLine("Keep a HIVE in camera view; right stick owns chassis turn");
//        telemetry.addLine("A always feeds; Aim Ready is advisory only");
//        telemetry.addLine("LED: off with outtake; blue=manual, red=aligning, yellow=assisted lock, green=target lock");
//    }
//}
