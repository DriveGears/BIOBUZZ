package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.hardware.OdometryConfig;
import org.firstinspires.ftc.teamcode.subsystems.Column;
import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turret.PoseFusionFilter;
import org.firstinspires.ftc.teamcode.subsystems.turret.OdometryShotRange;
import org.firstinspires.ftc.teamcode.subsystems.turret.ShotGate;
import org.firstinspires.ftc.teamcode.subsystems.turret.VisionPoseEstimator;

import java.util.Map;

@Config
@TeleOp(name = "RED Solo Moving Shot Test", group = "Testing")
public class SoloMovingShotTest extends LinearOpMode {
    public static String PROGRAMMER = "Edward";
    public static String TEST_ID = "solo-red-teleop-path-v2";
    public static double SPEED_IN_PER_S = 10.0;
    public static double PATH_DISTANCE_IN = 24.0;
    public static int PATH_CYCLES = 1;
    public static int PATTERN_INDEX = 0;
    public static boolean ODOMETRY_RANGE_ENABLED = false;

    private static final double INTAKE_POWER = 1.0;
    private static final double TRANSFER_POWER = 1.0;
    private static final double MANUAL_TURRET_POWER = 0.60;
    private static final double DRIVE_STICK_DEADBAND = 0.05;
    private static final double TRIGGER_THRESHOLD = 0.5;
    private static final double DASHBOARD_PERIOD_S = 0.10;
    private static final Column TRIAL = Column.num("test_solo_trial", "count", "accepted out-and-back trial number");
    private static final Column STATE = Column.num("test_solo_state", "id", "0 idle, 1 running, 2 pause, 3 done, 4 aborted");
    private static final Column ROUTE = Column.num("test_solo_route", "id", "accepted pattern: 0 forward/back, 1 left/right, 2 diagonal");
    private static final Column LEG = Column.num("test_solo_leg", "count", "zero-based leg; even outward, odd returning");
    private static final Column ACTIVE = Column.bool("test_solo_path_active", "script owns chassis including reversal pause");
    private static final Column FORWARD = Column.num("test_solo_forward_power", "power", "requested forward before normalization");
    private static final Column RIGHT = Column.num("test_solo_right_power", "power", "requested robot right before normalization");
    private static final Column TURN = Column.num("test_solo_turn_power", "power", "requested clockwise turn before normalization");
    private static final Column PROGRESS = Column.num("test_solo_progress_in", "in", "progress along current leg");
    private static final Column CROSS_TRACK = Column.num("test_solo_cross_track_in", "in", "signed distance from current leg");
    private static final Column FEED = Column.num("test_solo_feed_power", "power", "actual transfer command; A forward, X reverse");
    private static final Column INTAKE = Column.num("test_solo_intake_power", "power", "actual intake command under normal controls");
    private static final Column FEED_READY = Column.bool("test_solo_feed_ready", "strict scripted aim and recovered RPM checks pass");
    private static final Column FEED_STARTS = Column.num("test_solo_pulses_started", "count", "forward feed intervals in trial; legacy key, NOT automatic pulses or ball count");
    private static final Column RAW_RPM = Column.num("test_solo_raw_rpm", "rpm", "raw flywheel speed including coast-down while disabled");
    private static final Column RESULT = Column.num("test_solo_result", "id", "operator trial result: 0 unmarked, 1 hit, 2 miss or unclear");
    private static final Column SPEED = Column.num("test_solo_speed_in_s", "in/s", "accepted path speed request");
    private static final Column DISTANCE = Column.num("test_solo_distance_in", "in", "accepted per-axis path offset");
    private static final Column CYCLES = Column.num("test_solo_cycles", "count", "accepted out-and-back cycle count");
    private static final Column FLIGHT = Column.num("test_solo_flight_ms", "ms", "live flight compensation setting");
    private static final Column DT = Column.num("test_solo_dt_ms", "ms", "measured control loop duration");
    private static final Column RANGE_MODE = Column.bool("test_range_enabled", "accepted at START: odometry range controls RPM in this test only");
    private static final Column RANGE_VALID = Column.bool("test_range_valid", "selected-CELL anchor and current odometry pass range guards");
    private static final Column RANGE_USED = Column.bool("test_range_used", "odometry is desired RPM range source; selected range may still be slewing");
    private static final Column RANGE_REASON = Column.num("test_range_reason", "id", "0 confirming, 1 vision, 2 propagated, 3 odometry, 4 clock, 5 jump, 6 expired, 7 range");
    private static final Column RANGE_ESTIMATE = Column.num("test_range_estimate_in", "in", "current range propagated from independent selected-CELL anchor");
    private static final Column RANGE_SELECTED = Column.num("test_range_selected_in", "in", "actual RPM range input, including bounded handoff");
    private static final Column RANGE_BASELINE = Column.num("test_range_baseline_in", "in", "unchanged vision-only filtered RPM range for comparison");
    private static final Column RANGE_AGE = Column.num("test_range_age_ms", "ms", "age of last accepted direct observation at capture time");
    private static final Column RANGE_UNCERTAINTY = Column.num("test_range_uncertainty_in", "in", "conservative drift budget, not measured localization error");
    private static final Column RANGE_RESIDUAL = Column.num("test_range_residual_in", "in", "new direct observation residual against independent anchor");
    private static final Column RANGE_PENDING = Column.num("test_range_pending_frames", "count", "independent distinct-frame confirmation count");
    private static final Column RANGE_RPM = Column.num("test_range_proposed_rpm", "rpm", "estimated-range table interpolation before shooter bucket/hysteresis");
    private static final Column RANGE_FEED = Column.bool("test_range_feed_allowed", "active range valid and source handoff settled, before other shot checks");

    @Override
    public void runOpMode() {
        Hardware.resetInstance();
        Hardware robot = Hardware.getInstance(hardwareMap);
        FlightRecorder recorder = FlightRecorder.start("solo_red");
        shooterSubsystem shooter = null;
        turretSubsystem turret = null;
        try {
            drive(robot, new double[]{0, 0, 0, 0});
            robot.intake.setPower(0);
            robot.transfer.setPower(0);
            robot.outtake.setPower(0);
            robot.turret.setPower(0);
            shooter = new shooterSubsystem(robot);
            turret = new turretSubsystem(robot);
            turret.setAlliance(turretSubsystem.Alliance.RED);
            turret.setAutoAimEnabled(false);
            turret.setRecorder(recorder);
            robot.enableManualBulkReads();
            writeConfig(recorder, shooter, ODOMETRY_RANGE_ENABLED);
            recorder.event("INFO STATE sub=solo phase=INIT odometry=" + robot.getOdometryReport());
            SoloShotPlan plan = new SoloShotPlan();
            ShotGate shotGate = new ShotGate();
            ElapsedTime clock = new ElapsedTime();
            ElapsedTime loopTimer = new ElapsedTime();
            ElapsedTime dashboardTimer = new ElapsedTime();
            FtcDashboard dashboard = FtcDashboard.getInstance();
            telemetry.setMsTransmissionInterval(100);
            while (!isStarted() && !isStopRequested()) {
                robot.beginLoop();
                double dt = loopTimer.seconds();
                loopTimer.reset();
                turret.update(dt, false, 0);
                addControls();
                telemetry.addData("Place BEFORE INIT", "(%.1f, %.1f), heading %.1f deg; stay still",
                        OdometryConfig.START_X_IN, OdometryConfig.START_Y_IN, OdometryConfig.START_HEADING_DEG);
                telemetry.addData("Limelight", turret.getVisionPipelineStatus());
                telemetry.addData("Log", recorder.getStatus());
                telemetry.addData("Range at START", ODOMETRY_RANGE_ENABLED ? "ACTIVE RPM trial" : "SHADOW only (normal RPM)");
                telemetry.update();
                idle();
            }
            if (isStopRequested()) return;

            boolean rangeActive = ODOMETRY_RANGE_ENABLED;
            turret.setOdometryRangeEnabled(rangeActive);
            OdometryShotRange range = turret.getShotRangeTrial();
            boolean lastRangeValid = false;
            writeConfig(recorder, shooter, rangeActive);
            recorder.event("INFO STATE sub=shot_range enabled=" + rangeActive + " latched_at=START");

            boolean intakeOn = false, shooterOn = false, autoAim = true;
            boolean lastRT = gamepad1.right_trigger > TRIGGER_THRESHOLD;
            boolean lastLT = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            boolean lastLB = gamepad1.left_bumper, lastBack = gamepad1.back;
            boolean lastY = gamepad1.y, lastStart = gamepad1.start;
            boolean lastUp = gamepad1.dpad_up, lastDown = gamepad1.dpad_down;
            boolean wasFeeding = false;
            int outcome = 0, feedStarts = 0;
            double acceptedSpeed = SPEED_IN_PER_S, acceptedDistance = PATH_DISTANCE_IN;
            int acceptedCycles = PATH_CYCLES;
            loopTimer.reset();
            recorder.event("INFO STATE sub=solo phase=START controls=normal-teleop-path-v2 alliance=RED");
            while (opModeIsActive()) {
                robot.beginLoop();
                double dt = loopTimer.seconds();
                loopTimer.reset();
                boolean loopHealthy = Double.isFinite(dt) && dt > 0 && dt <= SoloShotPlan.MAX_LOOP_SECONDS;
                boolean currentRT = gamepad1.right_trigger > TRIGGER_THRESHOLD;
                boolean currentLT = gamepad1.left_trigger > TRIGGER_THRESHOLD;
                if (currentRT && !lastRT) intakeOn = !intakeOn;
                if (currentLT && !lastLT) shooterOn = !shooterOn;
                if (gamepad1.y && !lastY) autoAim = !autoAim;
                double forward = -deadband(gamepad1.left_stick_y);
                double right = deadband(gamepad1.left_stick_x);
                double turn = deadband(gamepad1.right_stick_x);
                boolean sticksMoved = forward != 0 || right != 0 || turn != 0
                        || Math.abs(gamepad1.right_stick_y) >= DRIVE_STICK_DEADBAND;
                boolean pathWasActive = plan.isActive();
                if (gamepad1.back && !lastBack && !pathWasActive) {
                    PATTERN_INDEX = Math.floorMod(PATTERN_INDEX + 1, SoloShotPlan.Pattern.values().length);
                }
                if (gamepad1.start && !lastStart) {
                    boolean stationary = turret.isOdometryRateValid() && turret.isOdometryPoseValid()
                            && turret.getRobotSpeedInPerSec() <= SoloShotPlan.STOPPED_SPEED_IN_PER_S
                            && Math.abs(turret.getRobotHeadingRateDegPerSec()) <= SoloShotPlan.STOPPED_HEADING_RATE_DEG_PER_S;
                    if (!pathWasActive && stationary && !sticksMoved) {
                        turret.zeroAtCurrentPosition();
                        recorder.event("INFO TARGET sub=turret_zero raw=" + robot.getTurretRawEncoderTicks()
                                + " zero=" + robot.getTurretEncoderZeroTicks());
                    } else recorder.event("WARN TARGET sub=turret_zero result=blocked_during_motion");
                }
                double manualTurret = ((gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0)) * MANUAL_TURRET_POWER;
                turret.update(dt, autoAim && loopHealthy, loopHealthy ? manualTurret : 0);
                double baselineRangeIn = turret.hasDistance() ? turret.getDistanceIn() : Double.NaN;
                if (range.isValid() != lastRangeValid) {
                    recorder.event("INFO STATE sub=shot_range valid=" + range.isValid() + " reason=" + range.getReason());
                    lastRangeValid = range.isValid();
                }
                if (Double.isFinite(turret.getShooterDistanceIn())) shooter.setTargetForDistance(turret.getShooterDistanceIn());
                else shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
                shooter.setShooterEnabled(shooterOn && loopHealthy);
                shooter.update(dt);
                SoloShotPlan.Input input = sample(robot, turret, shooter, recorder, clock.seconds(), dt);
                input.rangeIn = range.getSelectedIn();
                input.rangeFeedBlocked = !turret.isShotRangeFeedAllowed();
                input.requestStart = gamepad1.left_bumper && !lastLB;
                input.cancel = sticksMoved;
                input.pattern = PATTERN_INDEX >= 0 && PATTERN_INDEX < SoloShotPlan.Pattern.values().length
                        ? SoloShotPlan.Pattern.values()[PATTERN_INDEX] : null;
                input.speedInPerS = SPEED_IN_PER_S;
                input.distanceIn = PATH_DISTANCE_IN;
                input.cycles = PATH_CYCLES;
                SoloShotPlan.State previousState = plan.getState();
                int previousTrial = plan.getTrial();
                int previousLeg = plan.getLeg();
                SoloShotPlan.Command command = plan.update(input);
                if (plan.getTrial() != previousTrial) {
                    outcome = feedStarts = 0;
                    wasFeeding = false;
                    acceptedSpeed = SPEED_IN_PER_S;
                    acceptedDistance = PATH_DISTANCE_IN;
                    acceptedCycles = PATH_CYCLES;
                    writeConfig(recorder, shooter, rangeActive);
                    recorder.event("INFO CMD_START cmd=solo_path trial=" + plan.getTrial()
                            + " pattern=" + plan.getPattern() + " origin_x=" + input.xIn + " origin_y=" + input.yIn
                            + " heading_rad=" + input.headingRad + " far_x=" + plan.getFarXIn() + " far_y=" + plan.getFarYIn()
                            + " settings=" + configuration(shooter, rangeActive));
                }
                if (plan.getState() != previousState || plan.getLeg() != previousLeg) {
                    recorder.event((plan.getState() == SoloShotPlan.State.ABORTED ? "FAULT" : "INFO")
                            + " STATE sub=solo trial=" + plan.getTrial() + " from=" + previousState
                            + " to=" + plan.getState() + " leg=" + plan.getLeg() + " reason=" + plan.getReason());
                    if (!plan.isActive()) recorder.event("INFO CMD_END cmd=solo_path trial=" + plan.getTrial());
                }
                boolean onAim = shotGate.update(autoAim, gamepad1.b && !plan.isFeedGuarded(),
                        turret.getPositionErrorTicks(), turret.getFilteredMotorVelocityTicksPerSecond(),
                        turret.getTargetVelocityTicksPerSecond());
                boolean feeding = plan.updateFeed(input, gamepad1.a, onAim);
                double transferCommand = feeding ? TRANSFER_POWER : gamepad1.x && !gamepad1.a ? -TRANSFER_POWER : 0;
                double intakeCommand = gamepad1.right_bumper ? -INTAKE_POWER : intakeOn ? INTAKE_POWER : 0;
                if (!loopHealthy) transferCommand = intakeCommand = 0;
                if (transferCommand > 0 && !wasFeeding) {
                    feedStarts++;
                    recorder.event("INFO CMD_START cmd=manual_feed trial=" + plan.getTrial() + " interval=" + feedStarts);
                } else if (wasFeeding && transferCommand <= 0) {
                    recorder.event("INFO CMD_END cmd=manual_feed trial=" + plan.getTrial() + " reason=" + plan.getFeedReason());
                }
                wasFeeding = transferCommand > 0;
                robot.transfer.setPower(transferCommand);
                robot.intake.setPower(intakeCommand);
                boolean scriptOwnedLoop = pathWasActive || plan.isActive() || plan.getTrial() != previousTrial;
                if (plan.isActive()) {
                    drive(robot, command.wheelPowers());
                    forward = command.forward;
                    right = command.right;
                    turn = command.turn;
                } else if (loopHealthy && (!scriptOwnedLoop || sticksMoved)) {
                    drive(robot, manualDrive(forward, right, turn));
                } else {
                    forward = right = turn = 0;
                    drive(robot, new double[]{0, 0, 0, 0});
                }
                if (!plan.isActive() && plan.getTrial() > 0
                        && ((gamepad1.dpad_up && !lastUp) || (gamepad1.dpad_down && !lastDown))) {
                    outcome = gamepad1.dpad_up ? 1 : 2;
                    recorder.event("INFO TARGET sub=shot_result trial=" + plan.getTrial() + " result=" + outcome);
                }
                lastRT = currentRT;
                lastLT = currentLT;
                lastLB = gamepad1.left_bumper;
                lastBack = gamepad1.back;
                lastY = gamepad1.y;
                lastStart = gamepad1.start;
                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;

                turret.logTo(recorder);
                shooter.logTo(recorder);
                TRIAL.put(recorder, plan.getTrial());
                STATE.put(recorder, plan.getState().ordinal());
                ROUTE.put(recorder, plan.getPattern().ordinal());
                LEG.put(recorder, plan.getLeg());
                ACTIVE.put(recorder, plan.isActive());
                PROGRESS.put(recorder, plan.getProgressIn());
                CROSS_TRACK.put(recorder, plan.getCrossTrackIn());
                FORWARD.put(recorder, forward);
                RIGHT.put(recorder, right);
                TURN.put(recorder, turn);
                FEED.put(recorder, transferCommand);
                INTAKE.put(recorder, intakeCommand);
                FEED_READY.put(recorder, SoloShotPlan.shotBlock(input, true) == null);
                FEED_STARTS.put(recorder, feedStarts);
                RAW_RPM.put(recorder, input.actualRpm);
                RESULT.put(recorder, outcome);
                SPEED.put(recorder, acceptedSpeed);
                DISTANCE.put(recorder, acceptedDistance);
                CYCLES.put(recorder, acceptedCycles);
                FLIGHT.put(recorder, turretSubsystem.SHOT_FLIGHT_TIME_MS);
                DT.put(recorder, dt * 1000);
                RANGE_MODE.put(recorder, rangeActive);
                RANGE_VALID.put(recorder, range.isValid());
                RANGE_USED.put(recorder, range.isUsingOdometry());
                RANGE_REASON.put(recorder, range.getReason().ordinal());
                RANGE_ESTIMATE.put(recorder, range.getRangeIn());
                RANGE_SELECTED.put(recorder, range.getSelectedIn());
                RANGE_BASELINE.put(recorder, baselineRangeIn);
                RANGE_AGE.put(recorder, range.getAgeMs());
                RANGE_UNCERTAINTY.put(recorder, range.getUncertaintyIn());
                RANGE_RESIDUAL.put(recorder, range.getResidualIn());
                RANGE_PENDING.put(recorder, range.getPendingFrames());
                RANGE_RPM.put(recorder, range.isValid() ? shooter.rpmForDistance(range.getRangeIn()) : Double.NaN);
                RANGE_FEED.put(recorder, range.isFeedAllowed());
                recorder.endRow();

                telemetry.addData("Drive / selected path", "%s / %s", plan.isActive() ? "SCRIPTED" : "MANUAL",
                        input.pattern == null ? "INVALID INDEX" : input.pattern);
                telemetry.addData("Path / trial / leg", "%s / %d / %d", plan.getState(), plan.getTrial(), plan.getLeg() + 1);
                telemetry.addData("Path status", plan.getReason());
                telemetry.addData("Aim", "%s / %s", autoAim ? "AUTO" : "MANUAL", turret.getTrackingState());
                telemetry.addData("RPM / flywheel", "%.0f / %.0f / %s", input.actualRpm, input.targetRpm, shooterOn ? "ON" : "OFF");
                telemetry.addData("Range mode / status", "%s / %s", rangeActive ? "ACTIVE" : "SHADOW", range.getReason());
                telemetry.addData("Range vision / odo / used", "%.1f / %.1f / %.1f in",
                        baselineRangeIn, range.getRangeIn(), range.getSelectedIn());
                telemetry.addData("Range age / drift budget", "%.0f ms / %.1f in", range.getAgeMs(), range.getUncertaintyIn());
                telemetry.addData("Intake", intakeOn ? "ON (RT turns off)" : "OFF");
                telemetry.addData("Feed", gamepad1.a ? plan.getFeedReason() : gamepad1.x ? "REVERSE" : "OFF");
                telemetry.addData("Pose", "%.1f, %.1f, %.1f deg", input.xIn, input.yIn, Math.toDegrees(input.headingRad));
                telemetry.addData("Log", recorder.getStatus());
                addControls();
                telemetry.update();
                if (dashboardTimer.seconds() >= DASHBOARD_PERIOD_S) {
                    dashboardTimer.reset();
                    publish(dashboard, recorder, turret, shooter, input, transferCommand, plan, feedStarts, range, rangeActive);
                }
                idle();
            }
        } catch (RuntimeException | Error failure) {
            recorder.exception("SoloMovingShotTest", failure);
            throw failure;
        } finally {
            stopSafely(recorder, "lf", () -> robot.lf.setPower(0));
            stopSafely(recorder, "lb", () -> robot.lb.setPower(0));
            stopSafely(recorder, "rf", () -> robot.rf.setPower(0));
            stopSafely(recorder, "rb", () -> robot.rb.setPower(0));
            stopSafely(recorder, "intake", () -> robot.intake.setPower(0));
            stopSafely(recorder, "transfer", () -> robot.transfer.setPower(0));
            if (shooter != null) stopSafely(recorder, "shooter", shooter::stop);
            if (turret != null) stopSafely(recorder, "turret", turret::stop);
            stopSafely(recorder, "outtake_motor", () -> robot.outtake.setPower(0));
            stopSafely(recorder, "turret_motor", () -> robot.turret.setPower(0));
            recorder.event("INFO STATE sub=solo phase=STOP");
            recorder.close();
        }
    }

    private static SoloShotPlan.Input sample(Hardware robot, turretSubsystem turret, shooterSubsystem shooter,
                                             FlightRecorder recorder, double nowS, double dtS) {
        SoloShotPlan.Input input = new SoloShotPlan.Input();
        double[] pose = turret.getRawOdometryPose();
        input.nowS = nowS;
        input.dtS = dtS;
        input.xIn = pose[0];
        input.yIn = pose[1];
        input.headingRad = pose[2];
        input.forwardVelocity = turret.getRobotForwardVelocityInPerSec();
        input.leftVelocity = turret.getRobotLeftVelocityInPerSec();
        input.headingRate = turret.getRobotHeadingRateDegPerSec();
        input.poseValid = turret.isOdometryPoseValid();
        input.rateValid = turret.isOdometryRateValid();
        input.deviceReady = robot.odo != null && robot.odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        input.odometryAgeMs = turret.getOdometryAgeMs();
        input.batteryV = turret.getBatteryVolts();
        input.recorderOk = recorder.isOk();
        input.configOk = !turretSubsystem.VISION_POSE_FUSION_ENABLED && !turret.isPoseFusionApplied()
                && turretSubsystem.ODOMETRY_FUSION_ENABLED && turretSubsystem.VELOCITY_PREDICTION_ENABLED
                && turretSubsystem.ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED
                && Double.isFinite(turretSubsystem.SHOT_FLIGHT_TIME_MS) && turretSubsystem.SHOT_FLIGHT_TIME_MS > 0;
        input.actualRpm = robot.outtake.getVelocity() * 60 / shooterSubsystem.MOTOR_TICKS_PER_REVOLUTION
                / shooterSubsystem.MOTOR_REVS_PER_OUTTAKE_REV;
        input.targetRpm = shooter.getTargetRpm();
        input.rpmReady = shooter.isEnabled() && shooter.isAtSpeed();
        input.shooterEnabled = shooter.isEnabled();
        input.autoAimEnabled = turret.isAutoAimEnabled();
        input.aimErrorTicks = turret.getPositionErrorTicks();
        input.aimRateErrorTps = turret.getFilteredMotorVelocityTicksPerSecond() - turret.getTargetVelocityTicksPerSecond();
        input.hardFault = turret.hasHardLimitFault();
        input.clamped = turret.isTargetClamped();
        input.targetVisible = turret.hasTarget() && turret.getTrackingState() == turretSubsystem.TrackingState.VISION;
        input.geometryValid = turret.isClusterGeometryValid();
        input.clusterId = turret.getSelectedClusterFirstId();
        input.targetAgeMs = turret.getTargetAgeMs();
        input.rangeIn = turret.hasDistance() ? turret.getShooterDistanceIn() : Double.NaN;
        return input;
    }

    private static Map<String, String> configuration(shooterSubsystem shooter, boolean rangeActive) {
        Map<String, String> config = turretSubsystem.configSnapshot();
        config.putAll(shooter.configSnapshot());
        config.putAll(SoloShotPlan.configSnapshot());
        config.putAll(OdometryShotRange.configSnapshot());
        config.put("range.enabled", String.valueOf(rangeActive));
        config.put("range.mode_latched_at", "START");
        config.put("opmode", "SoloMovingShotTest");
        config.put("test_id", TEST_ID);
        config.put("programmer", PROGRAMMER);
        config.put("solo.alliance", "RED");
        config.put("solo.speed_in_per_s", String.valueOf(SPEED_IN_PER_S));
        config.put("solo.pattern_index", String.valueOf(PATTERN_INDEX));
        config.put("solo.distance_in", String.valueOf(PATH_DISTANCE_IN));
        config.put("solo.cycles", String.valueOf(PATH_CYCLES));
        config.put("solo.controls", "normal-teleop-path-v2");
        config.put("solo.manual_turret_power", String.valueOf(MANUAL_TURRET_POWER));
        config.put("solo.intake_power", String.valueOf(INTAKE_POWER));
        config.put("solo.transfer_power", String.valueOf(TRANSFER_POWER));
        config.put("solo.dashboard_period_s", String.valueOf(DASHBOARD_PERIOD_S));
        config.put("solo.drive_stick_deadband", String.valueOf(DRIVE_STICK_DEADBAND));
        config.put("solo.trigger_threshold", String.valueOf(TRIGGER_THRESHOLD));
        return config;
    }

    private static void writeConfig(FlightRecorder recorder, shooterSubsystem shooter, boolean rangeActive) {
        recorder.writeConfig(configuration(shooter, rangeActive));
    }

    private static void drive(Hardware robot, double[] powers) {
        robot.lf.setPower(powers[0]);
        robot.lb.setPower(powers[1]);
        robot.rf.setPower(powers[2]);
        robot.rb.setPower(powers[3]);
    }

    private static void stopSafely(FlightRecorder recorder, String name, Runnable stop) {
        try {
            stop.run();
        } catch (RuntimeException failure) {
            recorder.exception("solo_stop_" + name, failure);
        }
    }

    private static double deadband(double value) {
        return Math.abs(value) < DRIVE_STICK_DEADBAND ? 0 : value;
    }

    private static double[] manualDrive(double forward, double right, double turn) {
        double denominator = Math.max(Math.abs(forward) + Math.abs(right) + Math.abs(turn), 1);
        return new double[]{(forward + right + turn) / denominator, (forward - right + turn) / denominator,
                (forward - right - turn) / denominator, (forward + right - turn) / denominator};
    }

    private void addControls() {
        telemetry.addLine("NORMAL RED CONTROLS: sticks drive | RT intake toggle | LT flywheel toggle");
        telemetry.addLine("A hold feeds | X reverses transfer | RB reverses intake");
        telemetry.addLine("Y auto/manual turret | D-pad L/R manual turret | START physical forward zero");
        telemetry.addLine("NEW: LB tap starts/cancels ONE out-and-back | BACK cycles pattern while idle");
        telemetry.addLine("Move sticks to take over. A still owns shooting; LB alone never fires.");
        telemetry.addLine("UP hit / DOWN miss labels last path. Clear BOTH legs; test empty first.");
        telemetry.addLine("Stop path, intake AND flywheel before approaching to load. Hands clear.");
    }

    private static void publish(FtcDashboard dashboard, FlightRecorder recorder, turretSubsystem turret,
                                shooterSubsystem shooter, SoloShotPlan.Input input,
                                double transferCommand, SoloShotPlan plan, int feedStarts,
                                OdometryShotRange range, boolean rangeActive) {
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("viewer.log_t_ms", recorder.nowMs());
        packet.put("pose.odo_x", input.xIn);
        packet.put("pose.odo_y", input.yIn);
        packet.put("pose.odo_h_deg", Math.toDegrees(input.headingRad));
        PoseFusionFilter filter = turret.getPoseFilter();
        if (filter.isSeeded()) {
            packet.put("pose.fused_x", filter.fusedX(input.xIn));
            packet.put("pose.fused_y", filter.fusedY(input.yIn));
            packet.put("pose.fused_sigma", filter.getSigmaIn());
        }
        VisionPoseEstimator.Result vision = turret.getVisionPose();
        if (vision.valid) {
            packet.put("pose.vision_x", vision.xIn);
            packet.put("pose.vision_y", vision.yIn);
            packet.put("vision_pose.err_in", vision.errorIn);
            packet.put("vision_pose.tags", vision.tagsUsed);
            packet.put("viewer.vision_spread_in", vision.spreadIn);
        }
        packet.put("viewer.auto_aim", turret.isAutoAimEnabled() ? 1 : 0);
        packet.put("viewer.aim_source", turret.getTrackingState().ordinal());
        packet.put("viewer.aim_x_in", turret.getOdometryPose()[0]);
        packet.put("viewer.aim_y_in", turret.getOdometryPose()[1]);
        packet.put("viewer.fusion_applied", turret.isPoseFusionApplied() ? 1 : 0);
        packet.put("viewer.shooter_enabled", shooter.isEnabled() ? 1 : 0);
        packet.put("viewer.ticks_per_degree", turretSubsystem.TICKS_PER_DEGREE);
        packet.put("viewer.aim_direction_sign", turretSubsystem.AIM_DIRECTION_SIGN);
        packet.put("viewer.pivot_forward_in", OdometryConfig.TURRET_PIVOT_FORWARD_IN);
        packet.put("viewer.pivot_left_in", OdometryConfig.TURRET_PIVOT_LEFT_IN);
        packet.put("viewer.velocity_frame_rotated", turretSubsystem.ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED ? 1 : 0);
        packet.put("viewer.odometry_rate_valid", input.rateValid ? 1 : 0);
        packet.put("viewer.heading_rate_deg_s", input.headingRate);
        int mask = 0;
        for (String token : turret.getVisibleTagIds().split(",\\s*")) {
            if (token.matches("3[0-9]|4[0-5]")) mask |= 1 << (Integer.parseInt(token) - 30);
        }
        packet.put("viewer.visible_tag_mask", mask);
        packet.put("viewer.selected_tag_mask", input.clusterId >= 30 && input.clusterId <= 42
                ? mask & (15 << (input.clusterId - 30)) : 0);
        packet.put("turret.current_ticks", turret.getCurrentTicks());
        packet.put("turret.target_ticks", turret.getTargetTicks());
        packet.put("turret.requested_target_ticks", turret.getRequestedTargetTicks());
        packet.put("turret.error_ticks", input.aimErrorTicks);
        packet.put("turret.velocity_tps", turret.getFilteredMotorVelocityTicksPerSecond());
        packet.put("turret.power", turret.getAppliedPower());
        packet.put("turret.target_rate_deg_s", turret.getTargetBearingRateDegPerSec());
        packet.put("turret.target_clamped", input.clamped ? 1 : 0);
        packet.put("turret.hard_limit_fault", input.hardFault ? 1 : 0);
        packet.put("turret.target_visible", input.targetVisible ? 1 : 0);
        packet.put("turret.cluster_first_id", input.clusterId);
        packet.put("turret.selected_tag_id", turret.getSelectedTagId());
        packet.put("turret.landmark_active", turret.isLandmarkTrackingActive() ? 1 : 0);
        packet.put("turret.landmark_source_cluster", turret.getLandmarkSourceClusterFirstId());
        packet.put("turret.field_memory_valid", turret.hasFieldTargetMemory() ? 1 : 0);
        packet.put("turret.field_target_x_in", turret.getFieldTargetXIn());
        packet.put("turret.field_target_y_in", turret.getFieldTargetYIn());
        packet.put("turret.prediction_lead_deg", turret.getPredictionLeadDeg());
        packet.put("turret.robot_speed_in_s", Math.hypot(input.forwardVelocity, input.leftVelocity));
        packet.put("turret.shooter_distance_in", turret.getDistanceIn());
        packet.put("turret.raw_distance_in", turret.getRawDistanceIn());
        packet.put("turret.fused_distance_in", turret.getFusedDistanceIn());
        packet.put("turret.distance_shot_freeze", turret.isDistanceFrozenAfterShot() ? 1 : 0);
        packet.put("range.enabled", rangeActive ? 1 : 0);
        packet.put("range.valid", range.isValid() ? 1 : 0);
        packet.put("range.estimate_in", range.getRangeIn());
        packet.put("range.selected_in", range.getSelectedIn());
        packet.put("range.age_ms", range.getAgeMs());
        packet.put("range.feed_allowed", range.isFeedAllowed() ? 1 : 0);
        packet.put("range.reason_code", range.getReason().ordinal());
        packet.put("range.reason", range.getReason().toString());
        packet.put("shooter.target_rpm", input.targetRpm);
        packet.put("shooter.actual_rpm", input.actualRpm);
        packet.put("shooter.ready", input.rpmReady ? 1 : 0);
        packet.put("shooter.power", shooter.getAppliedPower());
        packet.put("transfer.command", transferCommand);
        packet.put("transfer.shot_ready", SoloShotPlan.shotBlock(input, true) == null ? 1 : 0);
        packet.put("solo.trial", plan.getTrial());
        packet.put("solo.route_code", plan.getPattern().ordinal());
        packet.put("solo.state_code", plan.getState().ordinal());
        packet.put("solo.pulses_started", feedStarts);
        packet.put("solo.state", plan.getState().toString());
        packet.put("solo.reason", plan.getReason());
        dashboard.sendTelemetryPacket(packet);
    }
}
