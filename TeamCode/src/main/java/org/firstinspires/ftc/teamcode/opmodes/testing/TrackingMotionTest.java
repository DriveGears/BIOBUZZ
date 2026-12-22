package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.Column;
import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

import java.util.Locale;
import java.util.Map;

/**
 * Turret tracking while the robot moves (step 1 towards shoot-on-the-move). Drives a fixed
 * pattern by itself with auto-aim on and the flywheel OFF: strafe left/right past the hive,
 * rotate left/right, first slow then about half match speed (MotionTestPlan.standardPlan()).
 * Every run is identical, so runs can be compared directly. ~60 s, then stops by itself.
 * The ball-flight lead (SHOT_FLIGHT_TIME_MS) is off during the run and restored after.
 *
 * Needs ~1.5 m clear on both sides. STOP on the Driver Station always stops it; it also stops
 * itself if it goes past its distance/angle limits or odometry fails (MotionTestPlan).
 *
 * FLOWER2 mode (Y during INIT): long still holds + small strafes, no turns
 * (MotionTestPlan.flower2Plan()), for the turret oscillation at the 2 Tips auto's flower2 pose
 * (turret near +300 ticks). Point the camera at the hive with D-pad left/right during INIT.
 * D-pad up/down adds AUTO_LOOP_EXTRA_MS per loop to copy the auto's slower loop (~36 ms vs
 * ~15 ms here), so fast and slow runs can be compared. POSITION_KP / VELOCITY_KD can be changed
 * live on FTC Dashboard during the holds; the DS shows the hold error swing.
 */
@TeleOp(name = "Turret Tracking Motion Test", group = "Testing")
public class TrackingMotionTest extends LinearOpMode {
    static final Column STEP = Column.num("test_step", "", "index into MotionTestPlan.standardPlan()");
    static final Column LEG = Column.num("test_leg", "", "leg within the step (0 = out, last = back to start)");
    static final Column CMD_STRAFE = Column.num("test_cmd_strafe_power", "power", "scripted strafe command");
    static final Column CMD_TURN = Column.num("test_cmd_turn_power", "power", "scripted turn command");
    static final Column DISP_IN = Column.num("test_disp_in", "in", "sideways distance from the step start");
    static final Column TURN_DEG = Column.num("test_turn_deg", "deg", "heading change since the step start");
    static final Column HOLD_SWING = Column.num("test_hold_err_swing_ticks", "ticks",
            "max-min of (turret - target) over the last second of a still hold; ~0 = settled");

    /** Extra wait per loop in slow-loop mode, to match the 2 Tips auto (~36 ms vs ~15 ms). */
    static final long AUTO_LOOP_EXTRA_MS = 20;
    /** Manual turret power for pointing the camera during INIT in FLOWER2 mode. */
    static final double INIT_MANUAL_TURRET_POWER = 0.25;

    @Override
    public void runOpMode() {
        Hardware.resetInstance();
        turretSubsystem.ODOMETRY_FUSION_ENABLED = true;
        Hardware robot = Hardware.getInstance(hardwareMap);
        turretSubsystem turret = new turretSubsystem(robot);
        robot.intake.setPower(0);
        robot.transfer.setPower(0);
        robot.outtake.setPower(0);

        FlightRecorder rec = FlightRecorder.start("trackmotion");
        turret.setRecorder(rec);
        rec.event("--- ODOMETRY INIT ---\n" + robot.getOdometryReport());
        robot.enableManualBulkReads();
        telemetry.setMsTransmissionInterval(100);

        turretSubsystem.Alliance alliance = turretSubsystem.Alliance.BLUE;
        boolean flower2Mode = false;
        boolean slowLoop = false;
        boolean lastY = false;
        ElapsedTime initTimer = new ElapsedTime();
        while (!isStarted() && !isStopRequested()) {
            robot.beginLoop();
            turret.refreshVisionPipeline();
            if (gamepad1.x) alliance = turretSubsystem.Alliance.RED;
            if (gamepad1.b) alliance = turretSubsystem.Alliance.BLUE;
            if (gamepad1.y && !lastY) flower2Mode = !flower2Mode;
            lastY = gamepad1.y;
            if (gamepad1.dpad_up) slowLoop = true;
            if (gamepad1.dpad_down) slowLoop = false;
            turret.setAlliance(alliance);
            if (flower2Mode) {
                // Let the programmer point the camera at the hive before START.
                double manual = gamepad1.dpad_right ? INIT_MANUAL_TURRET_POWER
                        : gamepad1.dpad_left ? -INIT_MANUAL_TURRET_POWER : 0.0;
                turret.update(initTimer.seconds(), false, manual);
                initTimer.reset();
            }
            telemetry.addLine("TURRET TRACKING MOTION TEST: the robot DRIVES BY ITSELF");
            telemetry.addLine("Flywheel stays OFF. Press STOP at any time.");
            telemetry.addData("Mode (Y)", flower2Mode
                    ? "FLOWER2: holds + 12 in strafes, no turns (~35 s)"
                    : "STANDARD: strafes + 60 deg turns (~60 s)");
            if (flower2Mode) {
                telemetry.addLine("Hive BEHIND the robot so the turret aims ~+280..+310.");
                telemetry.addLine("D-pad left/right: turn the turret until the Limelight sees the hive.");
            } else {
                telemetry.addLine("Clear ~1.5 m on both sides. Face the hive, 4-5 ft away.");
            }
            telemetry.addData("Loop (D-pad up = slow like auto, down = normal)",
                    slowLoop ? "SLOW (+" + AUTO_LOOP_EXTRA_MS + " ms)" : "NORMAL");
            telemetry.addData("Alliance (X = RED, B = BLUE)", alliance);
            telemetry.addData("Turret ticks", robot.turret.getCurrentPosition());
            telemetry.addData("Limelight", turret.getVisionPipelineStatus());
            telemetry.update();
            idle();
        }
        if (flower2Mode) turret.update(0.02, false, 0.0);

        MotionTestPlan plan = new MotionTestPlan(
                flower2Mode ? MotionTestPlan.flower2Plan() : MotionTestPlan.standardPlan());
        Map<String, String> cfg = turretSubsystem.configSnapshot();
        cfg.put("opmode", "TrackingMotionTest");
        cfg.put("tune_version", turretSubsystem.TUNE_VERSION);
        cfg.put("test_id", flower2Mode ? "tracking-motion-flower2" : "tracking-motion-standard");
        cfg.put("test.loop_extra_ms", Long.toString(slowLoop ? AUTO_LOOP_EXTRA_MS : 0));
        int i = 0;
        for (MotionTestPlan.Step s : plan.getSteps()) {
            cfg.put("test.step" + (i++), String.format(Locale.US, "%s power=%.2f amp=%.0f cycles=%d hold=%.1f",
                    s.kind, s.power, s.amplitude, s.cycles, s.holdSeconds));
        }
        rec.writeConfig(cfg);
        if (isStopRequested()) {
            stopAll(robot, turret, rec);
            return;
        }
        rec.event("OPMODE_START tune=" + turretSubsystem.TUNE_VERSION + " alliance=" + alliance);

        ElapsedTime clock = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();
        double[] origin = null;
        int lastStep = -2;
        // This test measures TRACKING only: the ball-flight lead would make the turret
        // deliberately aim up to ~17 deg off the hive while strafing (20261219_091847).
        // Off for the run, restored afterwards (it is a static Dashboard setting).
        double savedFlightTimeMs = turretSubsystem.SHOT_FLIGHT_TIME_MS;
        turretSubsystem.SHOT_FLIGHT_TIME_MS = 0;
        rec.event("TEST_FLIGHT_LEAD_OFF was=" + savedFlightTimeMs);
        long extraLoopMs = slowLoop ? AUTO_LOOP_EXTRA_MS : 0;
        // Hold-error swing: turret-minus-target over the last second, still holds only.
        final int swingWindow = 200;
        double[] swingErr = new double[swingWindow];
        double[] swingT = new double[swingWindow];
        int swingCount = 0, swingHead = 0;
        double holdSwing = Double.NaN;
        try {
            while (opModeIsActive()) {
                robot.beginLoop();
                double dt = loopTimer.seconds();
                loopTimer.reset();

                // Turret first, so this loop's odometry pose is fresh.
                turret.update(dt, true, 0.0);
                double[] pose = turret.getRawOdometryPose();
                boolean poseValid = turret.isOdometryPoseValid() && Double.isFinite(pose[0]);
                if (origin == null && poseValid) origin = pose.clone();

                double dispIn = 0, turnDeg = 0;
                if (origin != null && poseValid) {
                    double dx = pose[0] - origin[0], dy = pose[1] - origin[1];
                    // Sideways axis of the robot at the step start (robot left).
                    dispIn = -Math.sin(origin[2]) * dx + Math.cos(origin[2]) * dy;
                    turnDeg = Math.toDegrees(wrapRad(pose[2] - origin[2]));
                }
                double disp = plan.currentKind() == MotionTestPlan.Kind.TURN ? turnDeg : dispIn;
                MotionTestPlan.Command cmd = plan.update(clock.seconds(), disp, poseValid);

                if (cmd.stepIndex != lastStep) {
                    if (poseValid) origin = pose.clone();
                    if (cmd.stepIndex >= 0 && !cmd.done) {
                        MotionTestPlan.Step s = plan.getSteps().get(cmd.stepIndex);
                        rec.event(String.format(Locale.US, "TEST_STEP %d %s power=%.2f amp=%.0f",
                                cmd.stepIndex, s.name, s.power, s.amplitude));
                    }
                    lastStep = cmd.stepIndex;
                }
                drive(robot, cmd.strafe, cmd.turn);

                boolean holding = cmd.stepIndex >= 0 && !cmd.done
                        && plan.getSteps().get(cmd.stepIndex).kind == MotionTestPlan.Kind.HOLD;
                double nowS = clock.seconds();
                if (holding) {
                    swingErr[swingHead] = turret.getCurrentTicks() - turret.getTargetTicks();
                    swingT[swingHead] = nowS;
                    swingHead = (swingHead + 1) % swingWindow;
                    swingCount = Math.min(swingCount + 1, swingWindow);
                    double lo = Double.POSITIVE_INFINITY, hi = Double.NEGATIVE_INFINITY;
                    for (int k = 0; k < swingCount; k++) {
                        if (nowS - swingT[k] > 1.0) continue;
                        lo = Math.min(lo, swingErr[k]);
                        hi = Math.max(hi, swingErr[k]);
                    }
                    holdSwing = hi >= lo ? hi - lo : Double.NaN;
                } else {
                    swingCount = 0;
                    holdSwing = Double.NaN;
                }

                turret.logTo(rec);
                HOLD_SWING.put(rec, holdSwing);
                STEP.put(rec, cmd.stepIndex);
                LEG.put(rec, cmd.leg);
                CMD_STRAFE.put(rec, cmd.strafe);
                CMD_TURN.put(rec, cmd.turn);
                DISP_IN.put(rec, dispIn);
                TURN_DEG.put(rec, turnDeg);
                rec.put("op_dt_ms", dt * 1000.0);
                rec.endRow();

                if (cmd.done) {
                    drive(robot, 0, 0);
                    if (cmd.abortReason != null) {
                        rec.event("FAULT TEST_ABORTED " + cmd.abortReason);
                        telemetry.addLine("STOPPED EARLY: " + cmd.abortReason);
                    } else {
                        rec.event("TEST_DONE");
                        telemetry.addLine("Test complete. Press STOP.");
                    }
                    telemetry.update();
                    // Keep the turret safe and the robot still until STOP.
                    while (opModeIsActive()) {
                        robot.beginLoop();
                        turret.update(loopTimer.seconds(), false, 0.0);
                        loopTimer.reset();
                        idle();
                    }
                    break;
                }

                telemetry.addData("Step", "%d/%d %s leg %d", cmd.stepIndex + 1, plan.getSteps().size(),
                        plan.getSteps().get(Math.max(0, cmd.stepIndex)).name, cmd.leg);
                telemetry.addData("Sideways / turn", "%.1f in / %.1f deg", dispIn, turnDeg);
                telemetry.addData("Turret", "%s", turret.getTrackingState());
                telemetry.addData("Turret ticks", "now=%d target=%.0f", turret.getCurrentTicks(), turret.getTargetTicks());
                telemetry.addData("Hold swing (last 1 s)", Double.isFinite(holdSwing)
                        ? String.format(Locale.US, "%.0f ticks%s", holdSwing, holdSwing > 10 ? "  OSCILLATING" : "")
                        : "-");
                telemetry.addData("Loop", "%.0f ms%s", dt * 1000.0, extraLoopMs > 0 ? " (SLOW mode)" : "");
                telemetry.addData("Gains (Dashboard)", "KP=%.4f KD=%.4f",
                        turretSubsystem.POSITION_KP, turretSubsystem.VELOCITY_KD);
                telemetry.update();
                if (extraLoopMs > 0) sleep(extraLoopMs);
            }
        } finally {
            turretSubsystem.SHOT_FLIGHT_TIME_MS = savedFlightTimeMs;
            stopAll(robot, turret, rec);
        }
    }

    private static void drive(Hardware robot, double strafe, double turn) {
        double denominator = Math.max(Math.abs(strafe) + Math.abs(turn), 1.0);
        robot.lf.setPower((strafe + turn) / denominator);
        robot.lb.setPower((-strafe + turn) / denominator);
        robot.rf.setPower((-strafe - turn) / denominator);
        robot.rb.setPower((strafe - turn) / denominator);
    }

    private static void stopAll(Hardware robot, turretSubsystem turret, FlightRecorder rec) {
        drive(robot, 0, 0);
        turret.stop();
        robot.outtake.setPower(0);
        robot.intake.setPower(0);
        robot.transfer.setPower(0);
        rec.close();
    }

    private static double wrapRad(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
