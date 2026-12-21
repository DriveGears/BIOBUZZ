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
 */
@TeleOp(name = "Turret Tracking Motion Test", group = "Testing")
public class TrackingMotionTest extends LinearOpMode {
    static final Column STEP = Column.num("test_step", "", "index into MotionTestPlan.standardPlan()");
    static final Column LEG = Column.num("test_leg", "", "leg within the step (0 = out, last = back to start)");
    static final Column CMD_STRAFE = Column.num("test_cmd_strafe_power", "power", "scripted strafe command");
    static final Column CMD_TURN = Column.num("test_cmd_turn_power", "power", "scripted turn command");
    static final Column DISP_IN = Column.num("test_disp_in", "in", "sideways distance from the step start");
    static final Column TURN_DEG = Column.num("test_turn_deg", "deg", "heading change since the step start");

    @Override
    public void runOpMode() {
        Hardware.resetInstance();
        turretSubsystem.ODOMETRY_FUSION_ENABLED = true;
        Hardware robot = Hardware.getInstance(hardwareMap);
        turretSubsystem turret = new turretSubsystem(robot);
        robot.intake.setPower(0);
        robot.transfer.setPower(0);
        robot.outtake.setPower(0);

        MotionTestPlan plan = new MotionTestPlan(MotionTestPlan.standardPlan());
        FlightRecorder rec = FlightRecorder.start("trackmotion");
        Map<String, String> cfg = turretSubsystem.configSnapshot();
        cfg.put("opmode", "TrackingMotionTest");
        cfg.put("tune_version", turretSubsystem.TUNE_VERSION);
        cfg.put("test_id", "tracking-motion-standard");
        int i = 0;
        for (MotionTestPlan.Step s : plan.getSteps()) {
            cfg.put("test.step" + (i++), String.format(Locale.US, "%s power=%.2f amp=%.0f cycles=%d hold=%.1f",
                    s.kind, s.power, s.amplitude, s.cycles, s.holdSeconds));
        }
        rec.writeConfig(cfg);
        turret.setRecorder(rec);
        rec.event("--- ODOMETRY INIT ---\n" + robot.getOdometryReport());
        robot.enableManualBulkReads();
        telemetry.setMsTransmissionInterval(100);

        turretSubsystem.Alliance alliance = turretSubsystem.Alliance.BLUE;
        while (!isStarted() && !isStopRequested()) {
            turret.refreshVisionPipeline();
            if (gamepad1.x) alliance = turretSubsystem.Alliance.RED;
            if (gamepad1.b) alliance = turretSubsystem.Alliance.BLUE;
            turret.setAlliance(alliance);
            telemetry.addLine("TURRET TRACKING MOTION TEST: the robot DRIVES BY ITSELF (~60 s)");
            telemetry.addLine("Clear ~1.5 m on both sides. Face the hive, 4-5 ft away.");
            telemetry.addLine("Flywheel stays OFF. Press STOP at any time.");
            telemetry.addData("Alliance (X = RED, B = BLUE)", alliance);
            telemetry.addData("Turret ticks (should be ~0 facing forward)", robot.turret.getCurrentPosition());
            telemetry.addData("Limelight", turret.getVisionPipelineStatus());
            telemetry.update();
            idle();
        }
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

                turret.logTo(rec);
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
                telemetry.update();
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
