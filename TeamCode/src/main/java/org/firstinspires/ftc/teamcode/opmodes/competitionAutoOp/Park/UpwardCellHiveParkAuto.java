package org.firstinspires.ftc.teamcode.opmodes.competitionAutoOp.Park;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.hardware.Hardware;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
@Autonomous(name = "Park Auto (Upward Cell - Hive)", group = "Competition")
public class UpwardCellHiveParkAuto extends OpMode {

    private static final double INTAKE_POWER = 0.85;

    private Follower follower;
    private Hardware robot;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private boolean shotSkipped;
    private boolean driveStalled;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private Pose getStartPose() { return poseFactory.of(49, 7.3, 90); }
    private Pose getLineupPose() { return poseFactory.of(53.8, 55.3, 90); }
    private Pose getTerminalPose() { return poseFactory.of(52.1, 96.6, 90); }
    private Pose getParkControl1() { return poseFactory.of(35.8, 118.8, 159); }
//    private Pose getParkPose() { return poseFactory.of(2.0, 121.2, 180); }
    private Pose getParkPose() { return poseFactory.of(2.0, 121.2, 359.7); }

    private Path startToLineup() {
        return line(getStartPose(), getLineupPose()).linear(getStartPose(), getLineupPose());
    }

    private Path lineupToTerminal() {
        return line(getLineupPose(), getTerminalPose()).linear(getLineupPose(), getTerminalPose());
    }
    private Path terminalToPark() {
        return curve(getTerminalPose(), getParkControl1(), getParkPose()).linear(getTerminalPose(), getParkPose());
    }

    private Command autoRoutine() {
        return sequential(
                instant(() -> robot.intake.setPower(0.85)),
                waitMs(2000),
                follow(follower, startToLineup()),
                follow(follower, lineupToTerminal()),
                follow(follower, terminalToPark()),
                instant(() -> robot.intake.setPower(0))
        );
    }


    @Override
    public void init() {
        Scheduler.reset();
        Hardware.resetInstance();
        robot = Hardware.getInstance(hardwareMap);
        follower = Constants.create(hardwareMap);
        follower.setPose(getStartPose());
        follower.update();
        loopTimer.reset();
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData("Status", "Ready - Keep robot still before Play");
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        loopTimer.reset();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        loopTimer.reset();
        Scheduler.execute();
        follower.update();
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Intake", "%.2f", robot.intake.getPower());
        telemetry.addData("Last Drive", driveStalled ? "TIMED OUT" : "ok");
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (robot != null) {
            robot.intake.setPower(0);
            robot.transfer.setPower(0);
        }
        if (follower != null) follower.stop();
    }
}
