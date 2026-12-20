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

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "Park Auto (Upward Cell - Side)", group = "Competition")
public class UpwardCellSideParkAuto extends OpMode {
    private Follower follower;
    private Hardware robot;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private Pose getStartPose() { return poseFactory.of(32.0, 9.1, 180); }
    private Pose getControlPose1() { return poseFactory.of(18.0, 50.2, 133); }
    private Pose getControlPose2() { return poseFactory.of(20.1, 96.6, 50); }
    private Pose getparkPose() { return poseFactory.of(2.0, 121.2, 0); } //wallside

    // Path methods
    private Path startToPark() {
        return curve(getStartPose(), getControlPose1(), getControlPose2(), getparkPose())
                .linear(getStartPose(), getparkPose());
    }

    private Command autoRoutine() {
        return sequential(
                instant(() -> robot.intake.setPower(0.85)),
                waitMs(2000),
                follow(follower, startToPark()),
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
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void init_loop() {
        follower.update();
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
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (robot != null) {
            robot.intake.setPower(0);
        }
        if (follower != null) follower.stop();
    }
}
