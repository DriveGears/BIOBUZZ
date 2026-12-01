package org.firstinspires.ftc.teamcode.opmodes.competitionAutoOp;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "RedAuto 3 (Movement)", group = "Competition")
public class RedAuto3 extends OpMode {
    private Follower follower;
    private Hardware robot;
    private turretSubsystem turret;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses in exact order from PoseRecorder3tip:
    // startPose, gardenPose, flowerPose2, preloadPose, shootPose, flowerPose, park
    private final Pose startPose = poseFactory.of(32, 9.1, 180);
    private final Pose gardenPose = poseFactory.of(4.1, 9.5, 180);
    private final Pose flowerPose2 = poseFactory.of(33.3, 131, 80.04);
    private final Pose preloadPose = poseFactory.of(0.1, 108.2, 91);
    private final Pose shootPose = poseFactory.of(19.3, 109.7, 105);
    private final Pose flowerPose = poseFactory.of(3.0, 55.9, 189.5);
    private final Pose parkPose = poseFactory.of(2.0, 90.6, 359.7);

    // Path methods
    private Path startToGarden() {
        return line(startPose, gardenPose).linear(startPose, gardenPose);
    }
    private Path gardenToFlower2() {
        return line(gardenPose, flowerPose2).linear(gardenPose, flowerPose2);
    }
    private Path flower2ToPreload() {
        return line(flowerPose2, preloadPose).linear(flowerPose2, preloadPose);
    }
    private Path preloadToShoot() {
        return line(preloadPose, shootPose).linear(preloadPose, shootPose);
    }
    private Path shootToFlower() {
        return line(shootPose, flowerPose).linear(shootPose, flowerPose);
    }
    private Path flowerToPark() {
        return line(flowerPose, parkPose).linear(flowerPose, parkPose);
    }

    private Command autoRoutine() {
        return sequential(
                follow(follower, startToGarden()),
                waitMs(2000),
                follow(follower, gardenToFlower2()),
                waitMs(2000),
                follow(follower, flower2ToPreload()),
                waitMs(2000),
                follow(follower, preloadToShoot()),
                waitMs(2000),
                follow(follower, shootToFlower()),
                waitMs(2000),
                follow(follower, flowerToPark()),
                waitMs(2000)
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        Hardware.resetInstance();
        robot = Hardware.getInstance(hardwareMap);
        follower = Constants.create(hardwareMap);
        turret = new turretSubsystem(robot);
        turret.setAlliance(turretSubsystem.Alliance.RED);
        follower.setPose(startPose);
        follower.update();
        loopTimer.reset();
        telemetry.addData("Status", "RedAuto 3 Ready (Pure Movement)");
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void init_loop() {
        follower.update();
        telemetry.addData("Status", "Ready - Input poses in RedAuto3.java");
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
        double dtSeconds = loopTimer.seconds();
        loopTimer.reset();

        Scheduler.execute();
        follower.update();
        turret.update(dtSeconds);

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        Scheduler.reset();
        if (follower != null) follower.stop();
    }
}
