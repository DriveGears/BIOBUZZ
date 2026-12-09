package org.firstinspires.ftc.teamcode.opmodes.competitionAutoOp;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "threetip", group = "Competition")
public class threetip extends OpMode {
    private static final int AIM_WAIT_MS = 2800;

    private Follower follower;
    private Hardware robot;
    private turretSubsystem turret;
    private shooterSubsystem shooter;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private boolean shotSkipped;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Poses
    private final Pose startPose = poseFactory.of(30.2, 10.7, 270);
    private final Pose gardenLineupPose = poseFactory.of(2.2, 20.1, 270);
    private final Pose gardenPose = poseFactory.of(0.3, 11, 270);
    private final Pose gardenToFlower2Control1 = poseFactory.of(25.92, 22.4, 81.1);
    private final Pose gardenToFlower2Control2 = poseFactory.of(4.79, 84.24, 81.1);
    private final Pose flower2LineupPose = poseFactory.of(35.35, 126.0, 81.1);
    private final Pose flowerPose2 = poseFactory.of(33.3, 131, 80.04);
    private final Pose preloadControlPose = poseFactory.of(23.9, 101.7, 88);
    private final Pose preloadPose = poseFactory.of(2.4, 109.9, 90);
    private final Pose shootPose = poseFactory.of(19.3, 109.7, 105);
    private final Pose flowerLineupPose = poseFactory.of(7.6, 58.0, 195.3);
    private final Pose flowerPose = poseFactory.of(3.0, 55.9, 189.5);
    private final Pose parkPose = poseFactory.of(2.0, 90.6, 359.7);

    // Path methods
    private Path startToGardenLineup() {
        return line(startPose, gardenLineupPose).linear(startPose, gardenLineupPose);
    }
    private Path gardenLineupToGarden() {
        return line(gardenLineupPose, gardenPose).linear(gardenLineupPose, gardenPose);
    }

    private Path gardenToFlower2Lineup() {
        return curve(gardenPose, gardenToFlower2Control1, gardenToFlower2Control2, flower2LineupPose)
                .linear(gardenPose, flower2LineupPose);
    }

    private Path flower2LineupToFlower2() {
        return line(flower2LineupPose, flowerPose2).linear(flower2LineupPose, flowerPose2);
    }

    private Path flower2ToPreload() {
        return curve(flowerPose2, preloadControlPose, preloadPose).linear(flowerPose2, preloadPose);
    }

    private Path preloadToShoot() {
        return line(preloadPose, shootPose).linear(preloadPose, shootPose);
    }

    private Path shootToFlowerLineup() {
        return line(shootPose, flowerLineupPose).linear(shootPose, flowerLineupPose);
    }

    private Path flowerLineupToFlower() {
        return line(flowerLineupPose, flowerPose).linear(flowerLineupPose, flowerPose);
    }

    private Path flowerToShoot() {
        return line(flowerPose, shootPose).linear(flowerPose, shootPose);
    }

    private Path shootToPark() {
        return line(shootPose, parkPose).linear(shootPose, parkPose);
    }

    private Command shootAtUpwardCell(long feedMs) {
        return sequential(
                instant(() -> {
                    shotSkipped = false;
                    robot.intake.setPower(0.85);
                    if (turret.hasDistance()) {
                        shooter.setTargetForDistance(turret.getShooterDistanceIn());
                    } else {
                        shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
                    }
                    shooter.setShooterEnabled(true);
                    turret.setAutoAimEnabled(true);
                }),
                race(
                        waitUntil(() -> shooter.isAtSpeed() && turret.isAimReady()),
                        waitMs(AIM_WAIT_MS)
                ),
                instant(() -> shotSkipped = !(shooter.isAtSpeed() && turret.isAimReady())),
                waitMs(200),
                instant(() -> robot.transfer.setPower(1.0)),
                waitMs(feedMs),
                instant(() -> {
                    robot.transfer.setPower(0);
                })
        );
    }

    private Command autoRoutine() {
        return sequential(
                // 1. At start pose: turn on intake & outtake, enable turret tracking
                instant(() -> {
//                    robot.intake.setPower(0.85);
                    shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
                    shooter.setShooterEnabled(true);
                    turret.setAutoAimEnabled(true);
                }),
                // Wait until shooter at target RPM & Limelight locked, feed transfer for 2 seconds
                race(
                        waitUntil(() -> shooter.isAtSpeed() && turret.isAimReady()),
                        waitMs(AIM_WAIT_MS)
                ),
                waitMs(10),
                instant(() -> robot.transfer.setPower(1.0)),
                waitMs(2000),

                // 2. While moving to gardenPose: transfer turns off, keep turret tracking & intake ON
                instant(() -> robot.transfer.setPower(0)),
                follow(follower, startToGardenLineup()),
                follow(follower, gardenLineupToGarden()),
                waitMs(1000),

                // 3. Move to flower2LineupPose using 2 control points
                follow(follower, gardenToFlower2Lineup()),

                // 4. At flower2LineupPose: ensure outtake at target RPM & Limelight locked, transfer ON (2 seconds)
                race(
                        waitUntil(() -> shooter.isAtSpeed() && turret.isAimReady()),
                        waitMs(AIM_WAIT_MS)
                ),
                waitMs(200),
                instant(() -> robot.transfer.setPower(1.0)),
                waitMs(2000),

                // 5. Transfer turns off, move to flowerPose2
                instant(() -> robot.transfer.setPower(0)),
                follow(follower, flower2LineupToFlower2()),
                race(
                        waitUntil(() -> shooter.isAtSpeed() && turret.isAimReady()),
                        waitMs(AIM_WAIT_MS)
                ),
                waitMs(4000),

                // 6. Move from flowerPose2 to preloadPose
                follow(follower, flower2ToPreload()),
                waitMs(2000),

                // 7. Shoot at preloadPose
                shootAtUpwardCell(2000),

                // 8. Move to lineup and flowerPose, shoot
                instant(() -> robot.transfer.setPower(0)),
                follow(follower, preloadToShoot()),
                waitMs(2000),
                follow(follower, shootToFlowerLineup()),
                follow(follower, flowerLineupToFlower()),
                waitMs(2000),
                follow(follower, flowerToShoot()),
                waitMs(2000),
                shootAtUpwardCell(2000),

                // 9. Park
                instant(() -> {
                    robot.transfer.setPower(0);
                    robot.intake.setPower(0);
                    shooter.setShooterEnabled(false);
                    turret.setAutoAimEnabled(false);
                }),
                follow(follower, shootToPark())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        Hardware.resetInstance();
        robot = Hardware.getInstance(hardwareMap);
        robot.setTurretCurrentPositionAsZero(); // Zero turret at init
        follower = Constants.create(hardwareMap);
        turret = new turretSubsystem(robot);
        shooter = new shooterSubsystem(robot);
        turret.setAlliance(turretSubsystem.Alliance.RED);
        shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
        follower.setPose(startPose);
        follower.update();
        loopTimer.reset();
        telemetry.addData("Status", "threetip Ready");
        telemetry.addData("Turret Ticks", robot.getTurretPositionTicks());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void init_loop() {
        turret.setAlliance(turretSubsystem.Alliance.RED);
        follower.update();
        telemetry.addData("Status", "Ready - Keep robot still before Play");
        telemetry.addData("Alliance", turret.getAlliance());
        telemetry.addData("Turret Ticks", robot.getTurretPositionTicks());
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
        if (turret.hasDistance()) {
            shooter.setTargetForDistance(turret.getShooterDistanceIn());
        } else {
            shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
        }
        shooter.update(dtSeconds);
        turret.update(dtSeconds);

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Shooter RPM", "target=%.0f actual=%.0f", shooter.getTargetRpm(), shooter.getActualRpm());
        telemetry.addData("Aim Ready", turret.isAimReady());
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
        if (turret != null) turret.stop();
        if (shooter != null) shooter.stop();
    }
}
