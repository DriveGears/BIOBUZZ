//package org.firstinspires.ftc.teamcode.opmodes.competitionAutoOp;
//
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.util.ElapsedTime;
//import com.pedropathing.follower.Follower;
//import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
//import org.firstinspires.ftc.teamcode.hardware.Hardware;
//import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//
//import static com.pedropathing.api.Paths.line;
//import static com.pedropathing.api.Paths.curve;
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.commands.Commands.waitMs;
//import static com.pedropathing.ivy.commands.Commands.waitUntil;
//import static com.pedropathing.ivy.commands.Commands.instant;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.groups.Groups.race;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//
///** Abstract base class for alliance-specific 3-Tip competition Autonomous routines. */
//public abstract class TwoOneTip extends OpMode {
//    protected static final int AIM_WAIT_MS = 1000;
//
//    protected Follower follower;
//    protected Hardware robot;
//    protected turretSubsystem turret;
//    protected shooterSubsystem shooter;
//    protected final ElapsedTime loopTimer = new ElapsedTime();
//    protected boolean shotSkipped;
//    protected final PoseFactory poseFactory = PoseFactory.degrees();
//
//    protected abstract turretSubsystem.Alliance competitionAlliance();
//
//    // Poses
//    protected Pose getStartPose() { return poseFactory.of(30.2, 10.7, 270); }
//    protected Pose getGardenLineupPose() { return poseFactory.of(2.2, 20.1, 270); }
//    protected Pose getGardenPose() { return poseFactory.of(0.3, 11, 270); }
//    protected Pose getGardenToFlower2Control1() { return poseFactory.of(25.92, 22.4, 79); }
//    protected Pose getGardenToFlower2Control2() { return poseFactory.of(4.79, 84.24, 79); }
//    protected Pose getFlower2LineupPose() { return poseFactory.of(31.8, 123, 79); }
//    protected Pose getFlowerPose2() { return poseFactory.of(32.0, 129, 80); }
//    protected Pose getShootPose() { return poseFactory.of(27.68, 116.08, 105); }
//    protected Pose getFlowerLineupPose() { return poseFactory.of(7.6, 58.0, 195.3); }
//    protected Pose getFlowerPose() { return poseFactory.of(3.0, 55.9, 189.5); }
//    protected Pose getParkPose() { return poseFactory.of(2.0, 90.6, 359.7); }
//
//    // Path methods
//    protected Path startToGardenLineup() {
//        return line(getStartPose(), getGardenLineupPose()).linear(getStartPose(), getGardenLineupPose());
//    }
//    protected Path gardenLineupToGarden() {
//        return line(getGardenLineupPose(), getGardenPose()).linear(getGardenLineupPose(), getGardenPose());
//    }
//
//    protected Path gardenToFlower2Lineup() {
//        return curve(getGardenPose(), getGardenToFlower2Control1(), getGardenToFlower2Control2(), getFlower2LineupPose())
//                .linear(getGardenPose(), getFlower2LineupPose());
//    }
//
//    protected Path flower2LineupToFlower2() {
//        return line(getFlower2LineupPose(), getFlowerPose2()).linear(getFlower2LineupPose(), getFlowerPose2());
//    }
//
//    protected Path flower2ToPreload() {
//        return curve(getFlowerPose2(), getPreloadControlPose(), getPreloadPose()).linear(getFlowerPose2(), getPreloadPose());
//    }
//
//    protected Path preloadToShoot() {
//        return line(getPreloadPose(), getShootPose()).linear(getPreloadPose(), getShootPose());
//    }
//
//    protected Path shootToFlowerLineup() {
//        return line(getShootPose(), getFlowerLineupPose()).linear(getShootPose(), getFlowerLineupPose());
//    }
//
//    protected Path flowerLineupToFlower() {
//        return line(getFlowerLineupPose(), getFlowerPose()).linear(getFlowerLineupPose(), getFlowerPose());
//    }
//
//    protected Path flowerToShoot() {
//        return line(getFlowerPose(), getShootPose()).linear(getFlowerPose(), getShootPose());
//    }
//
//    protected Path shootToPark() {
//        return line(getShootPose(), getParkPose()).linear(getShootPose(), getParkPose());
//    }
//
//    protected Command shootAtUpwardCell(long feedMs) {
//        return sequential(
//                instant(() -> {
//                    shotSkipped = false;
//                    robot.intake.setPower(0.85);
//                    if (turret.hasDistance()) {
//                        shooter.setTargetForDistance(turret.getShooterDistanceIn());
//                    } else {
//                        shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
//                    }
//                    shooter.setShooterEnabled(true);
//                    turret.setAutoAimEnabled(true);
//                }),
//                race(
//                        waitUntil(() -> shooter.isAtSpeed() && turret.isAimReady()),
//                        waitMs(AIM_WAIT_MS)
//                ),
//                instant(() -> shotSkipped = !(shooter.isAtSpeed() && turret.isAimReady())),
//                waitMs(200),
//                instant(() -> robot.transfer.setPower(1.0)),
//                waitMs(feedMs),
//                instant(() -> {
//                    robot.transfer.setPower(0);
//                })
//        );
//    }
//
//    protected Command autoRoutine() {
//        return sequential(
//                // 1. At start pose: turn on outtake & turret tracking, shoot preload
//                instant(() -> {
//                    shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
//                    shooter.setShooterEnabled(true);
//                    turret.setAutoAimEnabled(true);
//                }),
//                race(
//                        waitUntil(() -> shooter.isAtSpeed() && turret.isAimReady()),
//                        waitMs(AIM_WAIT_MS)
//                ),
//                waitMs(100),
//                instant(() -> robot.transfer.setPower(1.0)),
//                waitMs(1000),
//
//                // 2. Transfer turns OFF, turn INTAKE ON as it leaves startPose -> gardenLineupPose -> gardenPose
//                instant(() -> {
//                    robot.transfer.setPower(0);
//                    robot.intake.setPower(0.85);
//                }),
//                follow(follower, startToGardenLineup()),
//                follow(follower, gardenLineupToGarden()),
//                waitMs(180),
//
//                // 3. Going from gardenPose -> flower2LineupPose: turn outtake ON & auto-aim
//                instant(() -> {
//                    shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
//                    shooter.setShooterEnabled(true);
//                    turret.setAutoAimEnabled(true);
//                }),
//                follow(follower, gardenToFlower2Lineup()),
//
//                // 4. Arrived at flower2Lineup: wait for target RPM & Limelight lock, transfer ON (1.0s)
//                race(
//                        waitUntil(() -> shooter.isAtSpeed() && turret.isAimReady()),
//                        waitMs(AIM_WAIT_MS)
//                ),
//                waitMs(100),
//                instant(() -> robot.transfer.setPower(1.0)),
//                waitMs(1000),
//
//                // 5. Transfer turns OFF, keep outtake ON, move to flowerPose2
//                instant(() -> robot.transfer.setPower(0)),
//                follow(follower, flower2LineupToFlower2()),
//
//                // 6. Arrived at flowerPose2: wait for outtake RPM & turret lock, transfer ON (1.0s)
//                race(
//                        waitUntil(() -> shooter.isAtSpeed() && turret.isAimReady()),
//                        waitMs(AIM_WAIT_MS)
//                ),
//                waitMs(100),
//                instant(() -> robot.transfer.setPower(1.0)),
//                waitMs(1000),
//
//                // 7. Move from flowerPose2 to preloadPose & shoot
//                instant(() -> robot.transfer.setPower(0)),
//                follow(follower, flower2ToPreload()),
//                shootAtUpwardCell(1000),
//
//                // 8. Move preloadToShoot: outtake ON, wait until RPM & turret locked, transfer ON
//                instant(() -> {
//                    robot.transfer.setPower(0);
//                    shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
//                    shooter.setShooterEnabled(true);
//                    turret.setAutoAimEnabled(true);
//                }),
//                follow(follower, preloadToShoot()),
//                race(
//                        waitUntil(() -> shooter.isAtSpeed() && turret.isAimReady()),
//                        waitMs(AIM_WAIT_MS)
//                ),
//                waitMs(100),
//                instant(() -> robot.transfer.setPower(1.0)),
//                waitMs(1000),
//
//                // 9. Transfer OFF, move to lineup -> flowerPose (800ms wait at flowerPose to collect)
//                instant(() -> robot.transfer.setPower(0)),
//                follow(follower, shootToFlowerLineup()),
//                follow(follower, flowerLineupToFlower()),
//                waitMs(800),
//
//                // 10. Move flowerToShoot & shoot
//                follow(follower, flowerToShoot()),
//                shootAtUpwardCell(1000),
//
//                // 11. Park
//                instant(() -> {
//                    robot.transfer.setPower(0);
//                    robot.intake.setPower(0);
//                    shooter.setShooterEnabled(false);
//                    turret.setAutoAimEnabled(false);
//                }),
//                follow(follower, shootToPark())
//        );
//    }
//
//    @Override
//    public void init() {
//        Scheduler.reset();
//        Hardware.resetInstance();
//        robot = Hardware.getInstance(hardwareMap);
//        robot.setTurretCurrentPositionAsZero();
//        follower = Constants.create(hardwareMap);
//        turret = new turretSubsystem(robot);
//        shooter = new shooterSubsystem(robot);
//        turret.setAlliance(competitionAlliance());
//        shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
//        follower.setPose(getStartPose());
//        follower.update();
//        loopTimer.reset();
//        telemetry.addData("Status", "ThreeTip Ready");
//        telemetry.addData("Turret Ticks", robot.getTurretPositionTicks());
//        telemetry.addData("X", follower.pose().x());
//        telemetry.addData("Y", follower.pose().y());
//        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
//        telemetry.update();
//    }
//
//    @Override
//    public void init_loop() {
//        turret.setAlliance(competitionAlliance());
//        follower.update();
//        telemetry.addData("Status", "Ready - Keep robot still before Play");
//        telemetry.addData("Alliance", turret.getAlliance());
//        telemetry.addData("Turret Ticks", robot.getTurretPositionTicks());
//        telemetry.addData("X", follower.pose().x());
//        telemetry.addData("Y", follower.pose().y());
//        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
//        telemetry.update();
//    }
//
//    @Override
//    public void start() {
//        loopTimer.reset();
//        schedule(autoRoutine());
//    }
//
//    @Override
//    public void loop() {
//        double dtSeconds = loopTimer.seconds();
//        loopTimer.reset();
//
//        Scheduler.execute();
//        follower.update();
//        if (turret.hasDistance()) {
//            shooter.setTargetForDistance(turret.getShooterDistanceIn());
//        } else {
//            shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
//        }
//        shooter.update(dtSeconds);
//        turret.update(dtSeconds);
//
//        telemetry.addData("X", follower.pose().x());
//        telemetry.addData("Y", follower.pose().y());
//        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
//        telemetry.addData("Follower Mode", follower.mode());
//        telemetry.addData("Shooter RPM", "target=%.0f actual=%.0f", shooter.getTargetRpm(), shooter.getActualRpm());
//        telemetry.addData("Aim Ready", turret.isAimReady());
//        telemetry.update();
//    }
//
//    @Override
//    public void stop() {
//        Scheduler.reset();
//        if (robot != null) {
//            robot.intake.setPower(0);
//            robot.transfer.setPower(0);
//        }
//        if (follower != null) follower.stop();
//        if (turret != null) turret.stop();
//        if (shooter != null) shooter.stop();
//    }
//}