package org.firstinspires.ftc.teamcode.opmodes.competitionAutoOp.TwoTip;

import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import java.util.function.BooleanSupplier;

/** Abstract base class for alliance-specific competition Autonomous routines. */
public abstract class TwoTipAuto extends OpMode {
    protected static final int AIM_WAIT_MS = 2400;
    protected static final int SHOT_SETTLE_MS = 200;
    protected static final int SHOT_FEED_MS = 1900;
    protected static final int COLLECT_MS = 2000;
    protected static final int SETTLE_MS = 150;

    protected static final double INTAKE_POWER = 0.85;
    protected static final int DRIVE_TO_FLOWER1_LINEUP_MS = 3500;
    protected static final int DRIVE_TO_FLOWER1_MS = 1500;
    protected static final int DRIVE_TO_SHOOT2_MS = 4000;
    protected static final int DRIVE_TO_FLOWER2_LINEUP_MS = 2000;
    protected static final int DRIVE_TO_FLOWER2_MS = 1500;
    protected static final int DRIVE_TO_PARK_MS = 2800;

    /**
     * Turret starting position for this auto. Press INIT with the turret centered (that
     * becomes tick 0), then turn the turret by hand until the Driver Station shows this tick.
     * The encoder keeps counting from that zero, so the soft limits
     * (MIN_TURRET_TICKS..MAX_TURRET_TICKS) are still measured from center.
     */
    protected static final int START_TURRET_TICKS = 200;
    /** How close (ticks) the hand-set turret must be to START_TURRET_TICKS to show OK. */
    protected static final int START_TURRET_TOLERANCE_TICKS = 10;

    protected Follower follower;
    protected Hardware robot;
    protected turretSubsystem turret;
    protected shooterSubsystem shooter;
    protected FlightRecorder rec;
    /** Which step of the routine is running; logged every row so a run can be read step by step. */
    protected String autoStep = "init";
    protected final ElapsedTime loopTimer = new ElapsedTime();
    protected boolean shotSkipped;
    protected boolean driveStalled;
    protected final PoseFactory poseFactory = PoseFactory.degrees();

    protected abstract turretSubsystem.Alliance competitionAlliance();

    protected Pose getStartPose() { return poseFactory.of(32.0, 9.1, 180); }
//    protected Pose getFlowerLineupPose() { return poseFactory.of(7.88, 57.2, 194); }
protected Pose getFlowerLineupPose() { return poseFactory.of(7.88, 55.58, 194); }
    protected Pose getFlowerPose() { return poseFactory.of(3.5, 55.58, 0192.8); }
    protected Pose getShoot2Pose() { return poseFactory.of(29.0, 125.0, 81.1); }
    protected Pose getFlower2LineupPose() { return poseFactory.of(31.7, 124.34, 79); }
//    protected Pose getFlower2LineupPose() { return poseFactory.of(33.16, 125.34, 79); }
    protected Pose getFlowerPose2() { return poseFactory.of(31.7, 130.20, 81.1); }//x34.14, h79.6
    protected Pose getParkPose() { return poseFactory.of(2.0, 121.2, 359.7); }

//    protected Pose getFlowerLineupPose() { return poseFactory.of(7.6, 58.0, 195.3); }
//    protected Pose getFlowerPose() { return poseFactory.of(3.0, 55.9, 189.5); }

    //    protected Pose getFlower2LineupPose() { return poseFactory.of(34.98, 128.0, 81.1); }
//    protected Pose getFlowerPose2() { return poseFactory.of(32.1, 131, 80.04); }
//    protected Pose getParkPose() { return poseFactory.of(2.0, 94.6, 359.7); }

    protected Path startToFlowerLineup() {
        return line(getStartPose(), getFlowerLineupPose()).linear(getStartPose(), getFlowerLineupPose());
    }
    protected Path flowerLineupToFlower() {
        return line(getFlowerLineupPose(), getFlowerPose()).linear(getFlowerLineupPose(), getFlowerPose());
    }
    protected Path flowerToShoot2() {
        return line(getFlowerPose(), getShoot2Pose()).linear(getFlowerPose(), getShoot2Pose());
    }
    protected Path shoot2ToFlower2Lineup() {
        return line(getShoot2Pose(), getFlower2LineupPose()).linear(getShoot2Pose(), getFlower2LineupPose());
    }
    protected Path flower2LineupToFlower2(){
        return line(getFlower2LineupPose(), getFlowerPose2()).linear(getFlower2LineupPose(), getFlowerPose2());
    }
    protected Path park(){
        return line(getFlowerPose2(), getParkPose()).linear(getFlowerPose2(), getParkPose());
    }

    protected Command drive(Path path, int timeoutMs) {
        return race(
                sequential(
                        follow(follower, path),
                        instant(() -> driveStalled = false)
                ),
                sequential(
                        waitMs(timeoutMs),
                        instant(() -> driveStalled = true)
                )
        );
    }

    protected Command collectFromFlower() {
        return sequential(
                instant(() -> robot.intake.setPower(INTAKE_POWER)),
                waitMs(COLLECT_MS)
        );
    }

    protected Command shootAtUpwardCell(long feedMs) {
        return sequential(
                instant(() -> {
                    shotSkipped = false;
                    robot.intake.setPower(INTAKE_POWER);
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
                        sequential(
                                waitMs(400),
                                waitUntil(() -> !true)
                        ),
                        waitMs(AIM_WAIT_MS)
                ),
                instant(() -> shotSkipped = !(shooter.isAtSpeed() && turret.isAimReady())),
                Commands.conditional(
                        () -> true,
                        sequential(
                                waitMs(SHOT_SETTLE_MS),
                                instant(() -> robot.transfer.setPower(1.0)),
                                waitMs(feedMs),
                                instant(() -> robot.transfer.setPower(0))
                        ),
                instant(() -> {
                    robot.transfer.setPower(0);
//                    turret.setAutoAimEnabled(false);
                })
                ) // THIS IS THE COMPLETE ONE
        );
    }

    /** Marks the start of a routine step in the log. */
    protected Command step(String name) {
        return instant(() -> {
            autoStep = name;
            if (rec != null) {
                rec.event(String.format(java.util.Locale.US,
                        "AUTO_STEP %s x=%.1f y=%.1f h=%.1f turretTicks=%d",
                        name, follower.pose().x(), follower.pose().y(),
                        Math.toDegrees(follower.pose().heading()), robot.getTurretPositionTicks()));
            }
        });
    }

    protected Command autoRoutine() {
        return sequential(
                step("shoot1"),
                shootAtUpwardCell(SHOT_FEED_MS),
                instant(() -> {
                    robot.transfer.setPower(0);
//                    turret.setAutoAimEnabled(false);
                }),
                step("flower1"),
                drive(startToFlowerLineup(), DRIVE_TO_FLOWER1_LINEUP_MS),
                waitMs(SETTLE_MS),
                instant(() -> turret.setAutoAimEnabled(true)),
                drive(flowerLineupToFlower(), DRIVE_TO_FLOWER1_MS),
                collectFromFlower(),
//                instant(() -> turret.setAutoAimEnabled(false)),
                step("shoot2"),
                drive(flowerToShoot2(), DRIVE_TO_SHOOT2_MS),
                waitMs(SETTLE_MS),
                shootAtUpwardCell(SHOT_FEED_MS + 1000),
//                instant(() -> turret.setAutoAimEnabled(false)),
                step("flower2_lineup"),
                drive(shoot2ToFlower2Lineup(), DRIVE_TO_FLOWER2_LINEUP_MS),
                waitMs(SETTLE_MS),
                instant(() -> turret.setAutoAimEnabled(true)),
                step("flower2"),
                drive(flower2LineupToFlower2(), DRIVE_TO_FLOWER2_MS),
                collectFromFlower(),
                step("shoot_at_flower2"),
                shootAtUpwardCell(SHOT_FEED_MS + 1000),
                instant(() -> {
//                    shooter.setShooterEnabled(false);
                    robot.intake.setPower(0);
//                    turret.setAutoAimEnabled(false);
                }),
                step("park"),
                drive(park(), DRIVE_TO_PARK_MS)
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        Hardware.resetInstance();
        robot = Hardware.getInstance(hardwareMap);
        robot.setTurretCurrentPositionAsZero();
        follower = Constants.create(hardwareMap);
        turret = new turretSubsystem(robot);
        shooter = new shooterSubsystem(robot);
        turret.setAlliance(competitionAlliance());
        shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);
        follower.setPose(getStartPose());
        follower.update();

        rec = FlightRecorder.start("auto");
        java.util.Map<String, String> cfg = turretSubsystem.configSnapshot();
        cfg.putAll(shooter.configSnapshot());
        cfg.put("opmode", getClass().getSimpleName());
        cfg.put("tune_version", turretSubsystem.TUNE_VERSION);
        cfg.put("start_turret_ticks", Integer.toString(START_TURRET_TICKS));
        rec.writeConfig(cfg);
        rec.event("--- ODOMETRY INIT ---\n" + robot.getOdometryReport());
        turret.setRecorder(rec);
        // One hub read per loop, like TeleOp; beginLoop() refreshes it. Without this every encoder
        // read is its own hub call and the auto loop ran ~36 ms vs ~15 ms in TeleOp, which made
        // the turret overshoot and oscillate (flower2, 20261222_131504_auto).
        robot.enableManualBulkReads();
        loopTimer.reset();
    }

    @Override
    public void init_loop() {
        robot.beginLoop();
        turret.setAlliance(competitionAlliance());
        follower.update();
        telemetry.addData("Status", "Ready - Keep robot still before Play");
        telemetry.addData("Alliance", turret.getAlliance());
        int turretTicks = robot.getTurretPositionTicks();
        int ticksToGo = START_TURRET_TICKS - turretTicks;
        boolean insideLimits = turretTicks >= turretSubsystem.MIN_TURRET_TICKS
                && turretTicks <= turretSubsystem.MAX_TURRET_TICKS;
        telemetry.addData("Turret Ticks", "%d (want %d, limits %d..%d)", turretTicks,
                START_TURRET_TICKS, turretSubsystem.MIN_TURRET_TICKS, turretSubsystem.MAX_TURRET_TICKS);
        if (!insideLimits) {
            telemetry.addData("Turret Start", "OUTSIDE LIMITS - turn it back toward %d", START_TURRET_TICKS);
        } else if (Math.abs(ticksToGo) <= START_TURRET_TOLERANCE_TICKS) {
            telemetry.addData("Turret Start", "OK");
        } else {
            telemetry.addData("Turret Start", "turn %d ticks %s", Math.abs(ticksToGo),
                    ticksToGo > 0 ? "positive (+)" : "negative (-)");
        }
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        rec.event("OPMODE_START tune=" + turretSubsystem.TUNE_VERSION
                + " alliance=" + competitionAlliance()
                + " turretTicks=" + robot.getTurretPositionTicks());
        loopTimer.reset();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        robot.beginLoop();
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

        // ---- flight recorder row ----
        turret.logTo(rec);
        rec.put("op_dt_ms", dtSeconds * 1000.0);
        rec.put("auto_x", follower.pose().x());
        rec.put("auto_y", follower.pose().y());
        rec.put("auto_heading_deg", Math.toDegrees(follower.pose().heading()));
        rec.put("auto_drive_stalled", driveStalled);
        rec.put("auto_shot_skipped", shotSkipped);
        rec.put("auto_transfer_power", robot.transfer.getPower());
        shooter.logTo(rec);
        rec.endRow();

        telemetry.addData("Step", autoStep);
        telemetry.addData("Turret Ticks", "now=%d target=%.0f wanted=%.0f%s",
                turret.getCurrentTicks(), turret.getTargetTicks(),
                turret.getRequestedTargetTicks(), turret.isTargetClamped() ? " CLAMPED AT LIMIT" : "");
        telemetry.addData("Turret Tracking", "%s, hive saved=%s, odo ok=%s",
                turret.getTrackingState(), turret.hasFieldTargetMemory(), turret.isOdometryPoseValid());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Alliance / CELL", "%s / %s",
                turret.getAlliance(), turret.getSelectedClusterName());
        telemetry.addData("CELL Roll", turret.getSelectedClusterRollDeg());
        telemetry.addData("Aim Ready", turret.isAimReady());
        telemetry.addData("Shooter RPM", "target=%.0f actual=%.0f",
                shooter.getTargetRpm(), shooter.getActualRpm());
        telemetry.addData("Intake", "%.2f", robot.intake.getPower());
        telemetry.addData("Transfer", robot.transfer.getPower() != 0 ? "FEEDING" : "OFF");
        telemetry.addData("Last Drive", driveStalled ? "TIMED OUT" : "ok");
        telemetry.addData("Shot", shotSkipped ? "SKIPPED" : "armed/running");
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
        if (rec != null) rec.close();
    }
}
