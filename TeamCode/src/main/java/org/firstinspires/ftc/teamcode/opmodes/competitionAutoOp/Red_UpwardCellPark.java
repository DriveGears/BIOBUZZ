//package org.firstinspires.ftc.teamcode.opmodes.competitionAutoOp;
//
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
//import com.qualcomm.robotcore.util.ElapsedTime;
//import com.pedropathing.follower.Follower;
//import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
//import org.firstinspires.ftc.teamcode.hardware.Hardware;
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.pedropathing.ivy.Command;
//import com.pedropathing.ivy.Scheduler;
//
//import static com.pedropathing.api.Paths.line;
//import static com.pedropathing.ivy.Scheduler.schedule;
//import static com.pedropathing.ivy.groups.Groups.sequential;
//import static com.pedropathing.ivy.pedro.PedroCommands.follow;
//
//@Autonomous(name = "RedAuto (Park Only)", group = "Competition")
//public class Red_UpwardCellPark extends OpMode {
//    private Follower follower;
//    private Hardware robot;
//    private final ElapsedTime loopTimer = new ElapsedTime();
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    //Poses
//    private final Pose startPose = poseFactory.of(32.0, 9.1, 180);
//    private final Pose parkPose = poseFactory.of(1.3, 118.6, 2.0);
//
//    // Path methods
//    private Path startToPark() {
//        return line(startPose, parkPose).linear(startPose, parkPose);
//    }
//
//    private Command autoRoutine() {
//        return sequential(
//                follow(follower, startToPark())
//        );
//    }
//
//    @Override
//    public void init() {
//        Scheduler.reset();
//        Hardware.resetInstance();
//        robot = Hardware.getInstance(hardwareMap);
//        robot.setTurretCurrentPositionAsZero(); // Zero turret at init
//        follower = Constants.create(hardwareMap);
//        follower.setPose(startPose);
//        follower.update();
//        loopTimer.reset();
//        telemetry.addData("Status", "Ready - Keep robot still before Play");
//        telemetry.addData("Turret Ticks", robot.getTurretPositionTicks());
//        telemetry.addData("X", follower.pose().x());
//        telemetry.addData("Y", follower.pose().y());
//        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
//        telemetry.update();
//    }
//
//    @Override
//    public void init_loop() {
//        follower.update();
//        telemetry.addData("Status", "Ready - Keep robot still before Play");
//        telemetry.addData("Turret Ticks (Manual Test)", robot.getTurretPositionTicks());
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
//        loopTimer.reset();
//
//        Scheduler.execute();
//        follower.update();
//
//        telemetry.addData("X", follower.pose().x());
//        telemetry.addData("Y", follower.pose().y());
//        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
//        telemetry.addData("Follower Mode", follower.mode());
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
//    }
//}
