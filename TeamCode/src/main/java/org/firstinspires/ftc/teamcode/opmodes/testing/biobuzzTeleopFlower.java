package org.firstinspires.ftc.teamcode.opmodes.testing;

import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.teamcode.hardware.Hardware;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import com.pedropathing.follower.Follower;
import com.pedropathing.api.PoseFactory;
import java.util.List;
import static com.pedropathing.api.Paths.line;
import org.firstinspires.ftc.teamcode.subsystems.RoutePlanner;
import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
import org.firstinspires.ftc.teamcode.OpModeStorage;

import java.util.Locale;
import java.util.Map;

/*
 * Assumes a 144 x 144 inch field.
 * TeleOp starts at the saved autonomous pose, or the parking fallback.
 *
 * CONTROLS
 * Left stick: robot-centric drive
 * Right stick X: turn
 * RT tap: intake toggle
 * RB hold: reverse intake
 * LT tap: shooter toggle
 * A hold: transfer
 * LB tap: auto/manual turret
 * D-pad left/right: manual turret
 * D-pad up: odometry fusion toggle
 * B: shortest clear flower route (inside frame: North/South only)
 * Y: park
 * B again or sticks: cancel navigation
 */

@TeleOp(name = "BioBuzzTeleopFlower", group = "TeleOp")
public class biobuzzTeleopFlower extends LinearOpMode {

    private FlightRecorder rec;
    private final PoseFactory pf = PoseFactory.degrees();

    private final Pose parkPose = pf.of(10, 108, 0);

    // Robot CENTER destinations. These preserve your original coordinates.
    private final Pose[] flowers = {
            pf.of(10, 56.5, 180),  // West
            pf.of(56.5, 134, 90),  // North
            pf.of(134, 87.5, 0),   // East
            pf.of(87.5, 10, 270)   // South
    };

    private final String[] flowerNames = {"West", "North", "East", "South"};

    private static final double STICK_DEADZONE = 0.08;
    private static final double POSITION_TOLERANCE = 1.5; // inches
    private static final double HEADING_TOLERANCE = Math.toRadians(6);

    private Follower follower;
    private List<Pose> route;
    private int waypointIndex;
    private boolean turningInPlace;
    private boolean intakeApproach;

    // Drive power, not inches per second.
    private static final double INTAKE_MAX_POWER = 0.22;
    private static final double INTAKE_STOP_DISTANCE = 0.5; // inches

    private String targetName = "None";
    private String status = "Manual drive";
    private boolean parking;
    private final ElapsedTime legTimer = new ElapsedTime();
    private turretSubsystem turret;
    private shooterSubsystem shooter;

    private static final turretSubsystem.Alliance ALLIANCE =
            turretSubsystem.Alliance.BLUE;

    private boolean intakeToggle = false;
    private boolean outtakeToggle = false;
    private boolean autoAimEnabled = false;

    private boolean lastRightTrigger = false;
    private boolean lastLeftTrigger = false;
    private boolean lastLeftBumper = false;
    private boolean lastFusionToggle = false;

    private boolean previousB = false;
    private boolean previousY = false;

    @Override
    public void runOpMode() {
        Hardware.resetInstance();
        Hardware robot = Hardware.getInstance(hardwareMap);

        try {
            // These classes must use compatible Pinpoint settings.
            follower = Constants.create(hardwareMap);
            turret = new turretSubsystem(robot);
            shooter = new shooterSubsystem(robot);

            rec = FlightRecorder.start("teleop");
            String startPoseText = String.format(Locale.US, "%s, %s, %s degrees",
                    parkPose.x(), parkPose.y(), Math.toDegrees(parkPose.heading()));

            Map<String, String> cfg = turretSubsystem.configSnapshot();
            cfg.put("opmode", getClass().getSimpleName());
            cfg.put("tune_version", turretSubsystem.TUNE_VERSION);
            cfg.put("fallback_pose", startPoseText);
            cfg.put("alliance", ALLIANCE.toString());
            rec.writeConfig(cfg);

            turret.setRecorder(rec);

            robot.enableManualBulkReads();
            telemetry.setMsTransmissionInterval(100);

            turret.setAlliance(ALLIANCE);
            turret.setAutoAimEnabled(autoAimEnabled);
            shooter.setTargetRpm(shooterSubsystem.COMPETITION_RPM);

            // Use a provisional pose during INIT. Load the saved pose on Play.
            follower.setPose(parkPose);

            rec.event(
                    "--- ODOMETRY INIT ---\n" + robot.getOdometryReport()
            );

            while (!isStarted() && !isStopRequested()) {
                robot.beginLoop();

                follower.update();

                telemetry.addLine("Robot initialized — keep stationary");
                telemetry.addData("Alliance", turret.getAlliance());
                telemetry.addData("Fallback pose", startPoseText);

                addPoseTelemetry(follower.pose());
                addControlsTelemetry();

                telemetry.update();
                idle();
            }

            if (isStopRequested()) {
                return;
            }

            Pose savedPose = OpModeStorage.takeAutonomousEndPose();
            if (!RoutePlanner.valid(savedPose)) savedPose = null;
            follower.setPose(savedPose != null ? savedPose : parkPose);
            follower.update();

            if (savedPose != null) {
                telemetry.addData("Pose from Auto", "X %.1f, Y %.1f, heading %.1f°",
                        savedPose.x(), savedPose.y(),
                        Math.toDegrees(savedPose.heading()));
            } else {
                telemetry.addLine("No saved Auto pose — using park pose");
            }
            telemetry.update();

            Pose actualStartPose = savedPose != null ? savedPose : parkPose;
            rec.event(String.format(Locale.US, "START_POSE source=%s x=%.2f y=%.2f heading=%.2f degrees",
                    savedPose != null ? "autonomous" : "parking fallback",
                    actualStartPose.x(), actualStartPose.y(), Math.toDegrees(actualStartPose.heading())));

            lastRightTrigger = gamepad1.right_trigger > 0.5;
            lastLeftTrigger = gamepad1.left_trigger > 0.5;
            lastLeftBumper = gamepad1.left_bumper;
            lastFusionToggle = gamepad1.dpad_up;

            previousB = gamepad1.b;
            previousY = gamepad1.y;

            rec.event(
                    "OPMODE_START tune=" + turretSubsystem.TUNE_VERSION
                            + " alliance=" + ALLIANCE
            );

            ElapsedTime loopTimer = new ElapsedTime();
            loopTimer.reset();

            while (opModeIsActive()) {
                robot.beginLoop();

                double dtSeconds = loopTimer.seconds();
                loopTimer.reset();

                // Pedro joystick signs from your flower TeleOp.
                double forward = -gamepad1.left_stick_y;
                double lateral = -gamepad1.left_stick_x;
                double turn = -gamepad1.right_stick_x;

                // Intake toggle.
                boolean rightTrigger = gamepad1.right_trigger > 0.5;

                if (rightTrigger && !lastRightTrigger) {
                    intakeToggle = !intakeToggle;
                }

                lastRightTrigger = rightTrigger;

                // Shooter toggle.
                boolean leftTrigger = gamepad1.left_trigger > 0.5;

                if (leftTrigger && !lastLeftTrigger) {
                    outtakeToggle = !outtakeToggle;
                }

                lastLeftTrigger = leftTrigger;

                // Reverse intake takes priority.
                if (gamepad1.right_bumper) {
                    robot.intake.setPower(-1);
                } else {
                    robot.intake.setPower(intakeToggle ? 1 : 0);
                }

                shooter.setShooterEnabled(outtakeToggle);
                shooter.update(dtSeconds);

                // Transfer remains on A.
                boolean transferFeeding = gamepad1.a;

                robot.transfer.setPower(
                        transferFeeding
                                ? shooterSubsystem.TRANSFER_POWER
                                : 0
                );

                // Auto/manual turret toggle.
                boolean leftBumper = gamepad1.left_bumper;

                if (leftBumper && !lastLeftBumper) {
                    autoAimEnabled = !autoAimEnabled;
                }

                lastLeftBumper = leftBumper;
                turret.setAutoAimEnabled(autoAimEnabled);

                // Odometry fusion toggle.
                if (gamepad1.dpad_up && !lastFusionToggle) {
                    turretSubsystem.ODOMETRY_FUSION_ENABLED =
                            !turretSubsystem.ODOMETRY_FUSION_ENABLED;

                    rec.event(
                            "FUSION_TOGGLE enabled="
                                    + turretSubsystem.ODOMETRY_FUSION_ENABLED
                    );
                }

                lastFusionToggle = gamepad1.dpad_up;

                double manualTurretCommand =
                        (gamepad1.dpad_right ? 1.0 : 0.0)
                                - (gamepad1.dpad_left ? 1.0 : 0.0);

                turret.setManualPower(manualTurretCommand * 0.25);

                // Navigation buttons.
                boolean bPressed = gamepad1.b && !previousB;
                previousB = gamepad1.b;

                boolean yPressed = gamepad1.y && !previousY;
                previousY = gamepad1.y;

                follower.update();
                forward = deadzone(forward);
                lateral = deadzone(lateral);
                turn = deadzone(turn);
                boolean sticksMoved = forward != 0 || lateral != 0 || turn != 0;
                if (route != null) {
                    if (bPressed || sticksMoved) endRoute("Cancelled by driver");
                    else updateRoute();
                } else if (!sticksMoved) {
                    if (yPressed) choosePark();
                    else if (bPressed) chooseFlower();
                }
                if (route == null) follower.manual(forward, lateral, turn);
                Pose robotPose = follower.pose();

                // Retains the turret's existing odometry update.
                turret.update(dtSeconds);

                // Flight recorder.
                turret.logTo(rec);
                rec.put("op_dt_ms", dtSeconds * 1000.0);
                rec.put("in_forward", forward);
                rec.put("in_lateral", lateral);
                rec.put("in_turn", turn);
                rec.put("in_autoaim", autoAimEnabled);
                rec.put("in_dpad_manual", manualTurretCommand);
                rec.put("in_intake_on", intakeToggle);
                rec.put("in_outtake_on", outtakeToggle);
                rec.put("shoot_target_rpm", shooter.getTargetRpm());
                rec.put("shoot_actual_rpm", shooter.getActualRpm());
                rec.put("shoot_at_speed", shooter.isAtSpeed());
                rec.put("navigating", route != null);
                rec.put("going_to_park", parking);
                rec.endRow();

                telemetry.addData("Drive mode", route == null ? "MANUAL" : "ROUTE");
                telemetry.addData("Follower busy", follower.isBusy());
                telemetry.addData("Selected target", targetName);
                telemetry.addData("Route status", status);
                telemetry.addData("Waypoint", "%d / %d",
                        route == null ? 0 : waypointIndex + 1, route == null ? 0 : route.size());
                telemetry.addData("Inside structure", RoutePlanner.insideStructure(robotPose));

                Pose navigationTarget = route == null ? null : route.get(waypointIndex);
                if (navigationTarget != null) {
                    telemetry.addData(
                            "Target pose",
                            "x=%.1f y=%.1f heading=%.1f",
                            navigationTarget.x(),
                            navigationTarget.y(),
                            Math.toDegrees(navigationTarget.heading())
                    );

                    if (RoutePlanner.valid(robotPose)) {
                        telemetry.addData(
                                "Target distance (cm)",
                                "%.1f",
                                RoutePlanner.distance(robotPose, navigationTarget) * 2.54
                        );
                    }
                }

                addPoseTelemetry(robotPose);

                telemetry.addData(
                        "Turret mode",
                        autoAimEnabled ? "AUTO-AIM" : "MANUAL"
                );
                telemetry.addData(
                        "Target visible",
                        turret.hasTarget()
                                ? "YES (ID: " + turret.getSelectedTagId() + ")"
                                : "NO"
                );
                telemetry.addData(
                        "Alliance / CELL",
                        "%s / %s",
                        turret.getAlliance(),
                        turret.getSelectedClusterName()
                );
                telemetry.addData(
                        "CELL Roll",
                        Double.isFinite(turret.getSelectedClusterRollDeg())
                                ? String.format(
                                "%.1f deg (UP)",
                                turret.getSelectedClusterRollDeg()
                        )
                                : "no scorable CELL"
                );
                telemetry.addData(
                        "Prediction Lead",
                        "%.2f deg",
                        turret.getPanLeadDeg()
                );
                telemetry.addData(
                        "Aim ready?",
                        turret.isAimReady() ? "READY" : "ALIGNING"
                );
                telemetry.addData(
                        "Intake toggle",
                        intakeToggle ? "ON" : "OFF"
                );
                telemetry.addData(
                        "Shooter RPM",
                        "target=%.0f actual=%.0f %s",
                        shooter.getTargetRpm(),
                        shooter.getActualRpm(),
                        !outtakeToggle
                                ? "OFF"
                                : shooter.isAtSpeed()
                                  ? "READY"
                                  : "SPINNING UP"
                );
                telemetry.addData(
                        "Transfer",
                        transferFeeding ? "FEEDING (A)" : "OFF"
                );
                telemetry.addData(
                        "Fusion",
                        turretSubsystem.ODOMETRY_FUSION_ENABLED
                                ? "ON"
                                : "OFF (vision only)"
                );
                telemetry.addData(
                        "Ready after stop (ms)",
                        "%.0f",
                        turret.getReadyAfterStopMs()
                );
                telemetry.addData("Log", rec.getStatus());

                addControlsTelemetry();
                telemetry.update();
            }
        } finally {
            if (follower != null) follower.stop();
            robot.lf.setPower(0);
            robot.lb.setPower(0);
            robot.rf.setPower(0);
            robot.rb.setPower(0);
            robot.intake.setPower(0);
            robot.transfer.setPower(0);

            try {
                if (turret != null) {
                    turret.stop();
                }
            } finally {
                try {
                    if (shooter != null) {
                        shooter.stop();
                    }
                } finally {
                    if (rec != null) {
                        rec.close();
                    }
                }
            }
        }
    }

    private void addPoseTelemetry(Pose pose) {
        if (RoutePlanner.valid(pose)) {
            telemetry.addData(
                    "Robot pose",
                    "x=%.1f y=%.1f heading=%.1f",
                    pose.x(),
                    pose.y(),
                    Math.toDegrees(pose.heading())
            );
        } else {
            telemetry.addLine("Invalid robot pose");
        }
    }

    private void addControlsTelemetry() {
        telemetry.addLine("=== GAMEPAD 1 ===");
        telemetry.addLine("Left stick: drive | Right stick: turn");
        telemetry.addLine("RT tap: intake | RB hold: reverse intake");
        telemetry.addLine("LT tap: flywheel | A hold: transfer");
        telemetry.addLine("LB tap: auto/manual turret");
        telemetry.addLine("D-pad L/R: manual turret | Up: fusion");
        telemetry.addLine("B: nearest flower / cancel | Y: park | sticks: take over");
    }

    private void choosePark() {
        Pose current = follower.pose();
        if (RoutePlanner.valid(current) && atWaypoint(current, parkPose)) {
            status = "Already parked";
            return;
        }
        Pose approach = pf.of(parkPose.x() + 18, parkPose.y(), 0);
        route = RoutePlanner.planVia(current, approach, parkPose);
        if (route == null) {
            status = "No clear park route";
            return;
        }
        targetName = "Park";
        parking = true;
        waypointIndex = 0;
        startNextLeg();
    }

    private List<Pose> intakeRoute(Pose current, Pose flower) {
        final double approachDistance = 8.0; // inches; tune on the real robot
        double h = flower.heading();          // Pedro returns radians

        // Put the lineup point behind the flower target, facing the flower.
        Pose lineup = new Pose(
                flower.x() - approachDistance * Math.cos(h),
                flower.y() - approachDistance * Math.sin(h),
                h
        );

        if (!RoutePlanner.segmentClear(lineup, flower)) return null;

        // If we're already lined up inside the final 8 inches,
        // drive forward from here instead of backing up first.
        double dx = flower.x() - current.x();
        double dy = flower.y() - current.y();
        double forward = dx * Math.cos(h) + dy * Math.sin(h);
        double sideways = -dx * Math.sin(h) + dy * Math.cos(h);
        double headingError = Math.abs(
                RoutePlanner.angleDifference(current.heading(), h)
        );

        if (forward >= 0 && forward <= approachDistance
                && Math.abs(sideways) <= 0.5
                && headingError <= Math.toRadians(3)
                && RoutePlanner.segmentClear(current, flower)) {
            return java.util.Collections.singletonList(flower);
        }

        // Find a clear route to the lineup point, including its heading.
        List<Pose> toLineup = RoutePlanner.shortestRoute(current, lineup);
        if (toLineup == null) return null;

        // Copy first: shortestRoute can return an unmodifiable list.
        List<Pose> result = new java.util.ArrayList<>(toLineup);
        result.add(flower);
        return result;
    }
    private void chooseFlower() {
        Pose current = follower.pose();
        targetName = "None";

        if (!RoutePlanner.poseClear(current)) {
            status = "Start too close to a wall or mapped bar";
            return;
        }

        List<Pose> bestRoute = null;
        double bestLength = Double.POSITIVE_INFINITY;
        int bestFlower = -1;

        for (int i = 0; i < flowers.length; i++) {
            if (RoutePlanner.insideStructure(current) && i != 1 && i != 3) continue;
            List<Pose> candidate = intakeRoute(current, flowers[i]);
            if (candidate == null) continue;

            double length = RoutePlanner.length(current, candidate);
            if (length < bestLength) {
                bestLength = length;
                bestRoute = candidate;
                bestFlower = i;
            }
        }

        if (bestRoute == null) {
            status = "No clear route to a flower";
            return;
        }

        route = bestRoute;
        parking = false;
        targetName = flowerNames[bestFlower];
        waypointIndex = 0;
        startNextLeg();
    }

    private void startNextLeg() {
        Pose current = follower.pose();
        Pose next = route.get(waypointIndex);

        // Check again from the measured position. A robot may end a
        // previous leg slightly away from its planned waypoint.
        if (!RoutePlanner.segmentClear(current, next)) {
            endRoute("Next leg blocked from measured pose");
            return;
        }

        legTimer.reset();
        intakeApproach = !parking && waypointIndex == route.size() - 1;

        if (intakeApproach) {
            follower.stop(); // Release the previous path before taking manual control.
            turningInPlace = false;
            status = "Slow intake approach to " + targetName;
            updateIntakeApproach(current, next);
            return;
        }

        if (RoutePlanner.distance(current, next) < 0.1) {
            if (atWaypoint(current, next)) {
                finishLeg();
                return;
            }

            // Same position, different heading: do not build a zero-length line.
            turningInPlace = true;
            follower.hold(next);
            status = "Turning toward " + targetName;
        } else {
            turningInPlace = false;
            follower.follow(line(current, next).linear(current, next));
            status = route.size() == 1
                    ? "Driving directly to " + targetName
                    : "Following detour to " + targetName;
        }
    }

    private void updateRoute() {
        Pose next = route.get(waypointIndex);
        Pose current = follower.pose();

        if (!RoutePlanner.segmentClear(current, next) || legTimer.seconds() > 10) {
            endRoute("Leg blocked or timed out; reposition manually");
            return;
        }
        if (intakeApproach) {
            updateIntakeApproach(current, next);
            return;
        }

        if (turningInPlace) {
            if (atWaypoint(current, next)) finishLeg();
            return;
        }

        if (!parking && waypointIndex == route.size() - 2) {
            Pose flower = route.get(waypointIndex + 1);
            double h = flower.heading();

            double dx = next.x() - current.x();
            double dy = next.y() - current.y();
            double sidewaysError = -dx * Math.sin(h) + dy * Math.cos(h);
            double headingError = Math.abs(
                    RoutePlanner.angleDifference(current.heading(), h)
            );

            if (RoutePlanner.distance(current, next) <= 1.0
                    && Math.abs(sidewaysError) <= 0.5
                    && headingError <= Math.toRadians(3)
                    && RoutePlanner.segmentClear(current, flower)) {
                finishLeg(); // Starts the slow forward approach immediately.
                return;
            }
        }

        if (!parking && waypointIndex < route.size() - 2) {
            Pose nextWaypoint = route.get(waypointIndex + 1);

            if (RoutePlanner.distance(current, next) <= 3.0
                    && RoutePlanner.segmentClear(current, nextWaypoint)) {
                finishLeg();
                return;
            }
        }

        if (follower.isBusy()) return;

        // "Not busy" alone doesn't prove we actually reached the target.
        if (!atWaypoint(current, next)) {
            endRoute("Stopped short of waypoint " + (waypointIndex + 1));
            return;
        }

        finishLeg();
    }

    private void updateIntakeApproach(Pose current, Pose target) {
        double dx = target.x() - current.x();
        double dy = target.y() - current.y();
        double h = target.heading();

        // Distance remaining straight ahead and error across the intake opening.
        double ahead = dx * Math.cos(h) + dy * Math.sin(h);
        double sideways = -dx * Math.sin(h) + dy * Math.cos(h);
        double headingError = RoutePlanner.angleDifference(current.heading(), h);

        // Don't sweep sideways or turn into the flower if alignment was lost.
        if (Math.abs(sideways) > 1.0 || Math.abs(headingError) > Math.toRadians(5)) {
            endRoute("Intake not lined up; reposition and press B");
            return;
        }

        if (ahead <= INTAKE_STOP_DISTANCE) {
            finishLeg();
            return;
        }

        // Ease from 22% power to rest over the last four inches.
        double forwardPower = INTAKE_MAX_POWER * Math.min(1.0, ahead / 4.0);
        follower.manual(forwardPower, 0, 0);
    }
    private void finishLeg() {
        waypointIndex++;
        if (waypointIndex >= route.size()) {
            endRoute(parking ? "Parked" : "Arrived at " + targetName + " flower");
        } else {
            startNextLeg();
        }
    }

    private boolean atWaypoint(Pose current, Pose target) {
        return RoutePlanner.distance(current, target) <= POSITION_TOLERANCE
                && Math.abs(RoutePlanner.angleDifference(
                current.heading(), target.heading())) <= HEADING_TOLERANCE;
    }

    private void endRoute(String message) {
        follower.stop();
        if (rec != null) rec.event(message);
        route = null;
        parking = false;
        intakeApproach = false;
        turningInPlace = false;
        status = message;
    }

    private double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }
}
