//package org.firstinspires.ftc.teamcode.opmodes.testing;
//
//import com.qualcomm.hardware.limelightvision.LLResult;
//import com.qualcomm.hardware.limelightvision.LLResultTypes;
//import com.qualcomm.hardware.limelightvision.LLStatus;
//import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.util.ElapsedTime;
//
//import org.firstinspires.ftc.teamcode.hardware.Hardware;
//import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
//import org.firstinspires.ftc.teamcode.subsystems.shooterSubsystem;
//import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;
//
//import java.util.ArrayList;
//import java.util.Comparator;
//import java.util.List;
//import java.util.Locale;
//import java.util.Map;
//
///**
// * Standalone shot rig for measuring where the pollen actually goes.
// *
// * It does NOT touch teleop, the turret controller, or any competition OpMode.
// * It aims nothing, moves nothing and only drives the outtake and transfer.
// *
// * Press A and the OpMode:
// *   1. switches the Limelight to the POLLEN (colour) pipeline,
// *   2. waits for a frame that actually reports that pipeline,
// *   3. waits PRE_ROLL_MS, then runs the transfer for FEED_MS,
// *   4. keeps capturing for TAIL_MS while the pollen flies and lands,
// *   5. switches back to the AprilTag pipeline.
// *
// * Three things are refused or reported rather than silently producing bad data:
// *   - pressing A before the flywheel is at speed (that alone lands shots low),
// *   - the pipeline failing to switch (nothing to measure),
// *   - the target RPM not following the distance table like teleop does.
// *
// * A refused press is written to the events log with REFUSED, so a session with
// * no bursts is explainable instead of mysterious.
// */
//@TeleOp(name = "Pollen Flight Capture", group = "Testing")
//public class PollenFlightCapture extends LinearOpMode {
//
//    // ------------------------------------------------------------------ setup
//    /** The pipeline turretSubsystem uses for AprilTags. Do not change. */
//    private static final int TAG_PIPELINE = turretSubsystem.APRILTAG_PIPELINE;
//
//    /** Slot holding PollenTracker (confirmed: pane 6 in the Limelight UI). */
//    private static final int POLLEN_PIPELINE = 6;
//
//    private static final double PRE_ROLL_MS = 120.0;
//    private static final double FEED_MS = 260.0;
//    private static final double TAIL_MS = 900.0;
//    private static final double SWITCH_TIMEOUT_MS = 1500.0;
//    private static final int POLL_HZ = 250;
//
//    private static final double TRANSFER_POWER = 1.0;
//    private static final double RPM_STEP = 50.0;
//    private static final int LOG_BLOBS = 3;
//    private static final double BURST_TELEMETRY_MS = 120.0;
//
//    private enum Phase { IDLE, BURST }
//
//    @Override
//    public void runOpMode() {
//        Hardware.resetInstance();
//        Hardware robot = Hardware.getInstance(hardwareMap);
//        shooterSubsystem shooter = new shooterSubsystem(robot);
//        turretSubsystem turret = new turretSubsystem(robot);
//
//        FlightRecorder rec = FlightRecorder.start("pollen_flight");
//        Map<String, String> cfg = turretSubsystem.configSnapshot();
//        cfg.put("opmode", "PollenFlightCapture");
//        cfg.put("tune_version", turretSubsystem.TUNE_VERSION);
//        cfg.put("pollen_pipeline", String.valueOf(POLLEN_PIPELINE));
//        cfg.put("tag_pipeline", String.valueOf(TAG_PIPELINE));
//        cfg.put("pre_roll_ms", String.valueOf(PRE_ROLL_MS));
//        cfg.put("feed_ms", String.valueOf(FEED_MS));
//        cfg.put("tail_ms", String.valueOf(TAIL_MS));
//        cfg.put("transfer_power", String.valueOf(TRANSFER_POWER));
//        rec.writeConfig(cfg);
//
//        robot.limelight.setPollRateHz(POLL_HZ);
//        robot.limelight.start();
//        boolean tagOk = robot.limelight.pipelineSwitch(TAG_PIPELINE);
//
//        LLStatus status = robot.limelight.getStatus();
//        rec.event("LIMELIGHT fps=" + status.getFps()
//                + " pipelineIndex=" + status.getPipelineIndex()
//                + " pipelineType=" + status.getPipelineType()
//                + " tagSwitchOk=" + tagOk);
//
//        double rpmOffset = 0.0;
//        boolean shooterOn = false;
//        boolean bursting = false;
//        boolean transferOn = false;
//        boolean lastA = false;
//        boolean lastDpadUp = false;
//        boolean lastDpadDown = false;
//        boolean lastLeftTrigger = false;
//
//        double burstStartMs = 0;
//        double confirmedAtMs = -1;
//        double preShotRangeIn = Double.NaN;
//        double baseRpm = shooterSubsystem.COMPETITION_RPM;
//        double lastFrameTs = Double.NaN;
//        long frameCount = 0;
//        long burstFrames = 0;
//        String refuseReason = "";
//
//        ElapsedTime clock = new ElapsedTime();
//        ElapsedTime loopTimer = new ElapsedTime();
//        ElapsedTime telemetryTimer = new ElapsedTime();
//
//        if (POLLEN_PIPELINE == TAG_PIPELINE) {
//            telemetry.addLine("CONFIG ERROR: pollen pipeline == tag pipeline " + TAG_PIPELINE);
//        }
//        telemetry.addLine("Pollen Flight Capture");
//        telemetry.addLine("A: fire one pollen and capture | LT: toggle shooter");
//        telemetry.addLine("D-pad up/down: RPM trim +/-" + (int) RPM_STEP);
//        telemetry.addLine("RPM follows the distance table, like teleop.");
//        telemetry.addLine("Pollen pipeline slot: " + POLLEN_PIPELINE);
//        telemetry.addLine("Robot must be still and aimed at the hive by hand.");
//        telemetry.update();
//
//        waitForStart();
//        rec.event("START pollenPipeline=" + POLLEN_PIPELINE);
//
//        while (opModeIsActive()) {
//            double nowMs = clock.milliseconds();
//            double dt = loopTimer.seconds();
//            loopTimer.reset();
//
//            // ---- input
//            boolean leftTrigger = gamepad1.left_trigger > 0.5;
//            if (leftTrigger && !lastLeftTrigger) {
//                shooterOn = !shooterOn;
//                rec.event("SHOOTER " + (shooterOn ? "ON" : "OFF"));
//            }
//            lastLeftTrigger = leftTrigger;
//
//            if (gamepad1.dpad_up && !lastDpadUp) {
//                rpmOffset += RPM_STEP;
//                rec.event("RPM_OFFSET " + rpmOffset);
//            }
//            lastDpadUp = gamepad1.dpad_up;
//            if (gamepad1.dpad_down && !lastDpadDown) {
//                rpmOffset -= RPM_STEP;
//                rec.event("RPM_OFFSET " + rpmOffset);
//            }
//            lastDpadDown = gamepad1.dpad_down;
//
//            // ---- target RPM: same source as teleop, plus a manual trim
//            if (!bursting) {
//                if (turret.hasDistance()) {
//                    baseRpm = shooter.rpmForDistance(turret.getShooterDistanceIn());
//                } else {
//                    baseRpm = shooterSubsystem.COMPETITION_RPM;
//                }
//                shooter.setTargetRpm(baseRpm + rpmOffset);
//            }
//
//            // ---- start a burst, but only with a clean setup
//            boolean a = gamepad1.a;
//            if (a && !lastA && !bursting) {
//                if (!shooterOn) {
//                    refuseReason = "SHOOTER OFF";
//                    rec.event("REFUSED shooter off");
//                } else if (!shooter.isAtSpeed()) {
//                    double err = shooter.getTargetRpm() - shooter.getActualRpm();
//                    refuseReason = String.format(Locale.US, "NOT AT SPEED (%.0f rpm off)", err);
//                    rec.event("REFUSED not at speed err=" + err);
//                } else {
//                    refuseReason = "";
//                    bursting = true;
//                    burstStartMs = nowMs;
//                    confirmedAtMs = -1;
//                    burstFrames = 0;
//                    lastFrameTs = Double.NaN;
//                    preShotRangeIn = turret.hasDistance()
//                            ? turret.getShooterDistanceIn() : Double.NaN;
//                    boolean ok = robot.limelight.pipelineSwitch(POLLEN_PIPELINE);
//                    rec.event("BURST_START pre_range_in=" + preShotRangeIn
//                            + " target_rpm=" + shooter.getTargetRpm()
//                            + " switch_ok=" + ok);
//                }
//            }
//            lastA = a;
//
//            // ---- vision first, so the phase decision below can use this frame
//            LLResult result = robot.limelight.getLatestResult();
//            boolean newFrame = false;
//            double frameTs = Double.NaN;
//            int blobs = 0;
//            int pipelineNow = -1;
//            List<LLResultTypes.ColorResult> sorted = null;
//            double tagTx = Double.NaN, tagTy = Double.NaN, tagArea = Double.NaN;
//            int tagId = -1;
//
//            if (result != null) {
//                pipelineNow = result.getPipelineIndex();
//                if (result.getStaleness() >= 0) {
//                    frameTs = result.getTimestamp();
//                    if (Double.isNaN(lastFrameTs) || frameTs != lastFrameTs) {
//                        newFrame = true;
//                        lastFrameTs = frameTs;
//                        frameCount++;
//                        if (bursting) burstFrames++;
//                        if (pipelineNow == POLLEN_PIPELINE) {
//                            List<LLResultTypes.ColorResult> raw = result.getColorResults();
//                            if (raw != null && !raw.isEmpty()) {
//                                sorted = new ArrayList<>(raw);
//                                sorted.sort(Comparator.comparingDouble(
//                                        LLResultTypes.ColorResult::getTargetArea)
//                                        .reversed());
//                                blobs = sorted.size();
//                            }
//                        } else {
//                            List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
//                            if (tags != null && !tags.isEmpty()) {
//                                LLResultTypes.FiducialResult tag = tags.get(0);
//                                tagTx = tag.getTargetXDegrees();
//                                tagTy = tag.getTargetYDegrees();
//                                tagArea = tag.getTargetArea();
//                                tagId = tag.getFiducialId();
//                            }
//                        }
//                    }
//                }
//            }
//
//            // ---- burst timing, anchored on a CONFIRMED colour-pipeline frame
//            Phase phase = Phase.IDLE;
//            if (bursting) {
//                if (confirmedAtMs < 0 && newFrame && pipelineNow == POLLEN_PIPELINE) {
//                    confirmedAtMs = nowMs;
//                    rec.event("PIPELINE_CONFIRMED after "
//                            + (long) (nowMs - burstStartMs) + " ms");
//                }
//                if (confirmedAtMs < 0) {
//                    if (nowMs - burstStartMs > SWITCH_TIMEOUT_MS) {
//                        bursting = false;
//                        rec.event("BURST_ABORT pipeline never switched to "
//                                + POLLEN_PIPELINE
//                                + " - check RULES: pipeline switching allowed");
//                        robot.limelight.pipelineSwitch(TAG_PIPELINE);
//                    }
//                    phase = Phase.BURST;
//                } else {
//                    double b = nowMs - confirmedAtMs;
//                    if (b < PRE_ROLL_MS) {
//                        phase = Phase.BURST;
//                    } else if (b < PRE_ROLL_MS + FEED_MS) {
//                        phase = Phase.BURST;
//                        transferOn = true;
//                    } else if (b < PRE_ROLL_MS + FEED_MS + TAIL_MS) {
//                        phase = Phase.BURST;
//                    } else {
//                        bursting = false;
//                        rec.event("BURST_END frames=" + burstFrames
//                                + " duration_ms=" + (long) b);
//                        robot.limelight.pipelineSwitch(TAG_PIPELINE);
//                    }
//                }
//            }
//
//            robot.transfer.setPower(transferOn ? TRANSFER_POWER : 0.0);
//
//            if (shooterOn) {
//                shooter.setShooterEnabled(true);
//                shooter.update(dt);
//            } else {
//                shooter.setShooterEnabled(false);
//            }
//
//            // The turret never moves here; update() with auto-aim off still
//            // produces the tag range and the distance-table RPM.
//            if (!bursting) {
//                turret.update(dt, false, 0.0);
//            }
//
//            // ---- flight recorder row. Every key is written every loop: the
//            // recorder drops any column first seen after the header row.
//            rec.put("cap_phase", phase == Phase.BURST ? 1.0 : 0.0);
//            rec.put("cap_transfer", transferOn);
//            rec.put("cap_new_frame", newFrame);
//            rec.put("cap_frame_ts", frameTs);
//            rec.put("cap_frames_total", frameCount);
//            rec.put("cap_burst_frames", burstFrames);
//            rec.put("cap_pipeline", pipelineNow);
//            rec.put("cap_confirmed", confirmedAtMs >= 0);
//            rec.put("cap_blobs", blobs);
//            rec.put("cap_tag_id", tagId);
//            rec.put("cap_tag_tx", tagTx);
//            rec.put("cap_tag_ty", tagTy);
//            rec.put("cap_tag_ta", tagArea);
//            rec.put("cap_pre_range_in", preShotRangeIn);
//            rec.put("cap_base_rpm", baseRpm);
//            rec.put("cap_rpm_offset", rpmOffset);
//
//            for (int i = 0; i < LOG_BLOBS; i++) {
//                int n = i + 1;
//                if (sorted != null && i < sorted.size()) {
//                    LLResultTypes.ColorResult c = sorted.get(i);
//                    rec.put("p" + n + "_tx", c.getTargetXDegrees());
//                    rec.put("p" + n + "_ty", c.getTargetYDegrees());
//                    rec.put("p" + n + "_ta", c.getTargetArea());
//                    rec.put("p" + n + "_px", c.getTargetXPixels());
//                    rec.put("p" + n + "_py", c.getTargetYPixels());
//                } else {
//                    rec.put("p" + n + "_tx", Double.NaN);
//                    rec.put("p" + n + "_ty", Double.NaN);
//                    rec.put("p" + n + "_ta", Double.NaN);
//                    rec.put("p" + n + "_px", Double.NaN);
//                    rec.put("p" + n + "_py", Double.NaN);
//                }
//            }
//
//            rec.put("shoot_target_rpm", shooter.getTargetRpm());
//            rec.put("shoot_actual_rpm", shooter.getActualRpm());
//            rec.put("shoot_at_speed", shooter.isAtSpeed());
//            rec.put("transfer_actual_rpm", robot.transfer.getVelocity() * 60.0 / 28.0);
//            rec.put("tur_ticks", robot.getTurretRawEncoderTicks());
//            rec.put("cap_dt_ms", dt * 1000.0);
//            rec.endRow();
//
//            // ---- telemetry. Cheap while idle, throttled during a burst so the
//            // capture loop keeps up with the camera.
//            boolean draw = !bursting || telemetryTimer.milliseconds() >= BURST_TELEMETRY_MS;
//            if (draw) {
//                telemetryTimer.reset();
//                if (phase == Phase.BURST) {
//                    telemetry.addData("BURST", confirmedAtMs < 0
//                            ? "waiting for pipeline " + POLLEN_PIPELINE
//                            : "frames=" + burstFrames + " blobs=" + blobs);
//                    if (sorted != null && !sorted.isEmpty()) {
//                        LLResultTypes.ColorResult c = sorted.get(0);
//                        telemetry.addData("Pollen", String.format(Locale.US,
//                                "tx=%.2f ty=%.2f ta=%.3f%%", c.getTargetXDegrees(),
//                                c.getTargetYDegrees(), c.getTargetArea()));
//                    }
//                } else {
//                    telemetry.addData("Ready", shooterOn
//                            ? (shooter.isAtSpeed() ? "AT SPEED - press A" : "SPINNING UP")
//                            : "shooter off (LT)");
//                    telemetry.addData("Target RPM", "%.0f (base %.0f %+.0f)",
//                            shooter.getTargetRpm(), baseRpm, rpmOffset);
//                    telemetry.addData("Actual RPM", "%.0f", shooter.getActualRpm());
//                    telemetry.addData("Hive Range", turret.hasDistance()
//                            ? String.format(Locale.US, "%.1f in", turret.getShooterDistanceIn())
//                            : "NO TAG");
//                    telemetry.addData("Visible Tags", "%s", turret.getVisibleTagIds());
//                    telemetry.addData("Last refusal", refuseReason.isEmpty() ? "-" : refuseReason);
//                }
//                telemetry.addData("Recorder", rec.getStatus());
//                telemetry.update();
//            }
//        }
//
//        robot.limelight.pipelineSwitch(TAG_PIPELINE);
//        shooter.stop();
//        robot.transfer.setPower(0);
//        turret.stop();
//        rec.close();
//    }
//}
