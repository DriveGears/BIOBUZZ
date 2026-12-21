package org.firstinspires.ftc.teamcode.opmodes.testing;

import java.util.LinkedHashMap;
import java.util.Map;

public final class SoloShotPlan {
    public static final double END_TOLERANCE_IN = 1.0;
    public static final double REPEAT_ANCHOR_TOLERANCE_IN = 2.0;
    public static final double CROSS_TRACK_LIMIT_IN = 3.0;
    public static final double HEADING_LIMIT_DEG = 6.0;
    public static final double MAX_SPEED_IN_PER_S = 22.0;
    public static final double MAX_LOOP_SECONDS = 0.15;
    public static final double MAX_ODO_AGE_MS = 100.0;
    public static final double MIN_BATTERY_V = 10.5;
    public static final double MAX_WHEEL_POWER = 0.45;
    public static final double REVERSAL_PAUSE_S = 0.4;
    public static final double SETTLE_TIMEOUT_S = 3.0;
    public static final double STALL_TIMEOUT_S = 1.5;
    public static final double MIN_REQUESTED_SPEED_IN_PER_S = 6.0;
    public static final double MAX_REQUESTED_SPEED_IN_PER_S = 15.0;
    public static final double MIN_DISTANCE_IN = 6.0;
    public static final double MAX_DISTANCE_IN = 24.0;
    public static final int MAX_CYCLES = 3;
    public static final double STOPPED_SPEED_IN_PER_S = 1.0;
    public static final double STOPPED_HEADING_RATE_DEG_PER_S = 5.0;
    public static final double MAX_HEADING_RATE_DEG_PER_S = 45.0;
    public static final double FORWARD_FF = 0.020;
    public static final double FORWARD_VELOCITY_KP = 0.015;
    public static final double FORWARD_STATIC = 0.06;
    public static final double LEFT_FF = 0.035;
    public static final double LEFT_VELOCITY_KP = 0.020;
    public static final double LEFT_STATIC = 0.10;
    public static final double CROSS_TRACK_KP = 2.0;
    public static final double MAX_CROSS_TRACK_CORRECTION_IN_PER_S = 5.0;
    public static final double END_SPEED_KP = 2.0;
    public static final double HEADING_KP = 0.020;
    public static final double HEADING_KD = 0.002;
    public static final double MAX_AIM_ERROR_TICKS = 6.0;
    public static final double MAX_AIM_RATE_ERROR_TPS = 100.0;
    public static final double MAX_TARGET_AGE_MS = 120.0;
    public static final double MIN_FEED_RPM_FRACTION = 0.80;
    public static final double MAX_RANGE_IN = 230.0;

    public enum State { IDLE, RUNNING, PAUSED, DONE, ABORTED }
    public enum Pattern { FORWARD_BACK, LEFT_RIGHT, DIAGONAL }

    public static final class Input {
        public double nowS, dtS, xIn, yIn, headingRad, forwardVelocity, leftVelocity, headingRate;
        public double odometryAgeMs, batteryV, actualRpm = Double.NaN, targetRpm = Double.NaN;
        public double aimErrorTicks = Double.NaN, aimRateErrorTps = Double.NaN;
        public double targetAgeMs = Double.POSITIVE_INFINITY, rangeIn = Double.NaN;
        public boolean rangeFeedBlocked;
        public boolean poseValid, rateValid, deviceReady, recorderOk, configOk, requestStart, cancel;
        public boolean targetVisible, geometryValid, clamped, hardFault, rpmReady, shooterEnabled, autoAimEnabled;
        public int clusterId = -1;
        public Pattern pattern = Pattern.FORWARD_BACK;
        public double speedInPerS = 10.0, distanceIn = 24.0;
        public int cycles = 1;
    }

    public static final class Command {
        public final double forward, right, turn;

        Command(double forward, double right, double turn) {
            this.forward = forward;
            this.right = right;
            this.turn = turn;
        }

        public double[] wheelPowers() {
            double[] powers = {forward + right + turn, forward - right + turn,
                    forward - right - turn, forward + right - turn};
            double scale = 1.0;
            for (double power : powers) scale = Math.max(scale, Math.abs(power) / MAX_WHEEL_POWER);
            for (int index = 0; index < powers.length; index++) powers[index] /= scale;
            return powers;
        }
    }

    private State state = State.IDLE;
    private Pattern pattern = Pattern.FORWARD_BACK;
    private String reason = "Manual TeleOp; LB starts one out-and-back";
    private String feedReason = "A controls feeding";
    private int trial, leg, cycles;
    private double originX, originY, farX, farY, heading, length, speed;
    private double startX, startY, unitX, unitY, progress, crossTrack;
    private double legStartS, pauseStartS, lastProgressS, bestProgress;
    private double previousS, previousX, previousY;
    private boolean feedQualified, scriptedFeedHold, feedBlockedUntilRelease;
    private boolean anchorValid;

    public Command update(Input input) {
        if (isActive()) {
            String block = motionBlock(input);
            if (input.cancel || input.requestStart) return abort("Operator canceled path");
            if (block != null) return abort(block);
        } else {
            if (input.cancel) anchorValid = false;
            if (!input.requestStart || input.cancel) return stopped();
            String block = start(input);
            if (block != null) {
                reason = block;
                return stopped();
            }
        }
        measure(input);
        if (Math.abs(headingErrorDeg(input.headingRad)) > HEADING_LIMIT_DEG) return abort("Heading outside corridor");
        if (Math.abs(crossTrack) > CROSS_TRACK_LIMIT_IN || progress < -1 || progress > length + 2) {
            return abort("Outside path corridor / wrong direction");
        }
        if (state == State.PAUSED) {
            if (input.nowS - pauseStartS > SETTLE_TIMEOUT_S) return abort("Chassis did not settle before reversal");
            if (input.nowS - pauseStartS >= REVERSAL_PAUSE_S && isStopped(input)) {
                if (leg + 1 >= cycles * 2) {
                    state = State.DONE;
                    reason = "Out-and-back complete; manual drive available";
                } else {
                    leg++;
                    beginLeg(input.nowS);
                }
            }
            return stopped();
        }
        double targetX = (leg % 2 == 0) ? farX : originX;
        double targetY = (leg % 2 == 0) ? farY : originY;
        if (Math.hypot(input.xIn - targetX, input.yIn - targetY) <= END_TOLERANCE_IN) {
            state = State.PAUSED;
            pauseStartS = input.nowS;
            reason = "Stopping before reversal / completion";
            return stopped();
        }
        if (input.nowS - legStartS > Math.max(6.0, length / speed * 3.0)) return abort("Path leg timeout");
        if (progress > bestProgress + 0.5) {
            bestProgress = progress;
            lastProgressS = input.nowS;
        }
        if (input.nowS - lastProgressS > STALL_TIMEOUT_S) return abort("No path progress / drivetrain stalled");
        double desiredSpeed = Math.min(speed, Math.max(0, length - progress) * END_SPEED_KP);
        double correction = clamp(-crossTrack * CROSS_TRACK_KP,
                -MAX_CROSS_TRACK_CORRECTION_IN_PER_S, MAX_CROSS_TRACK_CORRECTION_IN_PER_S);
        double fieldVx = unitX * desiredSpeed - unitY * correction;
        double fieldVy = unitY * desiredSpeed + unitX * correction;
        double desiredForward = Math.cos(input.headingRad) * fieldVx + Math.sin(input.headingRad) * fieldVy;
        double desiredLeft = -Math.sin(input.headingRad) * fieldVx + Math.cos(input.headingRad) * fieldVy;
        double forward = FORWARD_FF * desiredForward
                + FORWARD_VELOCITY_KP * (desiredForward - input.forwardVelocity) + staticPower(desiredForward, FORWARD_STATIC);
        double left = LEFT_FF * desiredLeft
                + LEFT_VELOCITY_KP * (desiredLeft - input.leftVelocity) + staticPower(desiredLeft, LEFT_STATIC);
        double turn = -HEADING_KP * headingErrorDeg(input.headingRad) + HEADING_KD * input.headingRate;
        reason = "Path running; A feeds, LB or sticks cancel";
        return new Command(forward, -left, clamp(turn, -0.15, 0.15));
    }

    private String start(Input input) {
        String block = motionBlock(input);
        if (block != null) return block;
        if (input.pattern == null || !Double.isFinite(input.speedInPerS)
                || input.speedInPerS < MIN_REQUESTED_SPEED_IN_PER_S || input.speedInPerS > MAX_REQUESTED_SPEED_IN_PER_S
                || !Double.isFinite(input.distanceIn) || input.distanceIn < MIN_DISTANCE_IN || input.distanceIn > MAX_DISTANCE_IN
                || input.cycles < 1 || input.cycles > MAX_CYCLES) return "Invalid path settings: speed 6-15, distance 6-24, cycles 1-3";
        if (!isStopped(input)) return "Stop the chassis before pressing LB";
        double forward = input.pattern == Pattern.LEFT_RIGHT ? 0 : input.distanceIn;
        double left = input.pattern == Pattern.FORWARD_BACK ? 0 : input.distanceIn;
        boolean repeatAnchor = anchorValid && Math.hypot(input.xIn - originX, input.yIn - originY) <= REPEAT_ANCHOR_TOLERANCE_IN
                && Math.abs(headingErrorDeg(input.headingRad)) <= HEADING_LIMIT_DEG;
        double nextX = repeatAnchor ? originX : input.xIn;
        double nextY = repeatAnchor ? originY : input.yIn;
        double nextHeading = repeatAnchor ? heading : input.headingRad;
        double proposedX = nextX + Math.cos(nextHeading) * forward - Math.sin(nextHeading) * left;
        double proposedY = nextY + Math.sin(nextHeading) * forward + Math.cos(nextHeading) * left;
        if (!inField(proposedX, proposedY)) return "Planned endpoint outside field; choose a clear interior lane";
        originX = nextX;
        originY = nextY;
        farX = proposedX;
        farY = proposedY;
        heading = nextHeading;
        anchorValid = true;
        length = Math.hypot(farX - originX, farY - originY);
        pattern = input.pattern;
        speed = input.speedInPerS;
        cycles = input.cycles;
        leg = 0;
        trial++;
        state = State.RUNNING;
        feedQualified = false;
        previousS = input.nowS;
        previousX = input.xIn;
        previousY = input.yIn;
        beginLeg(input.nowS);
        return null;
    }

    private void beginLeg(double nowS) {
        boolean outward = leg % 2 == 0;
        startX = outward ? originX : farX;
        startY = outward ? originY : farY;
        unitX = (outward ? farX - originX : originX - farX) / length;
        unitY = (outward ? farY - originY : originY - farY) / length;
        progress = crossTrack = bestProgress = 0;
        legStartS = lastProgressS = nowS;
        state = State.RUNNING;
    }

    private String motionBlock(Input input) {
        if (!Double.isFinite(input.nowS) || !Double.isFinite(input.dtS) || input.dtS <= 0
                || input.dtS > MAX_LOOP_SECONDS) return "Loop timing invalid / stalled";
        if (!input.poseValid || !input.rateValid || !input.deviceReady
                || !Double.isFinite(input.xIn) || !Double.isFinite(input.yIn) || !Double.isFinite(input.headingRad)
                || !Double.isFinite(input.forwardVelocity) || !Double.isFinite(input.leftVelocity)
                || !Double.isFinite(input.headingRate) || !Double.isFinite(input.odometryAgeMs)
                || input.odometryAgeMs < 0 || input.odometryAgeMs > MAX_ODO_AGE_MS) return "Odometry unhealthy / stale";
        if (!inField(input.xIn, input.yIn)) return "Odometry outside field";
        if (!input.configOk) return "Path needs pose fusion OFF, odometry/prediction/velocity conversion ON";
        if (!input.recorderOk) return "Recorder unavailable";
        if (input.hardFault) return "Turret hard-limit fault";
        if (!Double.isFinite(input.batteryV) || input.batteryV < MIN_BATTERY_V) return "Low / unknown battery";
        if (Math.hypot(input.forwardVelocity, input.leftVelocity) > MAX_SPEED_IN_PER_S
                || Math.abs(input.headingRate) > MAX_HEADING_RATE_DEG_PER_S) return "Speed / turn rate exceeded test limit";
        if (isActive()) {
            double elapsed = input.nowS - previousS;
            if (elapsed <= 0 || elapsed > MAX_LOOP_SECONDS) return "Trial clock discontinuity";
            if (Math.hypot(input.xIn - previousX, input.yIn - previousY) > 1.0 + MAX_SPEED_IN_PER_S * elapsed) {
                return "Odometry jumped during path";
            }
        }
        previousS = input.nowS;
        previousX = input.xIn;
        previousY = input.yIn;
        return null;
    }

    public boolean updateFeed(Input input, boolean requested, boolean onAim) {
        if (!requested) {
            feedQualified = scriptedFeedHold = feedBlockedUntilRelease = false;
            feedReason = "A controls feeding";
            return false;
        }
        scriptedFeedHold |= isActive();
        if (feedBlockedUntilRelease) {
            feedReason = "Path canceled: release A before feeding again";
            return false;
        }
        if (input.rangeFeedBlocked) {
            feedQualified = false;
            feedReason = "Odometry range invalid / settling";
            return false;
        }
        if (!input.shooterEnabled || input.hardFault || (input.autoAimEnabled && input.clamped)
                || !Double.isFinite(input.actualRpm) || !Double.isFinite(input.targetRpm)
                || input.targetRpm <= 0 || input.actualRpm < input.targetRpm * MIN_FEED_RPM_FRACTION) {
            feedQualified = false;
            feedReason = "Flywheel disabled / turret fault / unreachable aim";
            return false;
        }
        if (scriptedFeedHold) {
            String block = shotBlock(input, !feedQualified);
            if (block != null) {
                feedQualified = false;
                feedReason = block;
                return false;
            }
            if (onAim) feedQualified = true;
        }
        feedReason = onAim ? "Feeding (A)" : "Paused by normal turret bump gate";
        return onAim;
    }

    public static String shotBlock(Input input, boolean requireReady) {
        if (input.rangeFeedBlocked) return "Odometry range invalid / settling";
        if (!input.shooterEnabled) return "Flywheel disabled";
        if (input.hardFault || input.clamped) return "Turret fault / unreachable aim";
        if (!input.autoAimEnabled || !input.targetVisible || !input.geometryValid
                || (input.clusterId != 30 && input.clusterId != 34)
                || !Double.isFinite(input.targetAgeMs) || input.targetAgeMs < 0
                || input.targetAgeMs > MAX_TARGET_AGE_MS) return "Need fresh direct RED auto aim";
        if (!Double.isFinite(input.rangeIn) || input.rangeIn <= 0 || input.rangeIn > MAX_RANGE_IN) return "Invalid target range";
        if (!Double.isFinite(input.aimErrorTicks) || Math.abs(input.aimErrorTicks) > MAX_AIM_ERROR_TICKS
                || !Double.isFinite(input.aimRateErrorTps)
                || Math.abs(input.aimRateErrorTps) > MAX_AIM_RATE_ERROR_TPS) return "Turret tracking error";
        if (!Double.isFinite(input.targetRpm) || input.targetRpm <= 0 || !Double.isFinite(input.actualRpm)
                || input.actualRpm < input.targetRpm * MIN_FEED_RPM_FRACTION) return "Flywheel RPM unsafe";
        if (requireReady && !input.rpmReady) return "Wait for RPM recovery";
        return null;
    }

    private void measure(Input input) {
        progress = (input.xIn - startX) * unitX + (input.yIn - startY) * unitY;
        crossTrack = -(input.xIn - startX) * unitY + (input.yIn - startY) * unitX;
    }

    private Command abort(String message) {
        state = State.ABORTED;
        anchorValid = false;
        reason = message;
        feedBlockedUntilRelease = true;
        return stopped();
    }

    private static Command stopped() { return new Command(0, 0, 0); }
    private static boolean inField(double xIn, double yIn) { return xIn >= 0 && xIn <= 144 && yIn >= 0 && yIn <= 144; }
    private static double clamp(double value, double minimum, double maximum) { return Math.max(minimum, Math.min(maximum, value)); }
    private static double staticPower(double velocity, double power) { return Math.abs(velocity) < 0.1 ? 0 : Math.copySign(power, velocity); }
    private static boolean isStopped(Input input) { return Math.hypot(input.forwardVelocity, input.leftVelocity) <= STOPPED_SPEED_IN_PER_S && Math.abs(input.headingRate) <= STOPPED_HEADING_RATE_DEG_PER_S; }
    private double headingErrorDeg(double measured) { return Math.toDegrees(Math.atan2(Math.sin(heading - measured), Math.cos(heading - measured))); }

    public State getState() { return state; }
    public boolean isActive() { return state == State.RUNNING || state == State.PAUSED; }
    public boolean isFeedGuarded() { return isActive() || scriptedFeedHold; }
    public Pattern getPattern() { return pattern; }
    public String getReason() { return reason; }
    public String getFeedReason() { return feedReason; }
    public int getTrial() { return trial; }
    public int getLeg() { return leg; }
    public double getProgressIn() { return progress; }
    public double getCrossTrackIn() { return crossTrack; }
    public double getFarXIn() { return farX; }
    public double getFarYIn() { return farY; }

    public static Map<String, String> configSnapshot() {
        Map<String, String> config = new LinkedHashMap<>();
        for (java.lang.reflect.Field field : SoloShotPlan.class.getDeclaredFields()) {
            if (java.lang.reflect.Modifier.isStatic(field.getModifiers()) && field.getType().isPrimitive()) {
                try {
                    config.put("solo." + field.getName().toLowerCase(java.util.Locale.US), String.valueOf(field.get(null)));
                } catch (IllegalAccessException exception) {
                    throw new IllegalStateException(exception);
                }
            }
        }
        return config;
    }
}
