package org.firstinspires.ftc.teamcode.subsystems.turret;

import org.firstinspires.ftc.teamcode.subsystems.Column;
import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;

import java.util.LinkedHashMap;
import java.util.Map;

public final class OdometryShotRange {
    private static final int CONFIRM_FRAMES = 3;
    private static final double CONFIRM_GAP_MS = 200;
    private static final double CONFIRM_MATCH_IN = 3;
    private static final double CORRECTION_GATE_IN = 6;
    private static final double CORRECTION_ALPHA = 0.2;
    private static final double MAX_ANCHOR_AGE_MS = 2500;
    private static final double MAX_TRAVEL_IN = 36;
    private static final double MAX_UNCERTAINTY_IN = 4;
    private static final double BASE_UNCERTAINTY_IN = 1;
    private static final double DRIFT_PER_IN = 0.05;
    private static final double DRIFT_PER_MS = 0.0002;
    private static final double MAX_LOOP_MS = 150;
    private static final double MAX_ODO_AGE_MS = 100;
    private static final double MAX_SPEED_IN_PER_S = 80;
    private static final double MAX_TURN_DEG_PER_S = 720;
    private static final double POSE_JUMP_SLACK_IN = 1.5;
    private static final double HEADING_JUMP_SLACK_DEG = 5;
    private static final double MAX_RANGE_IN = 230;
    private static final double RANGE_SLEW_IN_PER_S = 40;
    private static final double HANDOFF_TOLERANCE_IN = 1.5;
    private static final Column ENABLED = Column.bool("tur_range_enabled", "per-instance opt-in; false means shadow only");
    private static final Column VALID = Column.bool("tur_range_valid", "independent selected-CELL range passes guards");
    private static final Column USED = Column.bool("tur_range_used", "odometry desired range source, may be slewing");
    private static final Column REASON = Column.num("tur_range_reason", "id", "0 confirming, 1 vision, 2 propagated, 3 odometry, 4 clock, 5 jump, 6 expired, 7 range");
    private static final Column ESTIMATE = Column.num("tur_range_estimate_in", "in", "independent current range propagated by raw odometry");
    private static final Column SELECTED = Column.num("tur_range_selected_in", "in", "bounded RPM range input for this source");
    private static final Column BASELINE = Column.num("tur_range_baseline_in", "in", "original vision-only filtered range");
    private static final Column AGE = Column.num("tur_range_age_ms", "ms", "trusted direct-frame capture age");
    private static final Column UNCERTAINTY = Column.num("tur_range_uncertainty_in", "in", "heuristic drift budget, not measured error");
    private static final Column RESIDUAL = Column.num("tur_range_residual_in", "in", "direct-frame residual from independent anchor");
    private static final Column PENDING = Column.num("tur_range_pending_frames", "count", "distinct consistent pending frames");
    private static final Column FEED = Column.bool("tur_range_feed_allowed", "range valid and handoff ready for an active trial");

    public enum Reason { CONFIRMING, VISION, PROPAGATED, ODOMETRY_INVALID, CLOCK_INVALID, POSE_JUMP, EXPIRED, RANGE_INVALID }

    public static final class Observation {
        public final double captureMs;
        public final int cluster;
        public final double targetXIn;
        public final double targetYIn;

        public Observation(double captureMs, int cluster, double targetXIn, double targetYIn) {
            this.captureMs = captureMs;
            this.cluster = cluster;
            this.targetXIn = targetXIn;
            this.targetYIn = targetYIn;
        }
    }

    public static final class Sample {
        public double nowMs;
        public long referenceEpoch;
        public int calibrationSignature;
        public int cluster = -1;
        public double[] rawPose;
        public boolean healthy;
        public boolean frozen;
        public double odometryAgeMs;
        public double baselineIn = Double.NaN;
        public Observation observation;
    }

    private long referenceEpoch = Long.MIN_VALUE;
    private int calibrationSignature;
    private int cluster = -1;
    private double previousMs = Double.NaN;
    private double[] previousPose;
    private double targetXIn;
    private double targetYIn;
    private double acceptedMs = Double.NaN;
    private double lastObservationMs = Double.NEGATIVE_INFINITY;
    private double pendingMs = Double.NEGATIVE_INFINITY;
    private double pendingXIn;
    private double pendingYIn;
    private int pendingFrames;
    private double travelIn;
    private double rangeIn = Double.NaN;
    private double selectedIn = Double.NaN;
    private double ageMs = Double.NaN;
    private double uncertaintyIn = Double.NaN;
    private double residualIn = Double.NaN;
    private double elapsedMs;
    private boolean anchored;
    private boolean valid;
    private boolean usingOdometry;
    private boolean handoffReady;
    private Reason reason = Reason.CONFIRMING;

    public void update(Sample sample, boolean enabled) {
        valid = usingOdometry = handoffReady = false;
        rangeIn = ageMs = uncertaintyIn = residualIn = Double.NaN;
        elapsedMs = sample.nowMs - previousMs;
        if (sample.referenceEpoch != referenceEpoch || sample.cluster != cluster
                || sample.calibrationSignature != calibrationSignature) {
            forget();
            referenceEpoch = sample.referenceEpoch;
            calibrationSignature = sample.calibrationSignature;
            cluster = sample.cluster;
        }
        boolean healthy = sample.healthy && finitePose(sample.rawPose)
                && Double.isFinite(sample.odometryAgeMs) && sample.odometryAgeMs >= 0
                && sample.odometryAgeMs <= MAX_ODO_AGE_MS;
        boolean clockOk = Double.isFinite(sample.nowMs) && sample.nowMs >= 0
                && (!Double.isFinite(previousMs) || elapsedMs > 0 && elapsedMs <= MAX_LOOP_MS);
        double stepIn = previousPose == null || !finitePose(sample.rawPose) ? 0
                : Math.hypot(sample.rawPose[0] - previousPose[0], sample.rawPose[1] - previousPose[1]);
        double turnDeg = previousPose == null || !finitePose(sample.rawPose) ? 0
                : Math.abs(Math.toDegrees(Math.atan2(Math.sin(sample.rawPose[2] - previousPose[2]),
                Math.cos(sample.rawPose[2] - previousPose[2]))));
        boolean jumped = previousPose != null && clockOk && (stepIn > POSE_JUMP_SLACK_IN + MAX_SPEED_IN_PER_S * elapsedMs / 1000
                || turnDeg > HEADING_JUMP_SLACK_DEG + MAX_TURN_DEG_PER_S * elapsedMs / 1000);
        previousMs = sample.nowMs;
        previousPose = finitePose(sample.rawPose) ? sample.rawPose.clone() : null;
        if (!healthy || !clockOk || jumped) {
            forget();
            reason = !healthy ? Reason.ODOMETRY_INVALID : !clockOk ? Reason.CLOCK_INVALID : Reason.POSE_JUMP;
            select(sample.baselineIn, enabled);
            return;
        }
        travelIn += stepIn;
        if (anchored && (sample.nowMs - acceptedMs > MAX_ANCHOR_AGE_MS || travelIn > MAX_TRAVEL_IN)) forget();
        boolean corrected = accept(sample);
        if (anchored) {
            ageMs = sample.nowMs - acceptedMs;
            uncertaintyIn = BASE_UNCERTAINTY_IN + DRIFT_PER_IN * travelIn + DRIFT_PER_MS * ageMs;
            rangeIn = TurretMath.bearingDistanceTo(sample.rawPose, targetXIn, targetYIn)[1];
            valid = ageMs >= 0 && ageMs <= MAX_ANCHOR_AGE_MS && travelIn <= MAX_TRAVEL_IN
                    && uncertaintyIn <= MAX_UNCERTAINTY_IN && usableRange(rangeIn);
            reason = valid ? corrected ? Reason.VISION : Reason.PROPAGATED : Reason.RANGE_INVALID;
            if (!valid) forget();
        } else {
            reason = pendingFrames > 0 ? Reason.CONFIRMING : Reason.EXPIRED;
        }
        select(sample.baselineIn, enabled);
    }

    private boolean accept(Sample sample) {
        Observation observation = sample.observation;
        if (sample.frozen || observation == null || observation.cluster != cluster
                || !Double.isFinite(observation.captureMs) || observation.captureMs <= lastObservationMs
                || sample.nowMs - observation.captureMs < 0 || sample.nowMs - observation.captureMs > MAX_ODO_AGE_MS
                || !Double.isFinite(observation.targetXIn) || !Double.isFinite(observation.targetYIn)) return false;
        lastObservationMs = observation.captureMs;
        double measuredRange = TurretMath.bearingDistanceTo(sample.rawPose, observation.targetXIn, observation.targetYIn)[1];
        if (!usableRange(measuredRange)) return false;
        residualIn = anchored ? Math.hypot(observation.targetXIn - targetXIn, observation.targetYIn - targetYIn) : Double.NaN;
        if (anchored && residualIn <= CORRECTION_GATE_IN) {
            targetXIn += CORRECTION_ALPHA * (observation.targetXIn - targetXIn);
            targetYIn += CORRECTION_ALPHA * (observation.targetYIn - targetYIn);
            pendingFrames = 0;
        } else {
            if (observation.captureMs - pendingMs > CONFIRM_GAP_MS
                    || pendingFrames == 0 || Math.hypot(observation.targetXIn - pendingXIn,
                    observation.targetYIn - pendingYIn) > CONFIRM_MATCH_IN) {
                pendingFrames = 1;
                pendingXIn = observation.targetXIn;
                pendingYIn = observation.targetYIn;
            } else {
                pendingFrames++;
                pendingXIn += (observation.targetXIn - pendingXIn) / pendingFrames;
                pendingYIn += (observation.targetYIn - pendingYIn) / pendingFrames;
            }
            pendingMs = observation.captureMs;
            if (pendingFrames < CONFIRM_FRAMES) return false;
            targetXIn = pendingXIn;
            targetYIn = pendingYIn;
            pendingFrames = 0;
            anchored = true;
        }
        acceptedMs = observation.captureMs;
        travelIn = 0;
        return true;
    }

    private void select(double baselineIn, boolean enabled) {
        double desiredIn = enabled && valid ? rangeIn : baselineIn;
        usingOdometry = enabled && valid;
        if (!usableRange(desiredIn)) {
            selectedIn = Double.NaN;
            return;
        }
        if (!enabled || !usableRange(selectedIn)) selectedIn = usableRange(baselineIn) ? baselineIn : desiredIn;
        if (enabled && Double.isFinite(elapsedMs) && elapsedMs > 0 && elapsedMs <= MAX_LOOP_MS) {
            double limitIn = RANGE_SLEW_IN_PER_S * elapsedMs / 1000;
            selectedIn += Math.max(-limitIn, Math.min(limitIn, desiredIn - selectedIn));
        }
        handoffReady = usingOdometry && Math.abs(selectedIn - rangeIn) <= HANDOFF_TOLERANCE_IN;
    }

    private void forget() {
        anchored = false;
        pendingFrames = 0;
        travelIn = 0;
        acceptedMs = Double.NaN;
    }

    private static boolean finitePose(double[] pose) {
        return pose != null && pose.length >= 3 && Double.isFinite(pose[0])
                && Double.isFinite(pose[1]) && Double.isFinite(pose[2]);
    }

    private static boolean usableRange(double value) {
        return Double.isFinite(value) && value >= 1 && value <= MAX_RANGE_IN;
    }

    public boolean isValid() { return valid; }
    public boolean isUsingOdometry() { return usingOdometry; }
    public boolean isFeedAllowed() { return handoffReady; }
    public double getRangeIn() { return valid ? rangeIn : Double.NaN; }
    public double getSelectedIn() { return selectedIn; }
    public double getAgeMs() { return ageMs; }
    public double getUncertaintyIn() { return uncertaintyIn; }
    public double getResidualIn() { return residualIn; }
    public int getPendingFrames() { return pendingFrames; }
    public Reason getReason() { return reason; }

    public void logTo(FlightRecorder recorder, boolean enabled, double baselineIn) {
        ENABLED.put(recorder, enabled);
        VALID.put(recorder, valid);
        USED.put(recorder, usingOdometry);
        REASON.put(recorder, reason.ordinal());
        ESTIMATE.put(recorder, getRangeIn());
        SELECTED.put(recorder, selectedIn);
        BASELINE.put(recorder, baselineIn);
        AGE.put(recorder, ageMs);
        UNCERTAINTY.put(recorder, uncertaintyIn);
        RESIDUAL.put(recorder, residualIn);
        PENDING.put(recorder, pendingFrames);
        FEED.put(recorder, handoffReady);
    }

    public static Map<String, String> configSnapshot() {
        Map<String, String> config = new LinkedHashMap<>();
        config.put("range.confirm_frames", String.valueOf(CONFIRM_FRAMES));
        config.put("range.confirm_gap_ms", String.valueOf(CONFIRM_GAP_MS));
        config.put("range.confirm_match_in", String.valueOf(CONFIRM_MATCH_IN));
        config.put("range.correction_gate_in", String.valueOf(CORRECTION_GATE_IN));
        config.put("range.correction_alpha", String.valueOf(CORRECTION_ALPHA));
        config.put("range.max_anchor_age_ms", String.valueOf(MAX_ANCHOR_AGE_MS));
        config.put("range.max_travel_in", String.valueOf(MAX_TRAVEL_IN));
        config.put("range.max_uncertainty_in", String.valueOf(MAX_UNCERTAINTY_IN));
        config.put("range.base_uncertainty_in", String.valueOf(BASE_UNCERTAINTY_IN));
        config.put("range.drift_per_in", String.valueOf(DRIFT_PER_IN));
        config.put("range.drift_per_ms", String.valueOf(DRIFT_PER_MS));
        config.put("range.max_loop_ms", String.valueOf(MAX_LOOP_MS));
        config.put("range.max_odo_age_ms", String.valueOf(MAX_ODO_AGE_MS));
        config.put("range.max_speed_in_per_s", String.valueOf(MAX_SPEED_IN_PER_S));
        config.put("range.max_turn_deg_per_s", String.valueOf(MAX_TURN_DEG_PER_S));
        config.put("range.pose_jump_slack_in", String.valueOf(POSE_JUMP_SLACK_IN));
        config.put("range.heading_jump_slack_deg", String.valueOf(HEADING_JUMP_SLACK_DEG));
        config.put("range.max_range_in", String.valueOf(MAX_RANGE_IN));
        config.put("range.range_slew_in_per_s", String.valueOf(RANGE_SLEW_IN_PER_S));
        config.put("range.handoff_tolerance_in", String.valueOf(HANDOFF_TOLERANCE_IN));
        return config;
    }
}
