package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.*;

/** Snapshot of intentional turret calibration/controller values, excluding internal guards. */
public final class TurretConfigSnapshot {

    private TurretConfigSnapshot() { }

    public static java.util.Map<String, String> build() {
        java.util.Map<String, String> m = new java.util.LinkedHashMap<>();
        m.put("turret.TUNE_VERSION", TUNE_VERSION);
        m.put("turret.APRILTAG_PIPELINE", String.valueOf(APRILTAG_PIPELINE));
        m.put("turret.TICKS_PER_DEGREE", String.valueOf(TICKS_PER_DEGREE));
        m.put("turret.FUSE_VISION_SIGMA_IN", String.valueOf(FUSE_VISION_SIGMA_IN));
        m.put("turret.FUSE_ODO_DRIFT_PER_IN", String.valueOf(FUSE_ODO_DRIFT_PER_IN));
        m.put("turret.FUSE_ODO_DRIFT_IN_PER_SEC", String.valueOf(FUSE_ODO_DRIFT_IN_PER_SEC));
        m.put("turret.FUSE_GATE_SIGMA", String.valueOf(FUSE_GATE_SIGMA));
        m.put("turret.FUSE_RESEED_FRAMES", String.valueOf(FUSE_RESEED_FRAMES));
        m.put("turret.FUSE_MAX_TURN_RATE_DEG_PER_SEC", String.valueOf(FUSE_MAX_TURN_RATE_DEG_PER_SEC));
        m.put("turret.VISION_POSE_FUSION_ENABLED", String.valueOf(VISION_POSE_FUSION_ENABLED));
        m.put("turret.FUSE_TRUST_SIGMA_IN", String.valueOf(FUSE_TRUST_SIGMA_IN));
        m.put("turret.MIN_TURRET_TICKS", String.valueOf(MIN_TURRET_TICKS));
        m.put("turret.MAX_TURRET_TICKS", String.valueOf(MAX_TURRET_TICKS));
        m.put("turret.LIMIT_TARGET_INSET_TICKS", String.valueOf(LIMIT_TARGET_INSET_TICKS));
        m.put("turret.LIMIT_SWING_HOLD_TICKS", String.valueOf(LIMIT_SWING_HOLD_TICKS));
        m.put("turret.AIM_ANGLE_SCALE", String.valueOf(AIM_ANGLE_SCALE));
        m.put("turret.AIM_OFFSET_DEG", String.valueOf(AIM_OFFSET_DEG));
        m.put("turret.CAMERA_HEIGHT_IN", String.valueOf(CAMERA_HEIGHT_IN));
        m.put("turret.CAMERA_UP_ANGLE_DEG", String.valueOf(CAMERA_UP_ANGLE_DEG));
        m.put("turret.CAMERA_UPSIDE_DOWN", String.valueOf(CAMERA_UPSIDE_DOWN));
        m.put("turret.CAMERA_LEFT_OF_SHOOTER_IN", String.valueOf(CAMERA_LEFT_OF_SHOOTER_IN));
        m.put("turret.DEFAULT_TAG_HEIGHT_IN", String.valueOf(DEFAULT_TAG_HEIGHT_IN));
        m.put("turret.BANK_AIM_CENTER_OFFSET_IN", String.valueOf(BANK_AIM_CENTER_OFFSET_IN));
        m.put("turret.BANK_AIM_MAX_OFFSET_IN", String.valueOf(BANK_AIM_MAX_OFFSET_IN));
        m.put("turret.BANK_AIM_FULL_SIDE_IN", String.valueOf(BANK_AIM_FULL_SIDE_IN));
        m.put("turret.BANK_AIM_SWITCH_HYSTERESIS_IN",
                String.valueOf(BANK_AIM_SWITCH_HYSTERESIS_IN));
        m.put("turret.BANK_AIM_SWITCH_HOLD_MS", String.valueOf(BANK_AIM_SWITCH_HOLD_MS));
        m.put("turret.POSITION_KP", String.valueOf(POSITION_KP));
        m.put("turret.VELOCITY_KD", String.valueOf(VELOCITY_KD));
        m.put("turret.TRACKING_FEEDFORWARD_POWER", String.valueOf(TRACKING_FEEDFORWARD_POWER));
        m.put("turret.STATIC_FRICTION_POWER", String.valueOf(STATIC_FRICTION_POWER));
        m.put("turret.MOTOR_VELOCITY_FILTER_ALPHA",
                String.valueOf(MOTOR_VELOCITY_FILTER_ALPHA));
        m.put("turret.FIELD_TARGET_FILTER_ALPHA",
                String.valueOf(FIELD_TARGET_FILTER_ALPHA));
        m.put("turret.FUSION_RATE_FILTER_ALPHA",
                String.valueOf(FUSION_RATE_FILTER_ALPHA));
        m.put("turret.VISUAL_READY_MAX_AGE_MS", String.valueOf(VISUAL_READY_MAX_AGE_MS));
        m.put("turret.ODOMETRY_FUSION_ENABLED", String.valueOf(ODOMETRY_FUSION_ENABLED));
        m.put("turret.ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED",
                String.valueOf(ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED));
        m.put("turret.POSITION_TOLERANCE_TICKS", String.valueOf(POSITION_TOLERANCE_TICKS));
        m.put("turret.TX_MEDIAN_WINDOW", String.valueOf(TX_MEDIAN_WINDOW));
        m.put("turret.LANDMARK_ASSIST_ENABLED", String.valueOf(LANDMARK_ASSIST_ENABLED));
        m.put("turret.LANDMARK_ROLL_MATCH_DEG", String.valueOf(LANDMARK_ROLL_MATCH_DEG));
        m.put("turret.LANDMARK_MAX_LINK_AGE_MS", String.valueOf(LANDMARK_MAX_LINK_AGE_MS));
        m.put("turret.VELOCITY_PREDICTION_ENABLED",
                String.valueOf(VELOCITY_PREDICTION_ENABLED));
        m.put("turret.VELOCITY_PREDICTION_LOOKAHEAD_MS",
                String.valueOf(VELOCITY_PREDICTION_LOOKAHEAD_MS));
        m.put("turret.VELOCITY_PREDICTION_TURN_LOOKAHEAD_MS",
                String.valueOf(VELOCITY_PREDICTION_TURN_LOOKAHEAD_MS));
        m.put("turret.SHOT_FLIGHT_TIME_MS", String.valueOf(SHOT_FLIGHT_TIME_MS));
        m.put("turret.SHOT_LEAD_MAX_DEG", String.valueOf(SHOT_LEAD_MAX_DEG));
        m.put("turret.VELOCITY_PREDICTION_MAX_LEAD_DEG",
                String.valueOf(VELOCITY_PREDICTION_MAX_LEAD_DEG));
        m.put("turret.MAX_TARGET_RATE_DEG_PER_SEC", String.valueOf(MAX_TARGET_RATE_DEG_PER_SEC));
        m.put("turret.DISTANCE_RESEED_CONFIRM_FRAMES",
                String.valueOf(DISTANCE_RESEED_CONFIRM_FRAMES));
        m.put("turret.DISTANCE_RESEED_MATCH_IN",
                String.valueOf(DISTANCE_RESEED_MATCH_IN));
        m.put("turret.ODOMETRY_FORWARD_SIGN", String.valueOf(ODOMETRY_FORWARD_SIGN));
        m.put("turret.ODOMETRY_LEFT_SIGN", String.valueOf(ODOMETRY_LEFT_SIGN));
        m.put("turret.ODOMETRY_HEADING_SIGN", String.valueOf(ODOMETRY_HEADING_SIGN));
        m.put("turret.ODOMETRY_BEARING_SIGN", String.valueOf(ODOMETRY_BEARING_SIGN));
        m.putAll(OdometryShotRange.configSnapshot());
        m.put("range.opt_in_default", "false");
        return m;
    }
}
