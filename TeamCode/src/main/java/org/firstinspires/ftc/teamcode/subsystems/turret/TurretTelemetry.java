package org.firstinspires.ftc.teamcode.subsystems.turret;

import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.AIM_ANGLE_SCALE;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.AIM_OFFSET_DEG;
import static org.firstinspires.ftc.teamcode.subsystems.turretSubsystem.ODOMETRY_FUSION_ENABLED;

import org.firstinspires.ftc.teamcode.subsystems.FlightRecorder;
import org.firstinspires.ftc.teamcode.subsystems.turretSubsystem;

/**
 * Every turret flight-recorder column, in a fixed order (log tools and sheets
 * read these names: keep them stable).
 */
public final class TurretTelemetry {

    private TurretTelemetry() { }

    /** 1 = near CELL raised, 0 = far CELL raised, -1 = not measured yet. */
    private static int stateCode(HiveTagMap.HiveState s) {
        return s == null ? -1 : (s == HiveTagMap.HiveState.NEAR_UP ? 1 : 0);
    }

    public static void logTo(FlightRecorder r, turretSubsystem t, TurretParts p) {
        r.put("tur_loop", t.getLoopCount());
        r.put("tur_dt_ms", t.getLoopDtMs());
        r.put("tur_upd_us", t.getUpdateMicros());
        r.put("tur_odo_us", t.getOdometryMicros());
        r.put("tur_vision_us", t.getVisionMicros());
        r.put("tur_ctrl_us", t.getControlMicros());

        r.put("tur_auto", t.isAutoAimEnabled());
        r.put("tur_ticks", t.getCurrentTicks());
        r.put("tur_raw_encoder_ticks", t.getRawEncoderTicks());
        r.put("tur_zero_offset_ticks", t.getEncoderZeroTicks());
        r.put("tur_target_ticks", p.motor.getTargetTicks());
        r.put("tur_control_target_ticks", p.motor.getControlTargetTicks());
        r.put("tur_requested_target_ticks", p.motor.getRequestedTargetTicks());
        r.put("tur_target_wrapped", p.motor.isTargetWrapped());
        r.put("tur_pos_err", p.motor.getControlTargetTicks() - t.getCurrentTicks());
        r.put("tur_vel_filt", p.motor.getFilteredVelocityTps());
        r.put("tur_vel_raw", p.motor.getRawVelocityTps());
        r.put("tur_tgt_vel", p.motor.getTargetVelocityTicksPerSecond());
        r.put("tur_power", p.motor.getAppliedPower());
        r.put("tur_manual_power", p.motor.getManualPower());
        r.put("tur_p", p.motor.getP());
        r.put("tur_d", p.motor.getD());
        // tur_kv now holds the tracking feedforward power (was always 0).
        r.put("tur_kv", p.motor.getFeedforward());
        // Retained as a zero-valued column so older log-analysis sheets still import.
        r.put("tur_i", 0);
        r.put("tur_stiction", p.motor.getStiction());
        r.put("tur_near_stall_hold", p.motor.isStallHolding());
        r.put("tur_prox_scale", p.motor.getScale());
        r.put("tur_raw_power", p.motor.getRawPower());
        r.put("tur_desired_power", p.motor.getDesiredPower());
        r.put("tur_saturated", p.motor.isSaturated());
        r.put("tur_current_a", t.getTurretCurrentAmps());
        r.put("batt_v", t.getBatteryVolts());
        r.put("tur_led_enabled", t.isIndicatorEnabled());
        r.put("tur_led_position", p.indicator.getPosition());

        r.put("vis_pipeline", p.pipeline.getReportedPipeline());
        r.put("vis_pipeline_ready", p.pipeline.isReady());
        r.put("vis_pipeline_switch_ok", p.pipeline.wasSwitchAccepted());
        r.put("vis_visible", p.vision.isTargetVisible());
        r.put("vis_fusion_trusted", p.vision.isDirectVisionFusionTrusted());
        r.put("vis_tags", p.vision.getVisibleTagCount());
        r.put("vis_all_tags", p.vision.getAllVisibleTagCount());
        r.put("vis_biobuzz_tag_mask", p.vision.getVisibleTagMask());
        r.put("vis_selected_tag_mask", p.selector.getSelectedFirstId() >= 30 && p.selector.getSelectedFirstId() <= 42
                ? p.vision.getVisibleTagMask() & (15 << (p.selector.getSelectedFirstId() - 30)) : 0);
        r.put("vis_candidate_clusters", p.vision.getVisibleClusterCount());
        r.put("vis_selected_tag_id", p.selector.getSelectedTagId());
        r.put("vis_selected_cluster_id", p.selector.getSelectedFirstId());
        r.put("vis_cluster_roll_deg", p.selector.getSelectedRollDeg());
        r.put("vis_new_frame", p.vision.isNewFrameThisLoop());
        r.put("vis_frames_total", p.vision.getFramesTotal());
        r.put("vis_frame_interval_ms", p.vision.getFrameIntervalMs());
        r.put("vis_staleness_ms", p.vision.getStalenessMs());
        r.put("vis_capture_lat_ms", p.vision.getCaptureLatencyMs());
        r.put("vis_targeting_lat_ms", p.vision.getTargetingLatencyMs());
        r.put("vis_total_lat_ms", p.vision.getLastLatencyMs());
        r.put("vis_raw_tx", p.vision.getRawTxDeg());
        r.put("vis_filt_tx", p.vision.getFilteredTxDeg());
        r.put("vis_err_deg", p.vision.getLastVisionErrorDeg());
        r.put("vis_ticks_at_capture", p.vision.getTicksAtCapture());
        r.put("vis_turret_move_deg", p.vision.getTurretMoveDeg());
        r.put("vis_robot_move_deg", p.vision.getRobotMoveDeg());
        r.put("vis_motion_delta_deg", p.motor.getVisionMotionDeltaDeg());
        r.put("vis_gain", p.vision.getGain());
        r.put("vis_measured_target_ticks", p.vision.getMeasuredTargetTicks());
        r.put("aim_raw_bearing_deg", p.vision.getRawBearingDeg());
        r.put("aim_calibrated_bearing_deg", p.vision.getCalibratedBearingDeg());
        r.put("aim_base_offset_deg", AIM_OFFSET_DEG);
        r.put("aim_runtime_trim_deg", p.aimCalibration.getRuntimeTrimDeg());
        r.put("aim_total_offset_deg", t.getTotalAimOffsetDeg());
        r.put("aim_angle_scale", AIM_ANGLE_SCALE);
        r.put("aim_camera_side_in", p.bankAim.getCameraSideOfClusterIn());
        r.put("aim_shooter_side_in", p.bankAim.getShooterSideOfClusterIn());
        r.put("aim_bank_offset_in", p.bankAim.getOffsetIn());
        r.put("aim_bank_correction_deg", p.bankAim.getCorrectionDeg());
        r.put("aim_bank_side_sign", p.bankAim.getSideSign());
        r.put("aim_bank_switch_remaining_ms", t.getBankAimSwitchRemainingMs());
        r.put("vis_stable_frames", p.vision.getStableAimFrames());
        r.put("vis_geometry_ok", p.aimCalculator.isGeometryValid());
        r.put("vis_dist_raw_in", p.distance.getRawIn());
        r.put("vis_dist_in", p.distance.getFilteredIn());
        r.put("vis_dist_pending_in", p.distance.getPendingIn());
        r.put("vis_dist_pending_frames", p.distance.getPendingFrames());
        r.put("vis_dist_frozen_for_shot", p.distance.isFrozenAfterShot());
        r.put("vis_fused_range_disagreement_in", t.getRangeDisagreementIn());
        r.put("vis_target_age_ms", Math.min(t.getTargetAgeMs(), 99999));
        r.put("vis_correction_age_ms", Math.min(t.getVisualCorrectionAgeMs(), 99999));

        r.put("aim_ready", p.readiness.isReady());
        r.put("aim_source", p.tracking.getState().ordinal());
        r.put("aim_ready_after_stop_ms", p.readiness.getReadyAfterStopMs());
        r.put("aim_ready_after_enable_ms", p.readiness.getReadyAfterEnableMs());

        r.put("odo_valid", p.odometry.isRateValid());
        r.put("odo_age_ms", t.getOdometryAgeMs());
        r.put("odo_read_us", p.odometry.getReadUs());
        r.put("odo_status", p.odometry.getStatusOrdinal());
        r.put("odo_status_rejects", p.odometry.getStatusRejects());
        r.put("odo_jump_rejects", p.odometry.getJumpRejects());
        r.put("odo_hist_miss", p.fusion.getPoseHistoryMisses());
        r.put("fus_enabled", ODOMETRY_FUSION_ENABLED);
        r.put("fus_valid", p.fusion.isValid());
        r.put("fus_frames", p.fusion.getFrames());
        r.put("fus_reseeds", p.fusion.getReseeds());
        r.put("fus_pending_frames", p.fusion.getPendingFrames());
        r.put("cluster_pending_id", p.selector.getPendingFirstId());
        r.put("cluster_pending_frames", p.selector.getPendingFrames());
        r.put("fus_x", p.fusion.isValid() ? p.fusion.getX() : Double.NaN);
        r.put("fus_y", p.fusion.isValid() ? p.fusion.getY() : Double.NaN);
        r.put("fus_meas_x", p.fusion.getMeasX());
        r.put("fus_meas_y", p.fusion.getMeasY());
        r.put("fus_resid_deg", p.vision.isNewFrameThisLoop() ? p.fusion.getResidDeg() : Double.NaN);
        r.put("fus_resid_in", p.vision.isNewFrameThisLoop() ? p.fusion.getResidIn() : Double.NaN);
        r.put("fus_bearing_deg", p.fusion.getBearingDeg());
        r.put("fus_dist_in", p.fusion.getDistanceIn());
        r.put("fus_target_ticks", p.fusion.getTargetTicks());
        r.put("fus_minus_meas_ticks", p.vision.isNewFrameThisLoop() ? p.fusion.getMinusMeasTicks() : Double.NaN);
        r.put("fus_minus_setpoint_ticks", p.fusion.isValid() ? p.fusion.getTargetTicks() - p.motor.getTargetTicks() : Double.NaN);
        r.put("fus_rate_dps", p.fusion.getRateDps());
        r.put("fus_prediction_lead_deg", p.fusion.getPredictionLeadDeg());
        r.put("tur_shot_lead_deg", p.fusion.getShotLeadDeg());
        r.put("landmark_active", p.landmarks.isActive());
        r.put("landmark_source_cluster", p.landmarks.getSourceClusterFirstId());
        r.put("landmark_stable_frames", p.landmarks.getStableFrames());
        r.put("landmark_link_count", t.getLandmarkLinkCount());
        r.put("tur_target_clamped", p.motor.isTargetClamped());
        r.put("tur_hard_limit_fault", t.hasHardLimitFault());
        r.put("odo_x_in", p.odometry.getFieldXIn());
        r.put("odo_y_in", p.odometry.getFieldYIn());
        r.put("odo_heading_deg", Math.toDegrees(p.odometry.getFieldHeadingRad()));
        r.put("odo_vfwd", p.odometry.getForwardVelocityInPerSec());
        r.put("odo_vleft", p.odometry.getLeftVelocityInPerSec());
        r.put("odo_field_vx", p.odometry.getRawFieldVelocityXInPerSec());
        r.put("odo_field_vy", p.odometry.getRawFieldVelocityYInPerSec());
        r.put("odo_velocity_frame_rotated", p.odometry.isFieldVelocityConversionApplied());
        r.put("odo_rate_valid", p.odometry.isRateValid());
        r.put("odo_heading_rate", Math.toDegrees(p.odometry.getHeadingRateRadPerSec()));
        r.put("odo_speed", p.motion.getSpeedInPerSec());
        r.put("robot_stopped", p.motion.isStopped());
        // Keep bearing_deg useful during vision loss: it is the current bearing
        // to the saved field point. Preserve the last raw vision bearing in its
        // own column so the two values cannot be mistaken for each other.
        r.put("bearing_deg", Double.isFinite(p.fusion.getBearingDeg())
                ? p.fusion.getBearingDeg() : p.vision.getLastRobotBearingDeg());
        r.put("vision_bearing_deg", p.vision.getLastRobotBearingDeg());
        r.put("odo_tracking", p.tracking.isOdometryTrackingActive());
        // Per-tag angles (logging only, decision 0004); keep these last.
        p.vision.getTagAngleLog().logTo(r);
        // Vision robot pose (logging only, decision 0004): only on loops with a new frame.
        VisionPoseEstimator.Result vp = p.vision.getVisionPose();
        double[] vo = p.vision.getVisionPoseOdometry();
        r.put("vpose_valid", vp.valid);
        r.put("vpose_x_in", vp.xIn);
        r.put("vpose_y_in", vp.yIn);
        r.put("vpose_err_in", vp.errorIn);
        r.put("vpose_spread_in", vp.spreadIn);
        r.put("vpose_tags", vp.tagsUsed);
        r.put("vpose_near_up", vp.valid ? (vp.state == HiveTagMap.HiveState.NEAR_UP ? 1 : 0) : -1);
        r.put("vpose_odo_x_in", vo == null ? Double.NaN : vo[0]);
        r.put("vpose_odo_y_in", vo == null ? Double.NaN : vo[1]);
        r.put("vpose_odo_heading_deg", vo == null ? Double.NaN : Math.toDegrees(vo[2]));
        r.put("vpose_red_state", stateCode(p.vision.getRedHiveState()));
        r.put("vpose_blue_state", stateCode(p.vision.getBlueHiveState()));
        // Kalman filter, shadow mode: fused = odometry + bias.
        PoseFusionFilter pf = t.getPoseFilter();
        r.put("fuse_seeded", pf.isSeeded());
        r.put("fuse_x_in", pf.fusedX(p.odometry.getRawFieldXIn()));
        r.put("fuse_y_in", pf.fusedY(p.odometry.getRawFieldYIn()));
        // odo_x_in/odo_y_in above are CORRECTED (what aiming uses); these are raw Pinpoint.
        r.put("odo_raw_x_in", p.odometry.getRawFieldXIn());
        r.put("odo_raw_y_in", p.odometry.getRawFieldYIn());
        r.put("fuse_applied", t.isPoseFusionApplied());
        r.put("fuse_corr_x_in", p.odometry.getCorrectionXIn());
        r.put("fuse_corr_y_in", p.odometry.getCorrectionYIn());
        r.put("fuse_bias_x_in", pf.getBiasX());
        r.put("fuse_bias_y_in", pf.getBiasY());
        r.put("fuse_sigma_in", pf.getSigmaIn());
        r.put("fuse_innov_in", pf.getLastInnovationIn());
        r.put("fuse_accepted_now", pf.wasAcceptedThisLoop());
        r.put("fuse_accepted", pf.getAccepted());
        r.put("fuse_rejected", pf.getRejected());
        r.put("fuse_reseeds", pf.getReseeds());
    }
}
