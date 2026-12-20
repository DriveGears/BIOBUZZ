"""Headless regression tests: python -I tools/test_pose_view_data.py."""

import math
from pathlib import Path
import re
import sys
import tempfile
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parent))
from live_pose_view import View
from pose_view_data import (Frame, ReplayLog, ReplayPlayer, cluster_ids, hive_state_label,
                            hive_tag_position, live_frame, load_config, mask_ids, number,
                            replay_frame, rpm_bar_state, tag_display_position)


class PoseViewDataTest(unittest.TestCase):
    def test_numeric_values_reject_missing_and_nonfinite(self):
        for value in (None, "", "NaN", "inf", "-inf", "bad"):
            self.assertIsNone(number({"value": value}, "value"))
        self.assertIsNone(number({}, "value"))
        self.assertEqual(0, number({"value": "0"}, "value"))

    def test_replay_prefers_raw_odometry_when_fusion_is_applied(self):
        frame = replay_frame({"t_ms": "1000", "odo_x_in": "80", "odo_y_in": "90",
                              "odo_raw_x_in": "56", "odo_raw_y_in": "8",
                              "odo_heading_deg": "0", "fuse_applied": "1"})
        self.assertEqual((56, 8), frame.poses["odo"])
        self.assertEqual((80, 90), frame.aim_origin())
        self.assertEqual(1, frame.value("raw_pose_available"))

    def test_legacy_replay_fallback_is_flagged(self):
        frame = replay_frame({"t_ms": "1000", "odo_x_in": "56", "odo_y_in": "8"})
        self.assertEqual((56, 8), frame.poses["odo"])
        self.assertEqual(0, frame.value("raw_pose_available"))
        self.assertIsNone(frame.aim_origin())

    def test_invalid_or_partial_pose_is_not_drawn(self):
        frame = replay_frame({"t_ms": "1000", "odo_raw_x_in": "56", "odo_raw_y_in": "",
                              "vpose_valid": "0", "vpose_x_in": "100", "vpose_y_in": "100",
                              "fuse_seeded": "0", "fuse_x_in": "50", "fuse_y_in": "50"})
        self.assertEqual({}, frame.poses)
        self.assertIsNone(replay_frame({"t_ms": "NaN"}))

    def test_masks_cover_all_sixteen_hive_tags(self):
        self.assertEqual(set(range(30, 46)), mask_ids(65535))
        self.assertEqual({30, 34, 45}, mask_ids(1 | 16 | 32768))
        self.assertEqual(set(), mask_ids(0))
        for value in (None, -1, math.nan, math.inf, 1.5):
            self.assertIsNone(mask_ids(value))

    def test_only_active_aim_source_supplies_tracking_tags(self):
        frame = Frame(0, values={"aim_source": 1, "vis_visible": 1,
                                 "vis_biobuzz_tag_mask": 65535, "vis_selected_tag_mask": 3})
        self.assertEqual({30, 31}, frame.tracking_tags)
        frame.values.update(aim_source=2, landmark_active=1, landmark_source_cluster=42)
        self.assertEqual({42, 43, 44, 45}, frame.tracking_tags)
        for state in (0, 3, 4, 5):
            frame.values["aim_source"] = state
            self.assertEqual(set(), frame.tracking_tags)
        frame.values["aim_source"] = 99
        self.assertIsNone(frame.tracking_tags)

    def test_missing_live_fields_stay_unknown(self):
        frame = live_frame({"pose.odo_x": 56, "pose.odo_y": 8, "pose.odo_h_deg": 0,
                            "turret.current_ticks": 21, "turret.target_ticks": 42}, 123)
        self.assertEqual((56, 8), frame.poses["odo"])
        self.assertEqual(-10, frame.turret_heading("tur_ticks"))
        self.assertEqual("UNKNOWN", frame.tracking_state)
        self.assertIsNone(frame.visible_tags)
        self.assertIsNone(frame.value("vpose_red_state"))
        self.assertIsNone(frame.value("fuse_applied"))

    def test_extended_live_mapping_matches_replay(self):
        frame = live_frame({"viewer.aim_source": 1, "viewer.auto_aim": 1,
                            "turret.target_visible": 1, "viewer.visible_tag_mask": 15,
                            "viewer.selected_tag_mask": 5, "viewer.red_hive_state": 1,
                            "viewer.blue_hive_state": 0, "viewer.fusion_applied": 0,
                            "viewer.shot_lead_deg": 6, "viewer.ticks_per_degree": 2.1}, 123)
        self.assertEqual({30, 31, 32, 33}, frame.visible_tags)
        self.assertEqual({30, 32}, frame.tracking_tags)
        self.assertEqual(1, frame.value("vpose_red_state"))
        self.assertEqual(0, frame.value("vpose_blue_state"))
        self.assertEqual(6, frame.value("tur_shot_lead_deg"))

    def test_actual_and_control_rays_use_heading_and_encoder_calibration(self):
        frame = Frame(0, heading=90, values={"tur_ticks": 42, "tur_control_target_ticks": 84},
                      config={"turret.TICKS_PER_DEGREE": "2.1", "turret.AIM_DIRECTION_SIGN": "1"})
        self.assertEqual(70, frame.turret_heading("tur_ticks"))
        self.assertEqual(50, frame.turret_heading("tur_control_target_ticks"))
        frame.config["turret.TICKS_PER_DEGREE"] = "1.77"
        frame.values["tur_ticks"] = 177
        self.assertAlmostEqual(-10, frame.turret_heading("tur_ticks"))
        frame.config["turret.AIM_DIRECTION_SIGN"] = "-1"
        self.assertAlmostEqual(190, frame.turret_heading("tur_ticks"))
        frame.config["turret.TICKS_PER_DEGREE"] = "0"
        self.assertIsNone(frame.turret_heading("tur_ticks"))

    def test_pivot_offsets_rotate_with_chassis(self):
        frame = Frame(0, poses={"odo": (10, 20)}, heading=90,
                      values={"pivot_forward_in": 4, "pivot_left_in": 2})
        self.assertAlmostEqual(8, frame.aim_origin()[0])
        self.assertAlmostEqual(24, frame.aim_origin()[1])

    def test_saved_target_requires_valid_memory(self):
        frame = Frame(0, values={"fus_valid": 0, "fus_x": 60, "fus_y": 60})
        self.assertIsNone(frame.saved_target())
        frame.values["fus_valid"] = 1
        self.assertEqual((60, 60), frame.saved_target())

    def test_hive_states_move_near_and_far_tags_consistently(self):
        near_up = hive_tag_position(30, 1)
        near_down = hive_tag_position(30, 0)
        far_up = hive_tag_position(34, 0)
        self.assertGreater(near_up[2], near_down[2])
        self.assertAlmostEqual(near_up[2], far_up[2])
        self.assertLess(near_up[1], 72)
        self.assertGreater(far_up[1], 72)
        self.assertLess(hive_tag_position(30, 1)[0], hive_tag_position(33, 1)[0])
        self.assertGreater(hive_tag_position(34, 0)[0], hive_tag_position(37, 0)[0])
        self.assertIsNone(hive_tag_position(30, -1))
        self.assertEqual("UNKNOWN", hive_state_label(-1))
        self.assertEqual(set(), cluster_ids(31))

    def test_map_constants_still_match_java_practice_map(self):
        source = (Path(__file__).resolve().parents[1] / "TeamCode/src/main/java/org/firstinspires/ftc/"
                  "teamcode/subsystems/turret/HiveTagMap.java").read_text(encoding="utf-8")
        expected = {"FIELD_CENTER_IN": "72.0", "PIVOT_HEIGHT_IN": "43.95",
                    "HIVE_CENTER_SPACING_IN": "25.5", "HIVE_LENGTH_IN": "42.91", "TILT_DEG": "30.0",
                    "CELL_FRONT_TO_HOLES_IN": "9.938", "HOLES_TO_CLUSTER_CENTER_IN": "2.75",
                    "LOWEST_POINT_HEIGHT_IN": "30.6"}
        for key, value in expected.items():
            self.assertRegex(source, rf"\b{key}\s*=\s*{re.escape(value)}\s*;")
        self.assertRegex(source, r"TAG_OFFSETS_IN\s*=\s*\{-6\.5, -2\.75, 2\.75, 6\.5\}")

    def test_config_loading_and_missing_config(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "run_config.txt"
            config.write_text("turret.TICKS_PER_DEGREE = 1.77\nignored line\n", encoding="utf-8")
            self.assertEqual({"turret.TICKS_PER_DEGREE": "1.77"}, load_config(config))
            self.assertEqual({}, load_config(config.with_name("missing.txt")))

    def test_advanced_readout_handles_empty_and_partial_frames(self):
        for frame in (Frame(0), live_frame({"turret.current_ticks": 0}, 0)):
            text = View.advanced_text(frame, frame.selected_tags, frame.visible_tags, frame.tracking_tags)
            self.assertIn("UNKNOWN", text)
            self.assertIn("missing", text)
            self.assertIn("ASSUMED", text)

    def test_pretty_panel_groups_metrics_and_distinguishes_unknown_guards(self):
        frame = Frame(0, values={"tur_target_wrapped": 1, "tur_hard_limit_fault": 1,
                                 "shoot_actual_rpm": 3030, "shoot_target_rpm": 3000})
        sections = dict(View.advanced_sections(frame, None, None, None))
        self.assertIn("AT A GLANCE", sections)
        self.assertIn("LEAD & ROBOT MOTION", sections)
        self.assertIn("SHOOTER & RANGE", sections)
        summary = {label: (value, tone) for label, value, tone in sections["AT A GLANCE"]}
        self.assertEqual(("HARD LIMIT / others UNKNOWN", "danger"), summary["Safety status"])
        guards = {label: (value, tone) for label, value, tone in sections["TURRET & PROTECTIONS"]}
        self.assertEqual(("UNKNOWN", "muted"), guards["Target clamped"])
        self.assertEqual(("ACTIVE", "muted"), guards["Equivalent-turn wrap"])
        self.assertEqual(("ACTIVE", "danger"), guards["Hard-limit fault"])
        shooter = {label: (value, tone) for label, value, tone in sections["SHOOTER & RANGE"]}
        self.assertEqual(("101.0%", "danger"), shooter["RPM percentage"])
        self.assertEqual(("UNKNOWN", "muted"), shooter["Feed command"])

    def test_panel_uses_existing_live_motor_and_range_metrics_without_guessing(self):
        frame = live_frame({"turret.velocity_tps": 25, "turret.power": 0.12,
                            "turret.target_rate_deg_s": -10, "turret.raw_distance_in": 80,
                            "turret.fused_distance_in": 82}, 10)
        self.assertEqual(25, frame.value("tur_vel_filt"))
        self.assertEqual(0.12, frame.value("tur_power"))
        self.assertEqual(-10, frame.value("fus_rate_dps"))
        self.assertEqual(80, frame.value("vis_dist_raw_in"))
        self.assertEqual(82, frame.value("fus_dist_in"))
        self.assertIsNone(frame.value("tur_tgt_vel"))

    def test_unknown_hive_states_use_one_explicitly_uncertain_position_per_id(self):
        for tag_id in range(30, 46):
            known = tag_display_position(tag_id, 1)
            self.assertEqual((*hive_tag_position(tag_id, 1)[:2], False), known)
            unknown = tag_display_position(tag_id, -1)
            self.assertTrue(unknown[2])
            self.assertAlmostEqual((hive_tag_position(tag_id, 0)[1] + known[1]) / 2, unknown[1])
            self.assertEqual(unknown, tag_display_position(tag_id, None))
        self.assertIsNone(tag_display_position(29, None))

    def test_velocity_frame_readout_distinguishes_new_legacy_and_missing_samples(self):
        frame = replay_frame({"t_ms": "1000", "odo_velocity_frame_rotated": "1", "odo_rate_valid": "1",
                              "odo_field_vx": "10", "odo_field_vy": "0", "odo_vfwd": "0", "odo_vleft": "-10"})
        sections = dict(View.advanced_sections(frame, None, None, None))
        motion = {label: (value, tone) for label, value, tone in sections["LEAD & ROBOT MOTION"]}
        self.assertEqual(("FIELD -> ROBOT", "good"), motion["Velocity conversion"])
        self.assertEqual(("VALID", "good"), motion["Velocity sample"])
        self.assertEqual(("10.0 / 0.0 in/s", "muted"), motion["Raw field X / Y"])
        frame.values.update(odo_velocity_frame_rotated=0, odo_rate_valid=0)
        text = View.advanced_text(frame, None, None, None)
        self.assertIn("LEGACY / OFF", text)
        self.assertIn("INVALID", text)
        missing = dict(View.advanced_sections(Frame(0), None, None, None))
        motion = {label: value for label, value, tone in missing["LEAD & ROBOT MOTION"]}
        self.assertEqual("UNKNOWN", motion["Velocity conversion"])

    def test_rpm_bar_percentage_and_overshoot_are_independent_of_ready_flag(self):
        frame = Frame(0, values={"shoot_actual_rpm": 2700, "shoot_target_rpm": 3000})
        self.assertEqual((0.9, "below"), rpm_bar_state(frame))
        frame.values.update(shoot_actual_rpm=3000, shoot_at_speed=1)
        self.assertEqual((1, "ready"), rpm_bar_state(frame))
        frame.values["shoot_actual_rpm"] = 3030
        self.assertEqual((1.01, "overshoot"), rpm_bar_state(frame))
        frame.values["shoot_actual_rpm"] = 4500
        self.assertEqual((1.5, "overshoot"), rpm_bar_state(frame))

    def test_rpm_bar_handles_missing_disabled_zero_and_invalid_values(self):
        self.assertEqual((None, "unknown"), rpm_bar_state(Frame(0)))
        for actual in (None, -1, "NaN", "inf"):
            self.assertEqual((None, "unknown"), rpm_bar_state(
                Frame(0, values={"shoot_actual_rpm": actual, "shoot_target_rpm": 3000})))
        for target in (0, -1):
            self.assertEqual((None, "inactive"), rpm_bar_state(
                Frame(0, values={"shoot_actual_rpm": 2000, "shoot_target_rpm": target})))
        self.assertEqual((None, "inactive"), rpm_bar_state(
            Frame(0, values={"shoot_actual_rpm": 3000, "shoot_target_rpm": 3000, "shoot_enabled": 0})))
        self.assertEqual((0, "below"), rpm_bar_state(
            Frame(0, values={"shoot_actual_rpm": 0, "shoot_target_rpm": 3000})))

    def test_indexed_replay_random_access_and_config_pairing(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "run_loop.csv"
            path.write_text('t_ms,odo_x_in,odo_y_in,note\n1000,56,8,"a,b"\n'
                            '1100,57,8,"two\nlines"\n1100,58,8,last\n1200,59,8,end\n'
                            'NaN,60,8,bad\n1300,60\n', encoding="utf-8-sig", newline="\n")
            path.with_name("run_config.txt").write_text("turret.TICKS_PER_DEGREE = 1.77\n", encoding="utf-8")
            recording = ReplayLog(path)
            self.assertEqual(2, recording.skipped_rows)
            self.assertEqual([1, 1.1, 1.1, 1.2], recording.timestamps)
            self.assertEqual(2, recording.index_at(1.1))
            self.assertEqual(0, recording.index_at(-10))
            self.assertEqual(3, recording.index_at(100))
            self.assertEqual(1, recording.history_start(1.2, 0.15))
            self.assertEqual((59, 8), recording.frame(3).poses["odo"])
            self.assertEqual("two\nlines", recording.frame(1).values["note"])
            self.assertEqual("a,b", recording.frame(0).values["note"])
            self.assertEqual(1.77, recording.frame(0).calibration("ticks_per_degree", 2.10))

    def test_indexed_replay_rejects_empty_missing_time_and_backwards_recordings(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "run_loop.csv"
            with self.assertRaises(FileNotFoundError):
                ReplayLog(path)
            for contents in ("", "x\n1\n", "t_ms\nNaN\n", "t_ms\n2000\n1000\n"):
                path.write_text(contents, encoding="utf-8")
                with self.assertRaises(ValueError):
                    ReplayLog(path)

    def test_replay_clock_speed_pause_seek_and_end(self):
        clock = Mock(return_value=10)
        recording = Mock(start=1, end=20)
        player = ReplayPlayer(recording, clock=clock)
        clock.return_value = 12
        self.assertEqual(3, player.position)
        player.set_speed(0.25)
        self.assertEqual(3, player.position)
        clock.return_value = 16
        self.assertEqual(4, player.position)
        player.set_paused(True)
        clock.return_value = 100
        self.assertEqual(4, player.position)
        player.seek(8)
        self.assertTrue(player.paused)
        self.assertEqual(8, player.position)
        player.set_speed(5)
        player.set_paused(False)
        clock.return_value = 101
        self.assertEqual(13, player.position)
        clock.return_value = 105
        self.assertEqual(20, player.position)
        self.assertTrue(player.ended)
        self.assertTrue(player.paused)
        player.seek(-100)
        self.assertEqual(1, player.position)
        player.seek(100)
        self.assertEqual(20, player.position)
        for invalid in (0, -1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                player.set_speed(invalid)
        for invalid in (math.nan, math.inf):
            with self.assertRaises(ValueError):
                player.seek(invalid)

    def test_backward_seek_rebuilds_trails_without_future_pose_and_handles_gaps(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "run_loop.csv"
            path.write_text("t_ms,odo_x_in,odo_y_in\n1000,1,8\n2000,2,8\n30000,30,8\n", encoding="utf-8")
            view = View.__new__(View)
            view.player = ReplayPlayer(ReplayLog(path), clock=lambda: 0)
            view.replay_index = -1
            view.replay_generation = -1
            view.trails = {"odo": [], "vision": [], "fused": []}
            view.latest = {}
            view.overrides = {}
            view.dragging = False
            view.pause_button = Mock()
            view.timeline_position = Mock()
            view.time_readout = Mock()
            view.player.seek(30)
            view.update_replay()
            self.assertEqual((30, 8), view.latest["odo"][1])
            view.player.seek(1.5)
            view.update_replay()
            self.assertEqual((1, (1, 8)), view.latest["odo"])
            self.assertTrue(all(timestamp <= 1.5 for timestamp, position in view.trails["odo"]))
            view.player.seek(20)
            view.update_replay()
            self.assertEqual((2, (2, 8)), view.latest["odo"])


if __name__ == "__main__":
    unittest.main()
