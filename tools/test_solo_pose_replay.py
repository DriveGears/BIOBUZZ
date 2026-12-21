import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pose_view_data import live_frame, replay_frame
from shot_notes import shot_anchor


class SoloPoseReplayTest(unittest.TestCase):
    def test_replay_reads_solo_feed_and_raw_coasting_rpm(self):
        frame = replay_frame({"t_ms": "1200", "test_solo_feed_power": "1",
                              "test_solo_feed_ready": "0", "test_solo_raw_rpm": "2400",
                              "shoot_actual_rpm": "3000", "shoot_target_rpm": "3000",
                              "test_solo_trial": "4"})
        self.assertEqual(1, frame.value("in_transfer_command"))
        self.assertEqual(0, frame.value("shot_ready"))
        self.assertEqual(2400, frame.value("shoot_actual_rpm"))
        self.assertEqual(4, shot_anchor(frame, "replay")["snapshot"]["test_solo_trial"])

    def test_existing_teleop_feed_is_not_overridden(self):
        frame = replay_frame({"t_ms": "10", "in_transfer_command": "0",
                              "test_solo_feed_power": "1", "shot_ready": "1",
                              "test_solo_feed_ready": "0", "shoot_actual_rpm": "2950"})
        self.assertEqual(0, frame.value("in_transfer_command"))
        self.assertEqual(1, frame.value("shot_ready"))
        self.assertEqual(2950, frame.value("shoot_actual_rpm"))

    def test_bad_solo_rpm_does_not_replace_usable_legacy_reading(self):
        frame = replay_frame({"t_ms": "10", "test_solo_raw_rpm": "nan", "shoot_actual_rpm": "2950"})
        self.assertEqual(2950, frame.value("shoot_actual_rpm"))

    def test_live_notes_keep_trial_identity_and_robot_clock(self):
        frame = live_frame({"viewer.log_t_ms": 12345, "solo.trial": 7, "solo.route_code": 1,
                            "solo.state_code": 2, "solo.pulses_started": 1}, 50)
        anchor = shot_anchor(frame, "live", now=50.1)
        self.assertEqual(12345, anchor["csv_t_ms"])
        self.assertEqual(7, anchor["snapshot"]["test_solo_trial"])
        self.assertEqual(1, anchor["snapshot"]["test_solo_route"])
        self.assertEqual(2, anchor["snapshot"]["test_solo_state"])
        self.assertEqual(1, anchor["snapshot"]["test_solo_pulses_started"])

    def test_range_comparison_is_consistent_live_and_replay(self):
        values = {"test_range_enabled": 1, "test_range_valid": 1,
                  "test_range_estimate_in": 42.5, "test_range_selected_in": 43,
                  "test_range_age_ms": 180, "test_range_feed_allowed": 1,
                  "test_range_reason": 2}
        live = live_frame({"range.enabled": 1, "range.valid": 1, "range.estimate_in": 42.5,
                           "range.selected_in": 43, "range.age_ms": 180,
                           "range.feed_allowed": 1, "range.reason_code": 2}, 5)
        replay = replay_frame({"t_ms": "5000", **{key: str(value) for key, value in values.items()}})
        for key, value in values.items():
            self.assertEqual(value, live.value(key))
            self.assertEqual(value, replay.value(key))

    def test_legacy_logs_do_not_invent_range_estimates(self):
        for frame in [live_frame({}, 5), replay_frame({"t_ms": "5000", "vis_dist_in": "42"})]:
            self.assertIsNone(frame.value("test_range_enabled"))
            self.assertIsNone(frame.value("test_range_estimate_in"))

    def test_shared_range_columns_work_outside_solo_opmode(self):
        frame = replay_frame({"t_ms": "5000", "tur_range_enabled": "0", "tur_range_valid": "1",
                              "tur_range_estimate_in": "50", "tur_range_selected_in": "49",
                              "tur_range_age_ms": "80", "tur_range_reason": "2"})
        self.assertEqual(0, frame.value("test_range_enabled"))
        self.assertEqual(50, frame.value("test_range_estimate_in"))
        anchor = shot_anchor(frame, "replay")
        self.assertEqual(50, anchor["snapshot"]["test_range_estimate_in"])
        self.assertEqual(2, anchor["snapshot"]["test_range_reason"])


if __name__ == "__main__":
    unittest.main()
