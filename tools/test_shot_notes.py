"""Shot annotation regression tests: python -I tools/test_shot_notes.py."""

import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pose_view_data import Frame
from shot_notes import ShotJournal, ShotSession, default_notes_path, shot_anchor


class ShotNotesTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "run_shots.jsonl"
        self.session = ShotSession(ShotJournal(self.path), {"mode": "replay", "log": "run_loop.csv"})
        self.frame = Frame(43.9, poses={"odo": (56, 8)}, heading=90,
                           values={"shoot_actual_rpm": 3000, "shoot_target_rpm": 2975},
                           config={"turret.SHOT_FLIGHT_TIME_MS": "600"})
        self.anchor = shot_anchor(self.frame, "replay", 43.94)
        self.context = {"trial": "flight=650", "motion": "slow left strafe", "ball": "2/3",
                        "reference": "Behind shooter toward target", "note": "Edward: é / near CELL"}

    def test_default_paths_pair_with_replay_and_keep_live_notes_on_laptop(self):
        self.assertEqual("run_shots.jsonl", default_notes_path("run_loop.csv").name)
        live = default_notes_path()
        self.assertEqual("shot_notes", live.parent.name)
        self.assertEqual("logs", live.parent.parent.name)
        self.assertTrue(live.name.endswith("_live_shots.jsonl"))

    def test_replay_anchor_preserves_selected_time_and_actual_telemetry_sample(self):
        self.assertEqual(43940, self.anchor["csv_t_ms"])
        self.assertEqual(43900, self.anchor["telemetry_csv_t_ms"])
        self.assertIsNone(self.anchor["laptop_monotonic_s"])
        self.assertTrue(self.anchor["telemetry_fresh"])
        self.assertEqual(3000, self.anchor["snapshot"]["shoot_actual_rpm"])
        self.assertEqual("600", self.anchor["initial_config_not_live_dashboard"]["turret.SHOT_FLIGHT_TIME_MS"])

    def test_live_clock_is_not_misrepresented_as_robot_csv_time(self):
        anchor = shot_anchor(self.frame, "live", now=44.2)
        self.assertIsNone(anchor["csv_t_ms"])
        self.assertIsNone(anchor["telemetry_csv_t_ms"])
        self.assertEqual(44.2, anchor["laptop_monotonic_s"])
        self.assertIn("not synchronized", anchor["clock_note"])
        self.assertTrue(anchor["telemetry_fresh"])
        stale = shot_anchor(self.frame, "live", now=46)
        self.assertFalse(stale["telemetry_fresh"])
        self.assertAlmostEqual(2.1, stale["telemetry_age_s"])

    def test_optional_explicit_robot_clock_and_missing_telemetry(self):
        self.frame.values["recorder_t_ms"] = 12345
        self.assertEqual(12345, shot_anchor(self.frame, "live", now=44)["csv_t_ms"])
        missing = shot_anchor(None, "live", now=44)
        self.assertFalse(missing["telemetry_fresh"])
        self.assertIsNone(missing["csv_t_ms"])
        self.assertEqual({}, missing["snapshot"])
        for invalid in (math.nan, math.inf):
            with self.assertRaises(ValueError):
                shot_anchor(self.frame, "replay", invalid)

    def test_notes_never_overwrite_a_raw_log_or_use_its_extension(self):
        raw = self.path.with_name("run_loop.csv")
        original = b"t_ms,shoot_actual_rpm\n1000,3000\n"
        raw.write_bytes(original)
        for path in (raw, self.path.with_suffix(".txt"), self.path.with_suffix(".log")):
            with self.assertRaises(ValueError):
                ShotJournal(path)
        self.session.outcome("right", self.anchor, self.context)
        self.assertEqual(original, raw.read_bytes())

    def test_outcome_is_immediately_flushed_utf8_json_and_survives_reopen(self):
        with patch("shot_notes.os.fsync", wraps=__import__("os").fsync) as flush:
            event = self.session.outcome("left", self.anchor, self.context)
        flush.assert_called_once()
        saved = json.loads(self.path.read_text(encoding="utf-8"))
        self.assertEqual(event, saved)
        self.assertEqual(self.context, saved["context"])
        self.assertEqual("replay_selection", saved["timing"])
        self.assertEqual([saved], ShotJournal(self.path).events)

    def test_marked_release_stays_attached_after_delayed_outcome(self):
        marked = self.session.mark(self.anchor, self.context)
        after = shot_anchor(self.frame, "replay", 46)
        event = self.session.outcome("right", after, {**self.context, "trial": "changed after release"})
        self.assertEqual(marked["shot_id"], event["shot_id"])
        self.assertEqual(marked["event_id"], event["mark_event_id"])
        self.assertEqual(43940, event["anchor"]["csv_t_ms"])
        self.assertEqual(46000, event["observation_anchor"]["csv_t_ms"])
        self.assertEqual(self.context, event["context"])
        self.assertEqual("changed after release", event["observation_context"]["trial"])
        self.assertIsNone(self.session.pending)

    def test_unmarked_live_result_is_observation_not_an_automatic_release(self):
        session = ShotSession(self.session.journal, {"mode": "live", "endpoint": "192.168.43.1:8000"})
        event = session.outcome("hit", shot_anchor(self.frame, "live", now=44), self.context)
        self.assertEqual("observation_only_not_release", event["timing"])
        self.assertIsNone(event["mark_event_id"])
        self.assertIsNone(event["anchor"]["csv_t_ms"])

    def test_new_results_have_distinct_shot_ids_not_invented_burst_counts(self):
        first = self.session.outcome("hit", self.anchor, self.context)
        second = self.session.outcome("low", self.anchor, self.context)
        self.assertNotEqual(first["shot_id"], second["shot_id"])
        self.assertEqual("2/3", second["context"]["ball"])

    def test_second_pending_mark_is_rejected_without_losing_the_first(self):
        marked = self.session.mark(self.anchor, self.context)
        before = self.path.read_bytes()
        with self.assertRaises(ValueError):
            self.session.mark(self.anchor, self.context)
        self.assertEqual(marked, self.session.pending)
        self.assertEqual(before, self.path.read_bytes())

    def test_undo_appends_a_correction_and_restores_pending_release(self):
        marked = self.session.mark(self.anchor, self.context)
        wrong = self.session.outcome("left", self.anchor, self.context)
        corrected = self.session.undo()
        self.assertEqual(wrong["event_id"], corrected["target_event_id"])
        self.assertEqual(marked, self.session.pending)
        right = self.session.outcome("right", self.anchor, self.context)
        active = self.session.journal.active_events
        self.assertEqual([marked, right], active)
        self.assertEqual(4, len(ShotJournal(self.path).events))

    def test_failed_write_does_not_claim_saved_or_clear_pending_release(self):
        marked = self.session.mark(self.anchor, self.context)
        with patch.object(self.session.journal, "append", side_effect=PermissionError("read only")):
            with self.assertRaises(PermissionError):
                self.session.outcome("right", self.anchor, self.context)
        self.assertEqual(marked, self.session.pending)
        self.assertEqual(1, len(self.session.journal.events))

    def test_reopened_journal_appends_without_discarding_existing_notes(self):
        self.session.outcome("short", self.anchor, self.context)
        original = self.path.read_bytes()
        reopened = ShotSession(ShotJournal(self.path), {"mode": "replay", "log": "run_loop.csv"})
        reopened.outcome("long", self.anchor, self.context)
        self.assertTrue(self.path.read_bytes().startswith(original))
        self.assertEqual(2, len(ShotJournal(self.path).active_events))
        another_viewer = ShotSession(reopened.journal, reopened.source)
        with self.assertRaises(ValueError):
            another_viewer.undo()

    def test_malformed_or_foreign_file_is_preserved_and_rejected(self):
        for text in ('{"event":', '{"schema_version":99}\n', '{}\n'):
            self.path.write_text(text, encoding="utf-8")
            original = self.path.read_bytes()
            with self.assertRaises(ValueError):
                ShotJournal(self.path)
            self.assertEqual(original, self.path.read_bytes())

    def test_external_edits_and_missing_newline_are_not_silently_overwritten(self):
        self.session.outcome("hit", self.anchor, self.context)
        with self.path.open("a", encoding="utf-8") as handle:
            handle.write("\n")
        with self.assertRaises(ValueError):
            self.session.outcome("hit", self.anchor, self.context)
        text = self.path.read_text(encoding="utf-8").strip()
        self.path.write_text(text, encoding="utf-8")
        reopened = ShotSession(ShotJournal(self.path), {"mode": "replay"})
        with self.assertRaises(ValueError):
            reopened.outcome("low", self.anchor, self.context)
        self.assertEqual(text, self.path.read_text(encoding="utf-8"))

    def test_invalid_outcome_and_nonfinite_payload_do_not_write(self):
        with self.assertRaises(ValueError):
            self.session.outcome("made up", self.anchor, self.context)
        with self.assertRaises(ValueError):
            self.session.outcome("hit", {**self.anchor, "csv_t_ms": math.nan}, self.context)
        self.assertFalse(self.path.exists())


if __name__ == "__main__":
    unittest.main()
