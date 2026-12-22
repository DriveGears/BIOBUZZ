"""Append-only operator shot observations; never modifies the robot CSV."""

from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import time
from uuid import uuid4


OUTCOMES = (
    ("hit", "Hit"), ("left", "Too far left"), ("right", "Too far right"),
    ("low", "Too low"), ("high", "Too high"), ("short", "Short / fell short"),
    ("long", "Long / went past"), ("misfeed", "No exit / misfeed"), ("unclear", "Unclear"),
)
SNAPSHOT_KEYS = (
    "test_range_enabled", "test_range_valid", "test_range_estimate_in", "test_range_selected_in",
    "test_range_age_ms", "test_range_reason", "test_range_feed_allowed",
    "test_solo_trial", "test_solo_route", "test_solo_state", "test_solo_pulses_started",
    "tur_ticks", "tur_requested_target_ticks", "tur_control_target_ticks", "tur_pos_err",
    "tur_vel_filt", "tur_tgt_vel", "tur_power", "tur_auto", "aim_source",
    "tur_target_clamped", "tur_target_wrapped", "tur_near_stall_hold", "tur_hard_limit_fault",
    "fus_valid", "fus_x", "fus_y", "fus_bearing_deg", "fus_dist_in", "fus_rate_dps",
    "fus_prediction_lead_deg", "tur_shot_lead_deg", "odo_speed", "odo_vfwd", "odo_vleft",
    "odo_field_vx", "odo_field_vy", "odo_velocity_frame_rotated", "odo_rate_valid",
    "odo_heading_rate", "vis_dist_in", "vis_dist_raw_in", "vis_dist_frozen_for_shot",
    "vis_selected_cluster_id", "vis_selected_tag_id", "vis_biobuzz_tag_mask", "vis_selected_tag_mask",
    "vpose_red_state", "vpose_blue_state", "vpose_err_in", "vpose_spread_in", "fuse_applied",
    "shoot_enabled", "shoot_actual_rpm", "shoot_target_rpm", "shoot_at_speed", "shoot_power",
    "in_transfer_command", "shot_ready",
)
TUNING_KEYS = (
    "turret.TUNE_VERSION",
    "turret.SHOT_FLIGHT_TIME_MS", "turret.VELOCITY_PREDICTION_LOOKAHEAD_MS",
    "turret.VELOCITY_PREDICTION_TURN_LOOKAHEAD_MS", "turret.VELOCITY_PREDICTION_ENABLED",
    "turret.TRACKING_FEEDFORWARD_POWER", "turret.POSITION_KP", "turret.VELOCITY_KD",
    "turret.TICKS_PER_DEGREE", "turret.AIM_DIRECTION_SIGN", "turret.VISION_POSE_FUSION_ENABLED",
    "turret.ODOMETRY_FIELD_VELOCITY_CONVERSION_ENABLED",
    "shooter.shot_distance_in", "shooter.shot_rpm",
)


def default_notes_path(recording=None):
    if recording is not None:
        path = Path(recording)
        return path.with_name(path.name.removesuffix("_loop.csv") + "_shots.jsonl")
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S_%fZ")
    return Path(__file__).resolve().parents[1] / "logs" / "shot_notes" / f"{timestamp}_live_shots.jsonl"


def shot_anchor(frame, mode, position=None, now=None):
    if mode not in ("live", "replay"):
        raise ValueError("shot note mode must be live or replay")
    if position is not None and not math.isfinite(position):
        raise ValueError("replay time must be finite")
    monotonic_now = time.monotonic() if now is None else now
    age = max(0, monotonic_now - frame.timestamp) if mode == "live" and frame else None
    csv_time = (position if position is not None else frame.timestamp if frame else None) if mode == "replay" else (
        frame.value("recorder_t_ms") / 1000 if frame and frame.value("recorder_t_ms") is not None else None)
    return {
        "captured_at_utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
        "csv_t_ms": None if csv_time is None else csv_time * 1000,
        "telemetry_csv_t_ms": frame.timestamp * 1000 if mode == "replay" and frame else None,
        "laptop_monotonic_s": monotonic_now if mode == "live" else None,
        "telemetry_age_s": age,
        "telemetry_fresh": frame is not None and (mode == "replay" or age <= 1),
        "clock_note": "CSV clock" if csv_time is not None else "LAPTOP CLOCK ONLY: not synchronized to robot CSV",
        "snapshot": {key: frame.value(key) for key in SNAPSHOT_KEYS} if frame else {},
        "poses": {name: list(position) for name, position in frame.poses.items()} if frame else {},
        "heading_deg": frame.heading if frame else None,
        "initial_config_not_live_dashboard": {key: frame.config[key] for key in TUNING_KEYS
                                               if key in frame.config} if frame else {},
    }


def anchor_status(anchor):
    if anchor.get("telemetry_fresh"):
        if anchor.get("csv_t_ms") is not None:
            return "Telemetry available - CSV clock", "#16703a"
        return "Telemetry fresh - laptop clock only, not exact ball-exit time", "#16703a"
    age = anchor.get("telemetry_age_s")
    if isinstance(age, (int, float)) and math.isfinite(age):
        return f"STALE telemetry ({age:.1f}s) - notes still save; do not trust this snapshot", "#b91c1c"
    return "NO TELEMETRY - notes still save without a current robot snapshot", "#b91c1c"


class ShotJournal:
    def __init__(self, path):
        self.path = Path(path).resolve()
        if self.path.suffix.lower() != ".jsonl":
            raise ValueError("shot notes must use a separate .jsonl file, never a robot CSV/config/events file")
        self.events = []
        if self.path.exists():
            with self.path.open(encoding="utf-8-sig") as handle:
                for line_number, line in enumerate(handle, 1):
                    if not line.strip():
                        continue
                    try:
                        event = json.loads(line)
                        self.validate(event)
                    except (ValueError, TypeError) as error:
                        raise ValueError(f"invalid shot notes at line {line_number}; preserve this file and choose a new one") from error
                    self.events.append(event)
        self.size = self.path.stat().st_size if self.path.exists() else 0

    @staticmethod
    def validate(event):
        if (not isinstance(event, dict) or event.get("schema_version") != 1
                or not isinstance(event.get("event_id"), str) or not event["event_id"]):
            raise ValueError("invalid shot-note schema")
        if event.get("event") not in ("mark", "outcome", "void"):
            raise ValueError("unknown shot-note event")
        if not isinstance(event.get("source"), dict) or event["source"].get("mode") not in ("live", "replay"):
            raise ValueError("shot note has no valid source")
        if event["event"] == "void":
            if not isinstance(event.get("target_event_id"), str) or not event["target_event_id"]:
                raise ValueError("correction has no target")
        else:
            if not isinstance(event.get("shot_id"), str) or not event["shot_id"] or not isinstance(event.get("context"), dict):
                raise ValueError("shot note has no shot ID or context")
            anchor = event.get("anchor")
            if not isinstance(anchor, dict) or "csv_t_ms" not in anchor or not isinstance(anchor.get("clock_note"), str):
                raise ValueError("shot note has no timing anchor")
            if event["event"] == "outcome" and event.get("outcome") not in dict(OUTCOMES):
                raise ValueError("shot note has no valid outcome")
        json.dumps(event, allow_nan=False)

    def append(self, event):
        self.validate(event)
        encoded = (json.dumps(event, ensure_ascii=False, allow_nan=False) + "\n").encode("utf-8")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if (self.path.stat().st_size if self.path.exists() else 0) != self.size:
            raise ValueError("notes changed outside this viewer; reopen it before saving")
        with self.path.open("ab") as handle:
            if self.size:
                with self.path.open("rb") as existing:
                    existing.seek(-1, os.SEEK_END)
                    if existing.read(1) != b"\n":
                        raise ValueError("notes end without a newline; preserve the file and choose a new one")
            if handle.write(encoded) != len(encoded):
                raise OSError("incomplete note write; inspect the notes file before retrying")
            handle.flush()
            os.fsync(handle.fileno())
            self.size = handle.tell()
        self.events.append(event)

    @property
    def active_events(self):
        voided = {event["target_event_id"] for event in self.events if event["event"] == "void"}
        return [event for event in self.events if event["event"] != "void" and event["event_id"] not in voided]


class ShotSession:
    def __init__(self, journal, source):
        self.journal = journal
        self.source = dict(source)
        self.session_id = str(uuid4())
        self.pending = None
        self.actions = []

    def event(self, kind, **fields):
        return {
            "schema_version": 1, "event_id": str(uuid4()), "event": kind,
            "saved_at_utc": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "session_id": self.session_id, "source": self.source, **fields,
        }

    def mark(self, anchor, context):
        if self.pending is not None:
            raise ValueError("choose the marked shot's outcome or Undo before marking another release")
        event = self.event("mark", shot_id=str(uuid4()), timing="manual_release_estimate",
                           anchor=anchor, context=dict(context))
        self.journal.append(event)
        self.actions.append((event, self.pending))
        self.pending = event
        return event

    def outcome(self, result, anchor, context):
        if result not in dict(OUTCOMES):
            raise ValueError("unknown shot outcome")
        marked = self.pending
        event = self.event(
            "outcome", shot_id=marked["shot_id"] if marked else str(uuid4()), outcome=result,
            mark_event_id=marked["event_id"] if marked else None,
            timing="manual_release_estimate" if marked else "replay_selection" if self.source["mode"] == "replay"
            else "observation_only_not_release",
            anchor=marked["anchor"] if marked else anchor, observation_anchor=anchor,
            context=marked["context"] if marked else dict(context), observation_context=dict(context))
        self.journal.append(event)
        self.actions.append((event, self.pending))
        self.pending = None
        return event

    def undo(self):
        if not self.actions:
            raise ValueError("no new note to undo in this viewer session")
        previous, pending_before = self.actions[-1]
        event = self.event("void", target_event_id=previous["event_id"])
        self.journal.append(event)
        self.actions.pop()
        self.pending = pending_before
        return event
