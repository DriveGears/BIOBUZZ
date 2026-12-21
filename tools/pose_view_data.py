"""Shared, headless data interpretation for the live/replay pose viewer."""

from bisect import bisect_left, bisect_right
import csv
from functools import lru_cache
import math
from pathlib import Path
import time
from dataclasses import dataclass, field


TRACKING_STATES = ("MANUAL", "VISION", "LANDMARK", "ODOMETRY", "HOLD", "FAULT")
LIVE_KEYS = {
    "test_range_enabled": "range.enabled",
    "test_range_valid": "range.valid",
    "test_range_estimate_in": "range.estimate_in",
    "test_range_selected_in": "range.selected_in",
    "test_range_age_ms": "range.age_ms",
    "test_range_feed_allowed": "range.feed_allowed",
    "test_range_reason": "range.reason_code",
    "test_solo_trial": "solo.trial",
    "test_solo_route": "solo.route_code",
    "test_solo_state": "solo.state_code",
    "test_solo_pulses_started": "solo.pulses_started",
    "recorder_t_ms": "viewer.log_t_ms",
    "tur_ticks": "turret.current_ticks",
    "tur_control_target_ticks": "turret.target_ticks",
    "tur_requested_target_ticks": "turret.requested_target_ticks",
    "tur_pos_err": "turret.error_ticks",
    "tur_vel_filt": "turret.velocity_tps",
    "tur_power": "turret.power",
    "fus_rate_dps": "turret.target_rate_deg_s",
    "tur_auto": "viewer.auto_aim",
    "aim_source": "viewer.aim_source",
    "tur_target_clamped": "turret.target_clamped",
    "tur_target_wrapped": "viewer.target_wrapped",
    "tur_hard_limit_fault": "turret.hard_limit_fault",
    "tur_near_stall_hold": "viewer.stall_hold",
    "vis_visible": "turret.target_visible",
    "vis_biobuzz_tag_mask": "viewer.visible_tag_mask",
    "vis_selected_tag_mask": "viewer.selected_tag_mask",
    "vis_selected_cluster_id": "turret.cluster_first_id",
    "vis_selected_tag_id": "turret.selected_tag_id",
    "landmark_active": "turret.landmark_active",
    "landmark_source_cluster": "turret.landmark_source_cluster",
    "fus_valid": "turret.field_memory_valid",
    "fus_x": "turret.field_target_x_in",
    "fus_y": "turret.field_target_y_in",
    "fus_prediction_lead_deg": "turret.prediction_lead_deg",
    "tur_shot_lead_deg": "viewer.shot_lead_deg",
    "odo_speed": "turret.robot_speed_in_s",
    "odo_field_vx": "viewer.field_velocity_x_in_s",
    "odo_field_vy": "viewer.field_velocity_y_in_s",
    "odo_velocity_frame_rotated": "viewer.velocity_frame_rotated",
    "odo_rate_valid": "viewer.odometry_rate_valid",
    "odo_heading_rate": "viewer.heading_rate_deg_s",
    "odo_x_in": "viewer.aim_x_in",
    "odo_y_in": "viewer.aim_y_in",
    "vis_dist_in": "turret.shooter_distance_in",
    "vis_dist_raw_in": "turret.raw_distance_in",
    "fus_dist_in": "turret.fused_distance_in",
    "vis_dist_frozen_for_shot": "turret.distance_shot_freeze",
    "vpose_red_state": "viewer.red_hive_state",
    "vpose_blue_state": "viewer.blue_hive_state",
    "vpose_tags": "vision_pose.tags",
    "vpose_spread_in": "viewer.vision_spread_in",
    "vpose_err_in": "vision_pose.err_in",
    "fuse_applied": "viewer.fusion_applied",
    "fuse_sigma_in": "pose.fused_sigma",
    "shoot_target_rpm": "shooter.target_rpm",
    "shoot_actual_rpm": "shooter.actual_rpm",
    "shoot_at_speed": "shooter.ready",
    "shoot_power": "shooter.power",
    "shoot_enabled": "viewer.shooter_enabled",
    "in_transfer_command": "transfer.command",
    "shot_ready": "transfer.shot_ready",
    "ticks_per_degree": "viewer.ticks_per_degree",
    "aim_direction_sign": "viewer.aim_direction_sign",
    "pivot_forward_in": "viewer.pivot_forward_in",
    "pivot_left_in": "viewer.pivot_left_in",
}


def number(data, key):
    try:
        value = float(data[key])
        return value if math.isfinite(value) else None
    except (KeyError, TypeError, ValueError):
        return None


def point(data, x_key, y_key):
    x_value, y_value = number(data, x_key), number(data, y_key)
    return (x_value, y_value) if x_value is not None and y_value is not None else None


def mask_ids(value):
    if value is None or not math.isfinite(value) or value < 0 or value != int(value):
        return None
    return {tag_id for tag_id in range(30, 46) if int(value) & (1 << (tag_id - 30))}


def cluster_ids(first_id):
    return set(range(int(first_id), int(first_id) + 4)) if first_id in (30, 34, 38, 42) else set()


@dataclass
class Frame:
    timestamp: float
    poses: dict = field(default_factory=dict)
    heading: float | None = None
    values: dict = field(default_factory=dict)
    config: dict = field(default_factory=dict)

    def value(self, key):
        return number(self.values, key)

    @property
    def tracking_state(self):
        state = self.value("aim_source")
        if state is None or state != int(state) or not 0 <= state < len(TRACKING_STATES):
            return "UNKNOWN"
        return TRACKING_STATES[int(state)]

    @property
    def visible_tags(self):
        return mask_ids(self.value("vis_biobuzz_tag_mask"))

    @property
    def selected_tags(self):
        return mask_ids(self.value("vis_selected_tag_mask"))

    @property
    def tracking_tags(self):
        if self.tracking_state == "VISION" and self.value("vis_visible") == 1:
            return self.selected_tags
        if self.tracking_state == "LANDMARK" and self.value("landmark_active") == 1:
            if self.visible_tags is None:
                return None
            return self.visible_tags & cluster_ids(self.value("landmark_source_cluster"))
        if self.tracking_state in ("MANUAL", "ODOMETRY", "HOLD", "FAULT"):
            return set()
        return None

    def calibration(self, key, default):
        live_value = self.value(key)
        if live_value is not None:
            return live_value
        config_keys = {
            "ticks_per_degree": "turret.TICKS_PER_DEGREE",
            "aim_direction_sign": "turret.AIM_DIRECTION_SIGN",
            "pivot_forward_in": "odometry.turret_pivot_forward_in",
            "pivot_left_in": "odometry.turret_pivot_left_in",
        }
        config_value = number(self.config, config_keys[key])
        return default if config_value is None else config_value

    def aim_origin(self):
        position = point(self.values, "odo_x_in", "odo_y_in") or self.poses.get("odo")
        if position is None or self.heading is None:
            return None
        heading_rad = math.radians(self.heading)
        forward = self.calibration("pivot_forward_in", 0)
        left = self.calibration("pivot_left_in", 0)
        return (position[0] + forward * math.cos(heading_rad) - left * math.sin(heading_rad),
                position[1] + forward * math.sin(heading_rad) + left * math.cos(heading_rad))

    def turret_heading(self, ticks_key):
        ticks = self.value(ticks_key)
        ticks_per_degree = self.calibration("ticks_per_degree", 2.10)
        direction = self.calibration("aim_direction_sign", 1)
        if ticks is None or self.heading is None or ticks_per_degree <= 0 or direction not in (-1, 1):
            return None
        return self.heading - ticks / (ticks_per_degree * direction)

    def saved_target(self):
        if self.value("fus_valid") != 1:
            return None
        return point(self.values, "fus_x", "fus_y")


def live_frame(data, timestamp):
    poses = {}
    for name in ("odo", "vision", "fused"):
        position = point(data, f"pose.{name}_x", f"pose.{name}_y")
        if position is not None:
            poses[name] = position
    values = {key: data[source] for key, source in LIVE_KEYS.items() if source in data}
    return Frame(timestamp, poses, number(data, "pose.odo_h_deg"), values)


def replay_frame(row, config=None):
    timestamp = number(row, "t_ms")
    if timestamp is None:
        return None
    poses = {}
    raw = point(row, "odo_raw_x_in", "odo_raw_y_in")
    position = raw or point(row, "odo_x_in", "odo_y_in")
    if position is not None:
        poses["odo"] = position
    if number(row, "vpose_valid") == 1:
        position = point(row, "vpose_x_in", "vpose_y_in")
        if position is not None:
            poses["vision"] = position
    if number(row, "fuse_seeded") == 1:
        position = point(row, "fuse_x_in", "fuse_y_in")
        if position is not None:
            poses["fused"] = position
    values = dict(row)
    for canonical_key, solo_key in (("in_transfer_command", "test_solo_feed_power"),
                                     ("shot_ready", "test_solo_feed_ready")):
        if canonical_key not in values and solo_key in values:
            values[canonical_key] = values[solo_key]
    for key, value in row.items():
        if key.startswith("tur_range_"):
            values.setdefault("test_range_" + key.removeprefix("tur_range_"), value)
    if number(row, "test_solo_raw_rpm") is not None:
        values["shoot_actual_rpm"] = row["test_solo_raw_rpm"]
    values["raw_pose_available"] = int(raw is not None)
    return Frame(timestamp / 1000, poses, number(row, "odo_heading_deg"), values, config or {})


def load_config(path):
    config = {}
    try:
        with open(path, encoding="utf-8-sig") as handle:
            for line in handle:
                if " = " in line:
                    key, value = line.rstrip().split(" = ", 1)
                    config[key] = value
    except FileNotFoundError:
        pass
    return config


def hive_tag_position(tag_id, state):
    if tag_id not in range(30, 46) or state not in (0, 1):
        return None
    far = 34 <= tag_id <= 41
    hive_x = 59.25 if tag_id < 38 else 84.75
    offsets = (-6.5, -2.75, 2.75, 6.5)
    half_length = 42.91 / 2
    pitch = math.radians(30)
    below_pivot = ((43.95 - 30.6) - half_length * math.sin(pitch)) / math.cos(pitch)
    from_pivot = half_length - (9.938 - 2.75)
    angle = pitch if state == 0 else -pitch
    side = 1 if far else -1
    x_value = hive_x + (-1 if far else 1) * offsets[(tag_id - 30) % 4]
    y_value = 72 + side * from_pivot * math.cos(angle) + below_pivot * math.sin(angle)
    z_value = 43.95 + side * from_pivot * math.sin(angle) - below_pivot * math.cos(angle)
    return x_value, y_value, z_value


def ray_endpoint(origin, heading_deg, length):
    heading_rad = math.radians(heading_deg)
    return (origin[0] + length * math.cos(heading_rad),
            origin[1] + length * math.sin(heading_rad))


def hive_state_label(state):
    return {1: "near UP / far DOWN", 0: "near DOWN / far UP"}.get(state, "UNKNOWN")


def tag_display_position(tag_id, state):
    known = hive_tag_position(tag_id, state)
    if known is not None:
        return known[0], known[1], False
    near_up = hive_tag_position(tag_id, 1)
    far_up = hive_tag_position(tag_id, 0)
    if near_up is None:
        return None
    return (near_up[0] + far_up[0]) / 2, (near_up[1] + far_up[1]) / 2, True


def rpm_bar_state(frame):
    actual = frame.value("shoot_actual_rpm")
    target = frame.value("shoot_target_rpm")
    if frame.value("shoot_enabled") == 0 or (target is not None and target <= 0):
        return None, "inactive"
    if actual is None or target is None or actual < 0:
        return None, "unknown"
    fraction = actual / target
    if not math.isfinite(fraction):
        return None, "unknown"
    if fraction > 1:
        return fraction, "overshoot"
    return fraction, "ready" if frame.value("shoot_at_speed") == 1 else "below"


def csv_records(handle):
    return csv.reader((line.decode("utf-8-sig") for line in iter(handle.readline, b"")), strict=True)


class ReplayLog:
    def __init__(self, path, config_path=None, overrides=None):
        self.path = Path(path)
        config_file = config_path or self.path.with_name(
            self.path.name.removesuffix("_loop.csv") + "_config.txt")
        self.config = load_config(config_file)
        self.config.update(overrides or {})
        self.offsets = []
        self.timestamps = []
        self.skipped_rows = 0
        with self.path.open("rb") as handle:
            records = csv_records(handle)
            self.columns = next(records, [])
            if "t_ms" not in self.columns:
                raise ValueError("recording has no t_ms column")
            time_column = self.columns.index("t_ms")
            while True:
                offset = handle.tell()
                values = next(records, None)
                if values is None:
                    break
                timestamp = number({"time": values[time_column]}, "time") if len(values) == len(self.columns) else None
                if timestamp is None:
                    self.skipped_rows += 1
                    continue
                timestamp /= 1000
                if self.timestamps and timestamp < self.timestamps[-1]:
                    raise ValueError("recording timestamps run backwards")
                self.offsets.append(offset)
                self.timestamps.append(timestamp)
        if not self.timestamps:
            raise ValueError("recording has no usable rows")

    @property
    def start(self):
        return self.timestamps[0]

    @property
    def end(self):
        return self.timestamps[-1]

    def index_at(self, timestamp):
        return max(0, min(len(self.timestamps) - 1, bisect_right(self.timestamps, timestamp) - 1))

    def history_start(self, timestamp, seconds):
        return max(0, bisect_left(self.timestamps, timestamp - seconds))

    @lru_cache(maxsize=1024)
    def frame(self, index):
        with self.path.open("rb") as handle:
            handle.seek(self.offsets[index])
            values = next(csv_records(handle), [])
        if len(values) != len(self.columns):
            raise ValueError("recording changed after it was indexed; reopen it")
        frame = replay_frame(dict(zip(self.columns, values)), self.config)
        if frame is None or frame.timestamp != self.timestamps[index]:
            raise ValueError("recording changed after it was indexed; reopen it")
        return frame


class ReplayPlayer:
    def __init__(self, recording, speed=1, clock=time.monotonic):
        self.recording = recording
        self.clock = clock
        self._position = recording.start
        self._anchor = clock()
        self._paused = False
        self._speed = 1
        self.generation = 0
        self.set_speed(speed)

    @property
    def position(self):
        elapsed = 0 if self._paused else max(0, self.clock() - self._anchor) * self._speed
        return min(self.recording.end, self._position + elapsed)

    @property
    def ended(self):
        return self.position >= self.recording.end

    @property
    def paused(self):
        return self._paused or self.ended

    @property
    def speed(self):
        return self._speed

    def set_speed(self, speed):
        if not math.isfinite(speed) or speed <= 0:
            raise ValueError("replay speed must be finite and greater than zero")
        self._position = self.position
        self._anchor = self.clock()
        self._speed = speed

    def set_paused(self, paused):
        self._position = self.position
        self._anchor = self.clock()
        self._paused = paused

    def seek(self, timestamp):
        if not math.isfinite(timestamp):
            raise ValueError("seek time must be finite")
        self._position = max(self.recording.start, min(self.recording.end, timestamp))
        self._anchor = self.clock()
        self.generation += 1
