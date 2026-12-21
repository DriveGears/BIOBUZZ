"""Offline connection and stale-note tests: python -I tools/test_live_pose_source.py."""

import json
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from live_pose_view import LIVE_TELEMETRY_TIMEOUT_S, WebSocket, live_source
from pose_view_data import replay_frame
from shot_notes import anchor_status, shot_anchor
from shot_notes_panel import ShotNotesPanel


HANDSHAKE = b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\n\r\n"


def server_frame(payload, opcode=1, final=True):
    if isinstance(payload, str):
        payload = payload.encode()
    first_byte = (0x80 if final else 0) | opcode
    if len(payload) < 126:
        header = struct.pack("!BB", first_byte, len(payload))
    elif len(payload) < 65536:
        header = struct.pack("!BBH", first_byte, 126, len(payload))
    else:
        header = struct.pack("!BBQ", first_byte, 127, len(payload))
    return header + payload


class FakeClock:
    def __init__(self):
        self.value = 10.0

    def __call__(self):
        return self.value


class FakeSocket:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.timeouts = []
        self.sent = []
        self.closed = False

    def settimeout(self, timeout):
        self.timeouts.append(timeout)

    def recv(self, count):
        if not self.chunks:
            raise TimeoutError("silent socket")
        chunk = self.chunks.pop(0)
        if isinstance(chunk, Exception):
            raise chunk
        if len(chunk) > count:
            self.chunks.insert(0, chunk[count:])
        return chunk[:count]

    def sendall(self, payload):
        self.sent.append(payload)

    def close(self):
        self.closed = True


class FakeStop:
    def __init__(self, clock, retry_limit=1):
        self.clock = clock
        self.retry_limit = retry_limit
        self.retries = 0
        self.stopped = False

    def is_set(self):
        return self.stopped

    def wait(self, seconds):
        self.clock.value += seconds
        self.retries += 1
        if self.retries >= self.retry_limit:
            self.stopped = True


class RecordingQueue:
    def __init__(self, stop, frame_limit=None):
        self.stop = stop
        self.frame_limit = frame_limit
        self.items = []

    def put(self, item):
        self.items.append(item)
        if self.frame_limit is not None:
            if sum(kind == "frame" for kind, payload in self.items) >= self.frame_limit:
                self.stop.stopped = True


class LivePoseSourceTest(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        clock_patch = patch("live_pose_view.time.monotonic", self.clock)
        clock_patch.start()
        self.addCleanup(clock_patch.stop)

    def connection(self, actions):
        connection = Mock()
        actions = list(actions)

        def receive(deadline=None):
            self.assertIsNotNone(deadline)
            delay, payload = actions.pop(0)
            self.clock.value += delay
            if isinstance(payload, Exception):
                raise payload
            return json.dumps(payload)

        connection.recv_text.side_effect = receive
        return connection

    def test_handshake_retains_buffered_frame_and_bounded_timeout(self):
        transport = FakeSocket([HANDSHAKE + server_frame('{"ready":true}')])
        with patch("live_pose_view.socket.create_connection", return_value=transport):
            connection = WebSocket("robot", 8000)
        self.assertEqual('{"ready":true}', connection.recv_text())
        self.assertTrue(all(0 < timeout <= 5 for timeout in transport.timeouts))
        self.assertFalse(transport.closed)

    def test_failed_handshakes_close_the_socket(self):
        for chunks in ([b"HTTP/1.1 403 Forbidden\r\n\r\n"], [b""], [TimeoutError("silent")]):
            with self.subTest(chunks=chunks):
                transport = FakeSocket(chunks)
                with patch("live_pose_view.socket.create_connection", return_value=transport):
                    with self.assertRaises(OSError):
                        WebSocket("robot", 8000)
                self.assertTrue(transport.closed)

    def test_fragmented_message_answers_ping_and_preserves_continuation(self):
        payload = server_frame("hel", final=False) + server_frame("check", opcode=9)
        payload += server_frame("lo", opcode=0)
        transport = FakeSocket([HANDSHAKE + payload])
        with patch("live_pose_view.socket.create_connection", return_value=transport):
            connection = WebSocket("robot", 8000)
        self.assertEqual("hello", connection.recv_text())
        pong = transport.sent[-1]
        self.assertEqual(0x8A, pong[0])
        self.assertTrue(pong[1] & 0x80)
        mask = pong[2:6]
        decoded = bytes(value ^ mask[index % 4] for index, value in enumerate(pong[6:]))
        self.assertEqual(b"check", decoded)

    def test_extended_payload_lengths_and_chunked_reads(self):
        for size in (126, 70000):
            with self.subTest(size=size):
                payload = "a" * size
                transport = FakeSocket([HANDSHAKE, server_frame(payload)])
                with patch("live_pose_view.socket.create_connection", return_value=transport):
                    connection = WebSocket("robot", 8000)
                self.assertEqual(payload, connection.recv_text())

    def test_read_uses_remaining_deadline_and_times_out_on_partial_frame(self):
        transport = FakeSocket([HANDSHAKE, b"\x81\x05he", TimeoutError("partial message")])
        with patch("live_pose_view.socket.create_connection", return_value=transport):
            connection = WebSocket("robot", 8000)
        with self.assertRaises(TimeoutError):
            connection.recv_text(deadline=self.clock.value + 2)
        self.assertEqual(2, transport.timeouts[-1])

    def test_expired_deadline_rejects_even_a_buffered_message(self):
        transport = FakeSocket([HANDSHAKE + server_frame("old")])
        with patch("live_pose_view.socket.create_connection", return_value=transport):
            connection = WebSocket("robot", 8000)
        with self.assertRaises(TimeoutError):
            connection.recv_text(deadline=self.clock.value)

    def test_silent_connection_reconnects_and_only_new_packet_is_timestamped(self):
        first = self.connection([(0, TimeoutError("stalled read"))])
        second = self.connection([(.5, {"type": "RECEIVE_TELEMETRY", "telemetry": [
            {"data": {"pose.odo_x": 56, "pose.odo_y": 8}}]})])
        stop = FakeStop(self.clock, retry_limit=2)
        output = RecordingQueue(stop, frame_limit=1)
        with patch("live_pose_view.WebSocket", side_effect=[first, second]) as factory:
            live_source("robot", 8000, output, False, stop)
        self.assertEqual(2, factory.call_count)
        first.sock.close.assert_called_once()
        second.sock.close.assert_called_once()
        frames = [payload for kind, payload in output.items if kind == "frame"]
        self.assertEqual(1, len(frames))
        self.assertEqual((56, 8), frames[0].poses["odo"])
        self.assertEqual(11.5, frames[0].timestamp)
        self.assertTrue(any("retrying" in payload for kind, payload in output.items if kind == "status"))

    def test_status_only_or_empty_packets_do_not_keep_stale_telemetry_alive(self):
        for response in ({"type": "RECEIVE_ROBOT_STATUS"},
                         {"type": "RECEIVE_TELEMETRY", "telemetry": []},
                         {"type": "RECEIVE_TELEMETRY", "telemetry": [{"data": {}}, None]}):
            with self.subTest(response=response):
                self.clock.value = 10
                connection = self.connection([(1, response)] * 6)
                stop = FakeStop(self.clock)
                output = RecordingQueue(stop)
                with patch("live_pose_view.WebSocket", return_value=connection):
                    live_source("robot", 8000, output, False, stop)
                self.assertFalse(any(kind == "frame" for kind, payload in output.items))
                self.assertEqual(5, connection.recv_text.call_count)
                connection.sock.close.assert_called_once()
                self.assertTrue(any("no Dashboard telemetry" in payload
                                    for kind, payload in output.items if kind == "status"))

    def test_fresh_packets_extend_watchdog_without_reconnect(self):
        response = {"type": "RECEIVE_TELEMETRY", "telemetry": [
            {"data": {"pose.odo_x": 56, "pose.odo_y": 8}}]}
        connection = self.connection([(4, response), (4, response)])
        stop = FakeStop(self.clock)
        output = RecordingQueue(stop, frame_limit=2)
        with patch("live_pose_view.WebSocket", return_value=connection) as factory:
            live_source("robot", 8000, output, False, stop)
        factory.assert_called_once_with("robot", 8000, timeout=LIVE_TELEMETRY_TIMEOUT_S)
        self.assertEqual([15, 19], [call.kwargs["deadline"] for call in connection.recv_text.call_args_list])
        self.assertEqual([14, 18], [frame.timestamp for kind, frame in output.items if kind == "frame"])

    def test_malformed_message_reconnects_instead_of_killing_thread(self):
        for payload in ([], {"type": "RECEIVE_TELEMETRY", "telemetry": {}}):
            with self.subTest(payload=payload):
                connection = self.connection([(0, payload)])
                stop = FakeStop(self.clock)
                output = RecordingQueue(stop)
                with patch("live_pose_view.WebSocket", return_value=connection):
                    live_source("robot", 8000, output, False, stop)
                connection.sock.close.assert_called_once()
                self.assertTrue(any("retrying" in payload
                                    for kind, payload in output.items if kind == "status"))

    def test_stop_before_connection_performs_no_network_work(self):
        stop = FakeStop(self.clock)
        stop.stopped = True
        with patch("live_pose_view.WebSocket") as factory:
            live_source("robot", 8000, RecordingQueue(stop), False, stop)
        factory.assert_not_called()


class ShotTelemetryStatusTest(unittest.TestCase):
    def test_replay_notes_capture_recorded_shot_table_without_inventing_legacy_values(self):
        config = {"shooter.shot_distance_in": "[30.0, 50.0, 70.0]",
                  "shooter.shot_rpm": "[3000.0, 3025.0, 3050.0]"}
        frame = replay_frame({"t_ms": "1000"}, config)
        self.assertEqual(config, shot_anchor(frame, "replay")["initial_config_not_live_dashboard"])
        legacy = replay_frame({"t_ms": "1000"})
        self.assertEqual({}, shot_anchor(legacy, "replay")["initial_config_not_live_dashboard"])

    def test_fresh_live_clock_is_not_presented_as_csv_time(self):
        text, color = anchor_status({"telemetry_fresh": True, "csv_t_ms": None})
        self.assertIn("laptop clock only", text)
        self.assertEqual("#16703a", color)

    def test_replay_uses_csv_clock(self):
        text, color = anchor_status({"telemetry_fresh": True, "csv_t_ms": 1000})
        self.assertIn("CSV clock", text)
        self.assertEqual("#16703a", color)

    def test_stale_and_missing_snapshots_are_red_not_fresh(self):
        text, color = anchor_status({"telemetry_fresh": False, "telemetry_age_s": 12.5})
        self.assertIn("STALE telemetry (12.5s)", text)
        self.assertIn("notes still save", text)
        self.assertEqual("#b91c1c", color)
        text, color = anchor_status({})
        self.assertIn("NO TELEMETRY", text)
        self.assertEqual("#b91c1c", color)

    def test_note_panel_updates_health_without_saving_any_observation(self):
        panel = ShotNotesPanel.__new__(ShotNotesPanel)
        panel.anchor_provider = Mock(return_value={"telemetry_fresh": False, "telemetry_age_s": 8})
        panel.telemetry_status = Mock()
        panel.window = Mock()
        panel.session = Mock()
        panel.refresh_telemetry()
        self.assertIn("STALE", panel.telemetry_status.config.call_args.kwargs["text"])
        panel.window.after.assert_called_once_with(500, panel.refresh_telemetry)
        self.assertEqual([], panel.session.mock_calls)

    def test_note_panel_reports_read_failure_and_keeps_polling(self):
        panel = ShotNotesPanel.__new__(ShotNotesPanel)
        panel.anchor_provider = Mock(side_effect=ValueError("unreadable replay"))
        panel.telemetry_status = Mock()
        panel.window = Mock()
        panel.refresh_telemetry()
        self.assertIn("UNAVAILABLE", panel.telemetry_status.config.call_args.kwargs["text"])
        panel.window.after.assert_called_once_with(500, panel.refresh_telemetry)


if __name__ == "__main__":
    unittest.main()
