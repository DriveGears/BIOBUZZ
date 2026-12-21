#!/usr/bin/env python3
"""Simple/advanced field view of odometry, vision and shadow/applied fusion.

LIVE (laptop on the robot Wi-Fi 20261-RC, a TeleOp running):
    python3 -I tools/live_pose_view.py
    python3 -I tools/live_pose_view.py --mode advanced
    python3 -I tools/live_pose_view.py --host 192.168.43.1 --port 8000 --raw   # debug the stream
It listens to FTC Dashboard's WebSocket (the same stream the dashboard web page uses) and reads
the pose.* numbers the TeleOp puts in every packet. No browser and no extra packages needed.

REPLAY a log from logs/hub/ (no robot needed):
    python3 -I tools/live_pose_view.py --log logs/hub/<run>_teleop_loop.csv [--speed 2]

Field: Pedro frame, (0,0) = audience/red corner (bottom left), +x toward blue, +y to the far wall.
White = odometry, magenta = vision, green = fused. Trails show the last seconds.
Advanced mode adds mapped tags, inferred HIVE states, saved target and actual/commanded
turret rays. Replay uses the matching *_config.txt when present. Missing telemetry stays
UNKNOWN rather than being guessed. See tools/POSE_VIEWER.md for controls and live fields.
"""
import argparse
import base64
import csv
import json
import math
import os
import queue
import socket
import struct
import sys
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox
from tkinter.scrolledtext import ScrolledText

sys.path.insert(0, str(Path(__file__).resolve().parent))
from pose_view_data import (ReplayLog, ReplayPlayer, cluster_ids, hive_state_label, live_frame,
                            ray_endpoint, rpm_bar_state, tag_display_position)
from shot_notes import ShotJournal, ShotSession, default_notes_path, shot_anchor
from shot_notes_panel import ShotNotesPanel
from pose_viewer_desktop import WindowsFileDrop, csv_path

FIELD_IN = 144.0
TRAIL_S = 8.0
COLORS = {"odo": "#ffffff", "vision": "#e0115f", "fused": "#00a05a"}
LABELS = {"odo": "odometry", "vision": "vision", "fused": "fused"}
BACKGROUND = "#16181c"
FOREGROUND = "#e8ecf6"
ACTUAL_COLOR = "#48d9ed"
COMMAND_COLOR = "#ffa63d"
TARGET_COLOR = "#b3a3ff"
VISIBLE_COLOR = "#f1d45b"
USED_COLOR = "#51e393"
LIVE_TELEMETRY_TIMEOUT_S = 5.0


# ---------- minimal WebSocket client (RFC 6455, client side, text frames) ----------
class WebSocket:
    def __init__(self, host, port, path="/", timeout=5.0):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("WebSocket timeout must be finite and positive")
        self.timeout = timeout
        self.sock = socket.create_connection((host, port), timeout=timeout)
        try:
            self.buf = self._handshake(host, port, path)
        except (OSError, ValueError):
            self.sock.close()
            raise

    def _handshake(self, host, port, path):
        key = base64.b64encode(os.urandom(16)).decode()
        req = (f"GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\n"
               f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n")
        self.sock.sendall(req.encode())
        head = b""
        deadline = time.monotonic() + self.timeout
        while b"\r\n\r\n" not in head:
            self._set_read_deadline(deadline)
            chunk = self.sock.recv(1024)
            if not chunk:
                raise ConnectionError("connection closed during handshake")
            head += chunk
        status = head.split(b"\r\n", 1)[0]
        if b" 101 " not in status:
            raise ConnectionError(f"handshake refused: {status.decode(errors='replace')}")
        return head.split(b"\r\n\r\n", 1)[1]

    def _set_read_deadline(self, deadline):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("Dashboard message timed out")
        self.sock.settimeout(min(self.timeout, remaining))

    def _read(self, n, deadline):
        while len(self.buf) < n:
            self._set_read_deadline(deadline)
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionError("connection closed")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def send_text(self, text):
        payload = text.encode()
        mask = os.urandom(4)
        n = len(payload)
        if n < 126:
            header = struct.pack("!BB", 0x81, 0x80 | n)
        elif n < 65536:
            header = struct.pack("!BBH", 0x81, 0x80 | 126, n)
        else:
            header = struct.pack("!BBQ", 0x81, 0x80 | 127, n)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.sock.sendall(header + mask + masked)

    def _send_control(self, opcode, payload=b""):
        mask = os.urandom(4)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.sock.sendall(struct.pack("!BB", 0x80 | opcode, 0x80 | len(payload)) + mask + masked)

    def recv_text(self, deadline=None):
        deadline = min(deadline, time.monotonic() + self.timeout) if deadline is not None else (
            time.monotonic() + self.timeout)
        message, kind = b"", None
        while True:
            self._set_read_deadline(deadline)
            b1, b2 = self._read(2, deadline)
            fin, opcode = b1 & 0x80, b1 & 0x0F
            n = b2 & 0x7F
            if n == 126:
                n = struct.unpack("!H", self._read(2, deadline))[0]
            elif n == 127:
                n = struct.unpack("!Q", self._read(8, deadline))[0]
            mask = self._read(4, deadline) if b2 & 0x80 else None
            data = self._read(n, deadline)
            if mask:
                data = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
            if opcode == 0x8:
                raise ConnectionError("robot closed the connection")
            if opcode == 0x9:
                self._send_control(0xA, data)
                continue
            if opcode == 0xA:
                continue
            if opcode in (0x1, 0x2):
                kind, message = opcode, data
            else:
                message += data
            if fin:
                return message.decode(errors="replace")


def live_source(host, port, output, raw, stop):
    while not stop.is_set():
        connection = None
        try:
            connection = WebSocket(host, port, timeout=LIVE_TELEMETRY_TIMEOUT_S)
            output.put(("status", f"connected to {host}:{port}"))
            last_status = 0.0
            last_telemetry = time.monotonic()
            while not stop.is_set():
                now = time.monotonic()
                deadline = last_telemetry + LIVE_TELEMETRY_TIMEOUT_S
                if now >= deadline:
                    raise TimeoutError("no Dashboard telemetry for 5 seconds")
                if now - last_status > 1.0:
                    connection.send_text(json.dumps({"type": "GET_ROBOT_STATUS"}))
                    last_status = now
                message = json.loads(connection.recv_text(deadline=deadline))
                if raw:
                    print(json.dumps(message)[:400])
                if not isinstance(message, dict):
                    raise ValueError("invalid Dashboard message")
                if message.get("type") != "RECEIVE_TELEMETRY":
                    continue
                packets = message.get("telemetry", [])
                if not isinstance(packets, list):
                    raise ValueError("invalid Dashboard telemetry list")
                for packet in packets:
                    data = packet.get("data") if isinstance(packet, dict) else None
                    if not isinstance(data, dict) or not data:
                        continue
                    received_at = time.monotonic()
                    output.put(("frame", live_frame(data, received_at)))
                    last_telemetry = received_at
        except (OSError, ConnectionError, ValueError) as error:
            output.put(("status", f"not connected ({error}); retrying... 20261-RC? OFFICIAL TeleOp running?"))
        finally:
            if connection is not None:
                connection.sock.close()
        stop.wait(1.0)


# ---------- drawing ----------
class View:
    def __init__(self, root, messages, mode="simple", player=None, overrides=None, notes_path=None, endpoint=None,
                 open_csv=None, go_live=None):
        self.closed = False
        self.messages = messages
        self.player = player
        self.replay = player is not None
        self.replay_index = -1
        self.replay_generation = -1
        self.replay_error = False
        self.dragging = False
        self.trails = {name: [] for name in COLORS}
        self.latest = {}
        self.heading = 0.0
        self.frame = None
        self.received_at = None
        self.overrides = overrides or {}
        self.shown_advanced_text = None
        self.root = root
        self.notes_panel = None
        self.notes_path = notes_path or default_notes_path(player.recording.path if player else None)
        self.notes_source = {"mode": "replay", "log": str(player.recording.path.resolve())} if player else {
            "mode": "live", "endpoint": endpoint or "unspecified"}
        self.mode = tk.StringVar(value=mode)
        root.title("BIOBUZZ poses and turret aiming")
        root.configure(bg=BACKGROUND)
        root.geometry(f"{min(1180, root.winfo_screenwidth() - 80)}x{min(840, root.winfo_screenheight() - 100)}")
        root.minsize(720, 540)
        controls = tk.Frame(root, bg=BACKGROUND)
        controls.pack(fill="x")
        for label in ("simple", "advanced"):
            tk.Radiobutton(controls, text=label.title(), value=label, variable=self.mode,
                           bg=BACKGROUND, fg=FOREGROUND, selectcolor="#303845",
                           activebackground=BACKGROUND).pack(side="left")
        tk.Button(controls, text="Clear trails", command=self.clear_trails).pack(side="left", padx=8)
        tk.Button(controls, text="Shot notes", command=self.open_shot_notes).pack(side="left", padx=(0, 8))
        if open_csv:
            tk.Button(controls, text="Open CSV / Ctrl+O", command=open_csv).pack(side="left", padx=4)
        if go_live:
            tk.Button(controls, text="Live robot", command=go_live).pack(side="left", padx=4)
        root.bind("<space>", lambda event: self.toggle_pause() if self.replay else None)
        if self.replay:
            self.pause_button = tk.Button(controls, text="Pause", command=self.toggle_pause)
            self.pause_button.pack(side="left")
            root.bind("<space>", lambda event: self.toggle_pause())
        legend = tk.Frame(root, bg=BACKGROUND)
        legend.pack(fill="x", padx=8, pady=(4, 0))
        for index, name in enumerate(("odo", "vision", "fused")):
            self.legend_item(legend, index, LABELS[name].title(), COLORS[name], "pose")
        self.advanced_legend = tk.Frame(root, bg=BACKGROUND)
        self.advanced_legend.pack(fill="x", padx=8)
        for index, (label, color, symbol) in enumerate((
                ("Actual turret", ACTUAL_COLOR, "arrow"),
                ("Commanded aim", COMMAND_COLOR, "arrow"),
                ("Saved CELL target", TARGET_COLOR, "target"),
                ("Visible tag", VISIBLE_COLOR, "tag"),
                ("Aim-correction tag", USED_COLOR, "tag"),
                ("Selected tag cluster", TARGET_COLOR, "outline"),
                ("ID? = layout only; state unknown", "#a9b3cc", "outline"))):
            self.legend_item(self.advanced_legend, index, label, color, symbol)
        self.status = tk.Label(root, text="starting...", fg="#a9b3cc", bg=BACKGROUND, anchor="w")
        self.status.pack(fill="x")
        self.rpm_canvas = tk.Canvas(root, height=64, bg=BACKGROUND, highlightthickness=0)
        self.rpm_canvas.pack(fill="x", padx=10)
        self.timeline = tk.Frame(root, bg=BACKGROUND)
        if self.replay:
            self.time_readout = tk.Label(self.timeline, bg=BACKGROUND, fg=FOREGROUND, anchor="w")
            self.time_readout.pack(fill="x", padx=8)
            self.timeline_position = tk.DoubleVar(value=player.position)
            self.time_slider = tk.Scale(self.timeline, from_=player.recording.start,
                                        to=player.recording.end, resolution=0.01,
                                        orient="horizontal", showvalue=False,
                                        variable=self.timeline_position, bg=BACKGROUND,
                                        fg=FOREGROUND, highlightthickness=0,
                                        troughcolor="#303845", takefocus=True)
            self.time_slider.pack(side="left", fill="x", expand=True, padx=8)
            self.time_slider.bind("<ButtonPress-1>", self.start_seek)
            self.time_slider.bind("<B1-Motion>", lambda event: root.after_idle(self.seek_slider))
            self.time_slider.bind("<ButtonRelease-1>", lambda event: root.after_idle(self.finish_seek))
            for key in ("Left", "Right", "Home", "End", "Prior", "Next"):
                self.time_slider.bind(f"<KeyRelease-{key}>", lambda event: root.after_idle(self.seek_slider))
            self.speed = tk.StringVar(value=f"{player.speed:g}x")
            speeds = sorted({0.25, 0.5, 1, 2, 5, 10, player.speed})
            tk.Label(self.timeline, text="Speed", bg=BACKGROUND, fg=FOREGROUND).pack(side="left")
            tk.OptionMenu(self.timeline, self.speed, *(f"{speed:g}x" for speed in speeds),
                          command=self.change_speed).pack(side="left", padx=8)
            self.status.config(text=f"Replay: {player.recording.path.name}; "
                                    f"{player.recording.skipped_rows} incomplete/invalid rows skipped")
        else:
            tk.Label(self.timeline, text="Timeline and speed controls require --log (saved CSV replay).",
                     bg=BACKGROUND, fg="#a9b3cc", anchor="w").pack(fill="x", padx=8)
        self.body = tk.Frame(root, bg=BACKGROUND)
        self.body.pack(fill="both", expand=True)
        self.canvas = tk.Canvas(self.body, width=680, height=680, bg=BACKGROUND, highlightthickness=0)
        self.canvas.pack(side="left", fill="both", expand=True)
        self.advanced_panel = tk.Frame(self.body, bg="#20242c", padx=1, pady=1)
        self.advanced_readout = ScrolledText(self.advanced_panel, fg=FOREGROUND, bg="#20242c",
                                            font=("TkDefaultFont", 10), width=48, height=26,
                                            wrap="word", state="disabled", padx=12, pady=12,
                                            relief="flat", highlightthickness=0,
                                            selectbackground="#42536a", tabs=(154,))
        self.advanced_readout.pack(fill="both", expand=True)
        self.advanced_readout.tag_configure("section", foreground="#8fc9ff", background="#2b3340",
                                            font=("TkDefaultFont", 10, "bold"),
                                            spacing1=10, spacing3=6, lmargin1=6, lmargin2=6)
        self.advanced_readout.tag_configure("row", spacing1=2, spacing3=3, lmargin2=154)
        self.advanced_readout.tag_configure("label", foreground="#a9b3cc", font=("TkDefaultFont", 9))
        self.advanced_readout.tag_configure("value", font=("TkFixedFont", 10))
        for name, color in (("normal", FOREGROUND), ("good", USED_COLOR),
                            ("warning", "#efbb49"), ("danger", "#ef5555"), ("muted", "#a9b3cc")):
            self.advanced_readout.tag_configure(name, foreground=color)
        self.advanced_readout.tag_configure("note", font=("TkDefaultFont", 9),
                                            lmargin1=6, lmargin2=6, spacing3=6)
        self.readout = tk.Label(root, text="", fg=FOREGROUND, bg=BACKGROUND, anchor="w",
                                justify="left", font=("TkFixedFont", 10))
        self.readout.pack(fill="x", padx=8, pady=4)
        root.after(50, self.tick)

    def close(self):
        self.closed = True
        if self.notes_panel is not None:
            self.notes_panel.close()

    def open_shot_notes(self):
        if self.notes_panel is None:
            try:
                session = ShotSession(ShotJournal(self.notes_path), self.notes_source)
            except (OSError, ValueError, UnicodeError) as error:
                messagebox.showerror("Cannot open shot notes", str(error), parent=self.root)
                return
            self.notes_panel = ShotNotesPanel(self.root, session, self.annotation_anchor)
        self.notes_panel.show()

    def annotation_anchor(self):
        if self.replay and not self.replay_error:
            try:
                self.update_replay()
            except csv.Error as error:
                raise ValueError(f"cannot read the selected CSV time: {error}") from error
        anchor = shot_anchor(self.frame, "replay" if self.replay else "live",
                             position=self.player.position if self.replay else None)
        if self.replay_error:
            anchor["telemetry_fresh"] = False
            anchor["clock_note"] += "; replay read error: snapshot may be old"
        return anchor

    @staticmethod
    def legend_item(parent, index, label, color, symbol):
        parent.grid_columnconfigure(index % 3, weight=1, uniform="legend")
        item = tk.Frame(parent, bg=BACKGROUND)
        item.grid(row=index // 3, column=index % 3, sticky="w", padx=(0, 8), pady=1)
        icon = tk.Canvas(item, width=28, height=15, bg=BACKGROUND, highlightthickness=0)
        icon.pack(side="left")
        if symbol in ("arrow", "target", "pose"):
            icon.create_line(2, 8, 25, 8, fill=color, width=2,
                             arrow="last" if symbol == "arrow" else "none",
                             dash=(3, 2) if symbol == "target" else ())
            if symbol in ("target", "pose"):
                icon.create_oval(10, 4, 18, 12, outline=color, width=2)
        else:
            icon.create_rectangle(10, 4, 18, 12, outline=color,
                                  fill=color if symbol == "tag" else "", width=2)
        tk.Label(item, text=label, fg=FOREGROUND, bg=BACKGROUND, font=("TkDefaultFont", 9),
                 wraplength=210, justify="left").pack(side="left")

    def toggle_pause(self):
        if self.player.ended:
            self.player.seek(self.player.recording.start)
            self.player.set_paused(False)
        else:
            self.player.set_paused(not self.player.paused)
        return "break"

    def start_seek(self, event):
        self.dragging = True
        self.player.set_paused(True)
        self.root.after_idle(self.seek_slider)

    def seek_slider(self):
        self.player.set_paused(True)
        self.player.seek(self.timeline_position.get())

    def finish_seek(self):
        self.seek_slider()
        self.dragging = False

    def change_speed(self, value):
        self.player.set_speed(float(value.removesuffix("x")))

    def accept_frame(self, frame):
        self.frame = frame
        frame.config.update(self.overrides)
        self.received_at = time.monotonic()
        if frame.heading is not None:
            self.heading = frame.heading
        for name, position in frame.poses.items():
            self.latest[name] = (frame.timestamp, position)
            self.trails[name].append((frame.timestamp, position))

    def update_replay(self):
        position = self.player.position
        recording = self.player.recording
        current_index = recording.index_at(position)
        history_start = min(current_index, recording.history_start(position, TRAIL_S))
        if self.replay_generation != self.player.generation or current_index < self.replay_index:
            self.clear_trails()
            self.latest.clear()
            self.heading = 0
            self.replay_index = history_start - 1
            self.replay_generation = self.player.generation
        first_index = max(self.replay_index + 1, history_start)
        for index in range(first_index, current_index + 1):
            self.accept_frame(recording.frame(index))
            self.replay_index = index
        self.pause_button.config(text="Replay" if self.player.ended else "Resume" if self.player.paused else "Pause")
        if not self.dragging:
            self.timeline_position.set(position)
        self.time_readout.config(text=f"CSV time {position:.2f} s | "
                                 f"elapsed {position - recording.start:.2f} / {recording.end - recording.start:.2f} s | "
                                 "Drag to seek/pause; Resume to play")

    def clear_trails(self):
        for trail in self.trails.values():
            trail.clear()

    def to_px(self, x, y):
        w = self.canvas.winfo_width() or 640
        h = self.canvas.winfo_height() or 640
        s = min(w, h) / (FIELD_IN + 8)
        ox = (w - FIELD_IN * s) / 2
        oy = (h + FIELD_IN * s) / 2
        return ox + x * s, oy - y * s, s

    def tick(self):
        if self.closed:
            return
        try:
            for unused in range(2000):
                item = self.messages.get_nowait()
                if item[0] == "status":
                    self.status.config(text=item[1])
                    continue
                self.accept_frame(item[1])
        except queue.Empty:
            pass
        if self.replay and not self.replay_error:
            try:
                self.update_replay()
            except (OSError, ValueError, csv.Error, UnicodeError) as error:
                self.player.set_paused(True)
                self.replay_error = True
                self.status.config(text=f"Replay error: {error}; reopen the recording")
        now = self.player.position if self.replay else time.monotonic()
        for name in self.trails:
            self.trails[name] = [entry for entry in self.trails[name] if now - entry[0] < TRAIL_S]
        if self.mode.get() == "advanced":
            if not self.advanced_panel.winfo_manager():
                self.advanced_panel.pack(side="right", fill="y")
                self.timeline.pack(fill="x", before=self.body)
            if not self.advanced_legend.winfo_manager():
                self.advanced_legend.pack(fill="x", padx=8, before=self.status)
        else:
            self.advanced_panel.pack_forget()
            self.timeline.pack_forget()
            self.advanced_legend.pack_forget()
        self.draw_rpm()
        self.draw(now)
        self.root.after(50, self.tick)

    def draw_rpm(self):
        canvas = self.rpm_canvas
        canvas.delete("all")
        fraction, state = rpm_bar_state(self.frame) if self.frame else (None, "unknown")
        stale = not self.replay and self.received_at is not None and time.monotonic() - self.received_at > 1
        if stale:
            fraction, state = None, "stale"
        colors = {"overshoot": "#ef5555", "ready": USED_COLOR, "below": "#efbb49"}
        color = colors.get(state, "#697382")
        width = max(200, canvas.winfo_width() - 20)
        canvas.create_rectangle(10, 27, 10 + width, 43, outline="#697382", fill="#303845")
        if fraction is not None:
            canvas.create_rectangle(10, 27, 10 + width * min(fraction, 1.2) / 1.2, 43,
                                    fill=color, outline="", tags="rpm_fill")
        target_x = 10 + width / 1.2
        canvas.create_line(target_x, 23, target_x, 47, fill=FOREGROUND, width=2)
        canvas.create_text(target_x, 54, text="100% target", fill=FOREGROUND)
        actual = self.frame.value("shoot_actual_rpm") if self.frame else None
        target = self.frame.value("shoot_target_rpm") if self.frame else None
        actual_text = "?" if actual is None else f"{actual:.0f}"
        target_text = "?" if target is None else f"{target:.0f}"
        percent = f"{fraction * 100:.1f}%" if fraction is not None else state.upper()
        canvas.create_text(10, 12, text=f"Flywheel: {actual_text} / {target_text} RPM | {percent}",
                           fill=color, anchor="w", tags="rpm_label")
        feed = self.frame.value("in_transfer_command") if self.frame else None
        feed_text = "UNKNOWN" if feed is None else "ON" if abs(feed) > 0 else "OFF"
        canvas.create_text(10, 54, text=f"Feed command: {feed_text} | RPM dip ≠ confirmed shot", anchor="w",
                           fill="#a9b3cc")

    def draw(self, now):
        c = self.canvas
        c.delete("all")
        x0, y0, s = self.to_px(0, 0)
        x1, y1, _ = self.to_px(FIELD_IN, FIELD_IN)
        for i in range(7):
            gx, _, _ = self.to_px(i * 24, 0)
            _, gy, _ = self.to_px(0, i * 24)
            c.create_line(gx, y0, gx, y1, fill="#2b2f36")
            c.create_line(x0, gy, x1, gy, fill="#2b2f36")
        c.create_rectangle(x0, y1, x1, y0, outline="#555")
        c.create_line(x0, y0, x0, y1, fill="#e6261f", width=3)
        c.create_line(x1, y0, x1, y1, fill="#0a5cff", width=3)
        for hx, col in ((59.25, "#e6261f"), (84.75, "#0a5cff")):
            for cy in (58.1, 85.9):
                a, b, _ = self.to_px(hx - 10, cy + 6)
                d, e, _ = self.to_px(hx + 10, cy - 6)
                c.create_rectangle(a, b, d, e, outline=col)
        c.create_text(x0 + 4, y0 - 10, text="(0,0) audience / red", fill="#a9b3cc", anchor="w")
        if self.mode.get() == "advanced" and self.frame is not None:
            self.draw_advanced(now)
        for name, trail in self.trails.items():
            pts = [self.to_px(*p)[:2] for _, p in trail]
            if name == "vision":
                for px, py in pts:
                    c.create_oval(px - 2, py - 2, px + 2, py + 2, fill=COLORS[name], outline="")
            elif len(pts) > 1:
                c.create_line(*[v for p in pts for v in p], fill=COLORS[name], width=2)
        lines = []
        for name in ("odo", "vision", "fused"):
            if name not in self.latest:
                lines.append(f"{LABELS[name]:9s} --")
                continue
            t, (x, y) = self.latest[name]
            age = now - t
            px, py, _ = self.to_px(x, y)
            r = 9 * s
            if name == "vision":
                if age < 0.5:
                    c.create_oval(px - 6, py - 6, px + 6, py + 6, fill=COLORS[name], outline="white")
            else:
                c.create_rectangle(px - r, py - r, px + r, py + r, outline=COLORS[name], width=2)
                hr = math.radians(self.heading)
                c.create_line(px, py, px + r * math.cos(hr), py - r * math.sin(hr), fill=COLORS[name], width=2)
            lines.append(f"{LABELS[name]:9s} x {x:6.1f}  y {y:6.1f}" + ("" if age < 1 else f"  ({age:.0f} s old)"))
        if "odo" in self.latest and "fused" in self.latest:
            (_, (ax, ay)), (_, (bx, by)) = self.latest["odo"], self.latest["fused"]
            lines.append(f"fused - odometry: ({bx - ax:+.1f}, {by - ay:+.1f}) in")
        if self.frame is not None:
            applied = self.frame.value("fuse_applied")
            fusion = "APPLIED" if applied == 1 else "SHADOW / not applied" if applied == 0 else "application UNKNOWN"
            prefix = f"CSV time {self.frame.timestamp:.2f} s | " if self.replay else ""
            lines.append(f"{prefix}Fusion: {fusion}. Positions are estimates, not ground truth.")
            if self.frame.value("raw_pose_available") == 0:
                lines.append("Legacy CSV: no raw pose columns; white may include applied corrections.")
        self.readout.config(text="\n".join(lines))

    def line(self, origin, destination, color, **options):
        self.canvas.create_line(*self.to_px(*origin)[:2], *self.to_px(*destination)[:2],
                                fill=color, **options)

    def draw_advanced(self, now):
        frame = self.frame
        stale = not self.replay and self.received_at is not None and time.monotonic() - self.received_at > 1
        visible = frame.visible_tags if not stale else set()
        selected = frame.selected_tags
        used = frame.tracking_tags if not stale else set()
        selected_cluster = cluster_ids(frame.value("vis_selected_cluster_id"))
        for tag_id in range(30, 46):
            state = frame.value("vpose_red_state" if tag_id < 38 else "vpose_blue_state")
            tag_x, tag_y, unknown = tag_display_position(tag_id, state)
            pixel_x, pixel_y, unused_scale = self.to_px(tag_x, tag_y)
            color = USED_COLOR if used is not None and tag_id in used else (
                VISIBLE_COLOR if visible is not None and tag_id in visible else "#697382")
            self.canvas.create_rectangle(pixel_x - 4, pixel_y - 4, pixel_x + 4, pixel_y + 4,
                                          fill="" if unknown else color,
                                          outline=TARGET_COLOR if tag_id in selected_cluster else color,
                                          width=2 if tag_id in selected_cluster else 1, tags="hive_tag")
            self.canvas.create_text(pixel_x, pixel_y - 11, text=f"{tag_id}{'?' if unknown else ''}",
                                     fill=color, font=("TkFixedFont", 8))
        for hive_x, name, key in ((59.25, "R", "vpose_red_state"), (84.75, "B", "vpose_blue_state")):
            state = frame.value(key)
            for near, label_y in ((True, 66), (False, 78)):
                raised = state == (1 if near else 0)
                label = "?" if state not in (0, 1) else "UP" if raised else "DOWN"
                pixel_x, pixel_y, unused_scale = self.to_px(hive_x, label_y)
                self.canvas.create_text(pixel_x, pixel_y, text=f"{name} {'near' if near else 'far'} {label}",
                                         fill="#a9b3cc", font=("TkFixedFont", 8))
        if stale:
            self.set_advanced_text("TELEMETRY STALE: aiming/tag overlays suspended.\nCheck robot connection.")
            return
        origin = frame.aim_origin()
        target = frame.saved_target()
        if origin is not None:
            if target is not None:
                self.line(origin, target, TARGET_COLOR, dash=(5, 5), width=2)
                target_x, target_y, unused_scale = self.to_px(*target)
                self.canvas.create_oval(target_x - 6, target_y - 6, target_x + 6, target_y + 6,
                                         outline=TARGET_COLOR, width=2)
                self.canvas.create_text(target_x, target_y + 13, text="saved CELL", fill=TARGET_COLOR)
            for key, color, length, width in (("tur_ticks", ACTUAL_COLOR, 42, 3),
                                               ("tur_control_target_ticks", COMMAND_COLOR, 56, 3)):
                angle = frame.turret_heading(key)
                if angle is not None and (key == "tur_ticks" or frame.value("tur_auto") != 0):
                    self.line(origin, ray_endpoint(origin, angle, length), color, width=width, arrow="last")
        self.set_advanced_sections(self.advanced_sections(frame, selected, visible, used))

    def set_advanced_text(self, text):
        self.set_advanced_sections((("VIEWER STATUS", (("", text, "warning"),)),))

    def set_advanced_sections(self, sections):
        if sections == self.shown_advanced_text:
            return
        scroll = self.advanced_readout.yview()[0]
        self.advanced_readout.config(state="normal")
        self.advanced_readout.delete("1.0", "end")
        for title, rows in sections:
            self.advanced_readout.insert("end", f" {title}\n", "section")
            for label, value, tone in rows:
                if label:
                    self.advanced_readout.insert("end", label + "\t", ("row", "label"))
                    self.advanced_readout.insert("end", value + "\n", ("row", "value", tone))
                else:
                    self.advanced_readout.insert("end", value + "\n", ("note", tone))
        self.advanced_readout.config(state="disabled")
        self.advanced_readout.yview_moveto(scroll)
        self.shown_advanced_text = sections

    @staticmethod
    def advanced_sections(frame, selected, visible, used):
        def display(key, suffix="", digits=1):
            value = frame.value(key)
            return "UNKNOWN" if value is None else f"{value:.{digits}f}{suffix}"

        def tags(values):
            return "UNKNOWN" if values is None else ", ".join(map(str, sorted(values))) or "none"

        def flag(key, on="YES", off="NO", active="warning"):
            value = frame.value(key)
            return (on, active) if value == 1 else (off, "normal") if value == 0 else ("UNKNOWN", "muted")

        applied, applied_tone = flag("fuse_applied", "APPLIED", "SHADOW / OFF")
        ready, ready_tone = flag("shoot_at_speed", "READY", "NOT READY", "good")
        frozen, frozen_tone = flag("vis_dist_frozen_for_shot", "FROZEN", "UPDATING")
        velocity_frame, velocity_tone = flag("odo_velocity_frame_rotated", "FIELD -> ROBOT", "LEGACY / OFF", "good")
        velocity_valid, velocity_valid_tone = flag("odo_rate_valid", "VALID", "INVALID", "good")
        fraction, rpm_state = rpm_bar_state(frame)
        percent = f"{fraction * 100:.1f}%" if fraction is not None else rpm_state.upper()
        feed = frame.value("in_transfer_command")
        feed_text = "UNKNOWN" if feed is None else "ON" if abs(feed) > 0 else "OFF"
        scale = frame.calibration("ticks_per_degree", 2.10)
        direction = frame.calibration("aim_direction_sign", 1)
        ticks = frame.value("tur_ticks")
        turret_angle = f"{ticks / (scale * direction):.1f} deg" if (
            ticks is not None and scale > 0 and direction in (-1, 1)) else "UNKNOWN"
        guard_keys = (("tur_target_clamped", "CLAMPED"), ("tur_near_stall_hold", "STALL HOLD"),
                      ("tur_hard_limit_fault", "HARD LIMIT"))
        active_guards = [label for key, label in guard_keys if frame.value(key) == 1]
        guard_unknown = any(frame.value(key) not in (0, 1) for key, label in guard_keys)
        guard_text = ", ".join(active_guards) if active_guards else "UNKNOWN" if guard_unknown else "CLEAR"
        if active_guards and guard_unknown:
            guard_text += " / others UNKNOWN"
        guard_tone = "danger" if any(frame.value(key) == 1 for key in
                                           ("tur_near_stall_hold", "tur_hard_limit_fault")) else (
            "warning" if active_guards else "muted" if guard_unknown else "good")
        sections = [
            ("AT A GLANCE", [
                ("Tracking source", frame.tracking_state, "danger" if frame.tracking_state == "FAULT" else "normal"),
                ("Safety status", guard_text, guard_tone),
                ("Pose fusion", applied, applied_tone),
                ("CSV / source time", f"{frame.timestamp:.2f} s", "muted"),
                ("", "Practice map / estimated poses, not ground truth.", "muted")]),
            ("TURRET & PROTECTIONS", [
                ("Actual / control", f"{display('tur_ticks')} / {display('tur_control_target_ticks')} ticks", "normal"),
                ("Requested target", display("tur_requested_target_ticks", " ticks"), "muted"),
                ("Turret angle (CW)", turret_angle, "normal"),
                ("Position error", display("tur_pos_err", " ticks"), "normal"),
                ("Velocity act / cmd", f"{display('tur_vel_filt')} / {display('tur_tgt_vel')} ticks/s", "normal"),
                ("Motor output", display("tur_power", digits=2), "normal")]),
            ("LEAD & ROBOT MOTION", [
                ("Total lead (calc)", display("fus_prediction_lead_deg", " deg"), "normal"),
                ("Flight lead (calc)", display("tur_shot_lead_deg", " deg"), "normal"),
                ("Bearing rate", display("fus_rate_dps", " deg/s"), "normal"),
                ("Robot heading", "UNKNOWN" if frame.heading is None else f"{frame.heading:.1f} deg", "normal"),
                ("Drive / turn speed", f"{display('odo_speed', ' in/s')} / {display('odo_heading_rate', ' deg/s')}", "normal"),
                ("Logged fwd / left", f"{display('odo_vfwd')} / {display('odo_vleft')} in/s", "muted"),
                ("Raw field X / Y", f"{display('odo_field_vx')} / {display('odo_field_vy')} in/s", "muted"),
                ("Velocity conversion", velocity_frame, velocity_tone if velocity_frame != "LEGACY / OFF" else "warning"),
                ("Velocity sample", velocity_valid, velocity_valid_tone if velocity_valid != "INVALID" else "warning"),
                ("", "Calculated lead alone does not prove application. Orange is the reachable control target.", "muted")]),
            ("SHOOTER & RANGE", [
                ("Actual / target RPM", f"{display('shoot_actual_rpm', digits=0)} / {display('shoot_target_rpm', digits=0)}", "normal"),
                ("RPM percentage", percent, "danger" if rpm_state == "overshoot" else "normal"),
                ("RPM readiness", ready, ready_tone if ready != "NOT READY" else "warning"),
                ("Feed command", feed_text, "warning" if feed_text == "ON" else "muted"),
                ("Flywheel output", display("shoot_power", digits=2), "normal"),
                ("Vision RPM range", display("vis_dist_in", " in"), "normal"),
                ("Range trial", "UNKNOWN" if frame.value("test_range_enabled") is None else "ACTIVE RPM" if frame.value("test_range_enabled") else "SHADOW only", "normal"),
                ("Odo estimate / used", f"{display('test_range_estimate_in')} / {display('test_range_selected_in')} in", "normal"),
                ("Odo range valid", "UNKNOWN" if frame.value("test_range_valid") is None else "YES" if frame.value("test_range_valid") else "NO - check DS reason", "normal"),
                ("Range anchor age", display("test_range_age_ms", " ms", digits=0), "muted"),
                ("Raw / anchor range", f"{display('vis_dist_raw_in')} / {display('fus_dist_in')} in", "muted"),
                ("Range state", frozen, frozen_tone),
                ("", "Red = RPM above target. A dip is a possible shot, not an exit sensor.", "muted")]),
            ("TAGS & HIVES", [
                ("Visible tags", tags(visible), "normal"),
                ("Selected tags", tags(selected), "normal"),
                ("Aim-correction tags", tags(used), "normal"),
                ("CELL / primary ID", f"{display('vis_selected_cluster_id', digits=0)} / {display('vis_selected_tag_id', digits=0)}", "normal"),
                ("Red HIVE", hive_state_label(frame.value("vpose_red_state")), "normal"),
                ("Blue HIVE", hive_state_label(frame.value("vpose_blue_state")), "normal"),
                ("", "HIVE states are inferred. Hollow ID? is layout-only, not a measured position.", "muted")]),
            ("LOCALIZATION", [
                ("Vision / odo error", display("vpose_err_in", " in"), "normal"),
                ("Per-tag spread", display("vpose_spread_in", " in"), "normal"),
                ("Pose tag count", display("vpose_tags", digits=0), "normal"),
                ("", "Aim-correction IDs are not necessarily pose-estimator IDs; the latter are not logged.", "muted")])]
        for key, label, active in (("tur_target_clamped", "Target clamped", "warning"),
                                   ("tur_target_wrapped", "Equivalent-turn wrap", "muted"),
                                   ("tur_near_stall_hold", "Stall hold", "danger"),
                                   ("tur_hard_limit_fault", "Hard-limit fault", "danger")):
            value, tone = flag(key, "ACTIVE", "off", active)
            sections[1][1].append((label, value, tone))
        warnings = []
        outside = [name for name, position in frame.poses.items()
                   if any(coordinate < 0 or coordinate > FIELD_IN for coordinate in position)]
        if outside:
            warnings.append("OFF-FIELD estimate: " + ", ".join(outside))
        if frame.visible_tags is None or frame.value("vpose_red_state") is None:
            warnings.append("Detail fields missing: replay a full CSV or use approved viewer telemetry.")
        if frame.value("ticks_per_degree") is None and "turret.TICKS_PER_DEGREE" not in frame.config:
            warnings.append("Encoder scale ASSUMED 2.10 ticks/deg; use --ticks-per-degree if different.")
        if frame.value("raw_pose_available") == 0:
            warnings.append("Legacy CSV lacks raw pose: white may include applied corrections.")
        if frame.value("pivot_forward_in") is None and "odometry.turret_pivot_forward_in" not in frame.config:
            warnings.append("Pivot offset not supplied: rays originate at robot reference point.")
        if warnings:
            sections.append(("DATA NOTES", [("", warning, "warning") for warning in warnings]))
        return sections

    @staticmethod
    def advanced_text(frame, selected, visible, used):
        return "\n\n".join(title + "\n" + "\n".join(f"{label}: {value}" if label else value
                            for label, value, tone in rows)
                            for title, rows in View.advanced_sections(frame, selected, visible, used))


class ViewerApp:
    def __init__(self, root, options, player=None):
        self.root = root
        self.options = options
        self.events = queue.Queue()
        self.stop = threading.Event()
        self.view = None
        self.drop = None
        self.request = 0
        self.closed = False
        self.poll_id = None
        self.overrides = {} if options.ticks_per_degree is None else {"turret.TICKS_PER_DEGREE": options.ticks_per_degree}
        self.show(player, options.notes)
        root.bind("<Control-o>", lambda event: self.choose_csv())
        root.bind("<Control-O>", lambda event: self.choose_csv())
        root.protocol("WM_DELETE_WINDOW", self.close)
        if sys.platform == "win32":
            try:
                self.drop = WindowsFileDrop(root, lambda paths: self.events.put(("files", paths)),
                                            lambda error: self.events.put(("error", error)))
            except OSError as error:
                self.view.status.config(text=f"File drop unavailable ({error}); use Open CSV / Ctrl+O.")
        self.poll_id = root.after(100, self.poll)

    def can_switch(self):
        panel = self.view.notes_panel if self.view else None
        return not (panel and panel.session.pending) or messagebox.askyesno(
            "Pending shot outcome", "A release still needs an outcome. Switch sources anyway? Saved notes stay unchanged.",
            parent=self.root)

    def show(self, player, notes_path=None):
        mode = self.view.mode.get() if self.view else self.options.mode
        geometry = self.root.geometry() if self.view else None
        self.stop.set()
        if self.view:
            self.view.close()
        for widget in self.root.winfo_children():
            widget.destroy()
        messages = queue.Queue()
        self.stop = threading.Event()
        self.view = View(self.root, messages, mode=mode, player=player, overrides=self.overrides,
                         notes_path=notes_path, endpoint=f"{self.options.host}:{self.options.port}",
                         open_csv=self.choose_csv, go_live=self.go_live)
        if geometry:
            self.root.geometry(geometry)
        if player:
            self.root.title(f"BIOBUZZ poses - {player.recording.path.name}")
        if player is None:
            threading.Thread(target=live_source,
                             args=(self.options.host, self.options.port, messages, self.options.raw, self.stop),
                             daemon=True).start()

    def choose_csv(self):
        path = filedialog.askopenfilename(parent=self.root, title="Open robot loop CSV",
                                          filetypes=[("Robot loop CSV", "*.csv"), ("All files", "*.*")])
        if path:
            self.open_csv([path])

    def open_csv(self, paths):
        try:
            path = csv_path(paths)
        except (OSError, ValueError) as error:
            messagebox.showerror("Cannot open recording", str(error), parent=self.root)
            return
        self.request += 1
        request = self.request
        speed = self.view.player.speed if self.view.player else self.options.speed
        self.view.status.config(text=f"Indexing {path.name}... current source stays open until ready.")

        def load():
            try:
                player = ReplayPlayer(ReplayLog(path, overrides=self.overrides), speed)
                self.events.put(("loaded", request, player))
            except (OSError, ValueError, csv.Error, UnicodeError) as error:
                self.events.put(("load_error", request, str(error)))
        threading.Thread(target=load, daemon=True).start()

    def go_live(self):
        if self.can_switch():
            self.request += 1
            self.show(None)

    def poll(self):
        if self.closed:
            return
        try:
            for unused in range(100):
                event = self.events.get_nowait()
                if event[0] == "files":
                    self.open_csv(event[1])
                elif event[0] == "error":
                    messagebox.showerror("File drop failed", event[1], parent=self.root)
                elif event[1] == self.request:
                    if event[0] == "loaded" and self.can_switch():
                        self.show(event[2])
                    elif event[0] == "load_error":
                        self.view.status.config(text="Recording not opened; previous source retained.")
                        messagebox.showerror("Cannot open recording", event[2], parent=self.root)
        except queue.Empty:
            pass
        self.poll_id = self.root.after(100, self.poll)

    def close(self):
        self.closed = True
        self.request += 1
        self.stop.set()
        if self.poll_id is not None:
            self.root.after_cancel(self.poll_id)
        if self.view:
            self.view.close()
        if self.drop:
            self.drop.close()
        self.root.destroy()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="192.168.43.1")
    ap.add_argument("--port", type=int, default=8000, help="FTC Dashboard WebSocket port")
    ap.add_argument("--raw", action="store_true", help="print the raw messages (debugging)")
    ap.add_argument("--log", help="replay a *_teleop_loop.csv instead of connecting")
    ap.add_argument("csv", nargs="?", help="CSV opened by dropping onto the launcher/shortcut")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed")
    ap.add_argument("--mode", choices=("simple", "advanced"), default="simple")
    ap.add_argument("--config", help="replay config file (default: matching *_config.txt)")
    ap.add_argument("--notes", help="shot annotation .jsonl path (default: beside replay CSV, or logs/shot_notes/ live)")
    ap.add_argument("--ticks-per-degree", type=float, help="encoder scale override when telemetry/config lacks it")
    a = ap.parse_args()
    if a.csv and a.log:
        ap.error("use either a CSV filename or --log, not both")
    a.log = a.log or a.csv
    if not math.isfinite(a.speed) or a.speed <= 0:
        ap.error("--speed must be finite and greater than zero")
    if a.ticks_per_degree is not None and (not math.isfinite(a.ticks_per_degree) or a.ticks_per_degree <= 0):
        ap.error("--ticks-per-degree must be finite and greater than zero")
    if a.notes and Path(a.notes).suffix.lower() != ".jsonl":
        ap.error("--notes must be a companion .jsonl file, not the raw robot log")
    overrides = {} if a.ticks_per_degree is None else {"turret.TICKS_PER_DEGREE": a.ticks_per_degree}
    player = None
    if a.log:
        try:
            player = ReplayPlayer(ReplayLog(a.log, a.config, overrides), a.speed)
        except (OSError, ValueError, csv.Error, UnicodeError) as error:
            ap.error(f"cannot open replay: {error}")
    root = tk.Tk()
    app = ViewerApp(root, a, player)
    try:
        root.mainloop()
    finally:
        if not app.closed:
            app.close()


if __name__ == "__main__":
    main()
