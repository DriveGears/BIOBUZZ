#!/usr/bin/env python3
"""Live field view of the three robot poses: odometry, vision, fused (decision 0003).

LIVE (laptop on the robot Wi-Fi 20261-RC, a TeleOp running):
    python3 -I tools/live_pose_view.py
    python3 -I tools/live_pose_view.py --host 192.168.43.1 --port 8000 --raw   # debug the stream
It listens to FTC Dashboard's WebSocket (the same stream the dashboard web page uses) and reads
the pose.* numbers the TeleOp puts in every packet. No browser and no extra packages needed.

REPLAY a log from logs/hub/ (no robot needed):
    python3 -I tools/live_pose_view.py --log logs/hub/<run>_teleop_loop.csv [--speed 2]

Field: Pedro frame, (0,0) = audience/red corner (bottom left), +x toward blue, +y to the far wall.
White = odometry, magenta = vision, green = fused. Trails show the last seconds.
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
import threading
import time
import tkinter as tk

FIELD_IN = 144.0
TRAIL_S = 8.0
COLORS = {"odo": "#ffffff", "vision": "#e0115f", "fused": "#00a05a"}
LABELS = {"odo": "odometry", "vision": "vision", "fused": "fused"}


# ---------- minimal WebSocket client (RFC 6455, client side, text frames) ----------
class WebSocket:
    def __init__(self, host, port, path="/", timeout=5.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        key = base64.b64encode(os.urandom(16)).decode()
        req = (f"GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\nUpgrade: websocket\r\n"
               f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n")
        self.sock.sendall(req.encode())
        head = b""
        while b"\r\n\r\n" not in head:
            chunk = self.sock.recv(1024)
            if not chunk:
                raise ConnectionError("connection closed during handshake")
            head += chunk
        status = head.split(b"\r\n", 1)[0]
        if b" 101 " not in status:
            raise ConnectionError(f"handshake refused: {status.decode(errors='replace')}")
        self.buf = head.split(b"\r\n\r\n", 1)[1]
        self.sock.settimeout(None)

    def _read(self, n):
        while len(self.buf) < n:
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

    def recv_text(self):
        message, kind = b"", None
        while True:
            b1, b2 = self._read(2)
            fin, opcode = b1 & 0x80, b1 & 0x0F
            n = b2 & 0x7F
            if n == 126:
                n = struct.unpack("!H", self._read(2))[0]
            elif n == 127:
                n = struct.unpack("!Q", self._read(8))[0]
            mask = self._read(4) if b2 & 0x80 else None
            data = self._read(n)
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


def live_source(host, port, out, raw):
    """Network thread: push (t, {name: (x, y)}, info) tuples into the queue."""
    while True:
        try:
            ws = WebSocket(host, port)
            out.put(("status", f"connected to {host}:{port}"))
            last_status = 0.0
            while True:
                if time.time() - last_status > 1.0:
                    ws.send_text(json.dumps({"type": "GET_ROBOT_STATUS"}))
                    last_status = time.time()
                msg = json.loads(ws.recv_text())
                if raw:
                    print(json.dumps(msg)[:400])
                if msg.get("type") != "RECEIVE_TELEMETRY":
                    continue
                for packet in msg.get("telemetry", []):
                    d = packet.get("data", {})
                    out.put(("pose", time.time(), parse_packet(d), d))
        except (OSError, ConnectionError, ValueError) as e:
            out.put(("status", f"not connected ({e}); retrying... laptop on 20261-RC? TeleOp running?"))
            time.sleep(1.0)


def num(d, k):
    try:
        v = float(d[k])
        return v if math.isfinite(v) else None
    except (KeyError, TypeError, ValueError):
        return None


def parse_packet(d):
    poses = {}
    for name, kx, ky in (("odo", "pose.odo_x", "pose.odo_y"), ("vision", "pose.vision_x", "pose.vision_y"),
                         ("fused", "pose.fused_x", "pose.fused_y")):
        x, y = num(d, kx), num(d, ky)
        if x is not None and y is not None:
            poses[name] = (x, y)
    h = num(d, "pose.odo_h_deg")
    if h is not None:
        poses["heading"] = h
    return poses


def replay_source(path, out, speed):
    rows = list(csv.DictReader(open(path)))
    out.put(("status", f"replaying {os.path.basename(path)} ({len(rows)} rows) at {speed}x"))
    t0 = None
    start = time.time()
    for r in rows:
        t = num(r, "t_ms")
        if t is None:
            continue
        t /= 1000.0
        t0 = t if t0 is None else t0
        wait = (t - t0) / speed - (time.time() - start)
        if wait > 0:
            time.sleep(wait)
        poses = {}
        if num(r, "odo_x_in") is not None:
            poses["odo"] = (num(r, "odo_x_in"), num(r, "odo_y_in"))
            poses["heading"] = num(r, "odo_heading_deg") or 0.0
        if r.get("vpose_valid") == "1" and num(r, "vpose_x_in") is not None:
            poses["vision"] = (num(r, "vpose_x_in"), num(r, "vpose_y_in"))
        if r.get("fuse_seeded") == "1" and num(r, "fuse_x_in") is not None:
            poses["fused"] = (num(r, "fuse_x_in"), num(r, "fuse_y_in"))
        info = {"t": f"{t - t0:.1f} s", "fuse_sigma_in": r.get("fuse_sigma_in", ""),
                "fuse_rejected": r.get("fuse_rejected", "")}
        out.put(("pose", time.time(), poses, info))
    out.put(("status", "replay finished"))


# ---------- drawing ----------
class View:
    def __init__(self, root, q):
        self.q = q
        self.trails = {k: [] for k in COLORS}
        self.latest = {}
        self.heading = 0.0
        self.info = {}
        root.title("Robot poses: odometry / vision / fused")
        root.configure(bg="#16181c")
        self.status = tk.Label(root, text="starting...", fg="#a9b3cc", bg="#16181c", anchor="w")
        self.status.pack(fill="x")
        self.canvas = tk.Canvas(root, width=640, height=640, bg="#16181c", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.readout = tk.Label(root, text="", fg="#e8ecf6", bg="#16181c", anchor="w",
                                justify="left", font=("TkFixedFont", 11))
        self.readout.pack(fill="x")
        root.after(50, self.tick)
        self.root = root

    def to_px(self, x, y):
        w = self.canvas.winfo_width() or 640
        h = self.canvas.winfo_height() or 640
        s = min(w, h) / (FIELD_IN + 8)
        ox = (w - FIELD_IN * s) / 2
        oy = (h + FIELD_IN * s) / 2
        return ox + x * s, oy - y * s, s

    def tick(self):
        try:
            while True:
                item = self.q.get_nowait()
                if item[0] == "status":
                    self.status.config(text=item[1])
                    continue
                _, t, poses, info = item
                self.heading = poses.pop("heading", self.heading)
                for name, p in poses.items():
                    self.latest[name] = (t, p)
                    self.trails[name].append((t, p))
                self.info = info
        except queue.Empty:
            pass
        now = time.time()
        for name in self.trails:
            self.trails[name] = [e for e in self.trails[name] if now - e[0] < TRAIL_S]
        self.draw(now)
        self.root.after(50, self.tick)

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
        extra = "  ".join(f"{k}={v}" for k, v in self.info.items()
                          if k in ("t", "fuse_sigma_in", "fuse_rejected", "pose.fused_sigma"))
        if extra:
            lines.append(extra)
        self.readout.config(text="\n".join(lines))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="192.168.43.1")
    ap.add_argument("--port", type=int, default=8000, help="FTC Dashboard WebSocket port")
    ap.add_argument("--raw", action="store_true", help="print the raw messages (debugging)")
    ap.add_argument("--log", help="replay a *_teleop_loop.csv instead of connecting")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed")
    a = ap.parse_args()
    q = queue.Queue()
    if a.log:
        target, args = replay_source, (a.log, q, a.speed)
    else:
        target, args = live_source, (a.host, a.port, q, a.raw)
    threading.Thread(target=target, args=args, daemon=True).start()
    root = tk.Tk()
    View(root, q)
    root.mainloop()


if __name__ == "__main__":
    main()
