#!/usr/bin/env python3
"""bone_odom.py — wheel odometry from the balance bot, read on the Pi.

The Bone already streams everything SLAM needs from it as JSON telemetry on
its dashboard websocket (balance_bot server/server.js, port 8675). This is a
stdlib-only client for that stream, so the Pi needs no websocket package and
nothing changes on the Bone:

    ws://192.168.7.2:8675   (USB gadget link; boneblue-0.local over WiFi)

On connect it asks the bot to include encoder ticks in telemetry
({"type":"set_telemetry","encoders":true}); they are off by default. The
dashboard's own toggle can turn them off again, in which case `stale` goes
true and the SLAM falls back to scan matching alone.

What it integrates, per telemetry frame:

    dL, dR  = tick deltas * MM_PER_TICK          (both positive = forward)
    ds      = (dL + dR) / 2                      distance along the heading
    dth     = (dR - dL) / track                  left turn positive (CCW)

The track width is not in the firmware, so it is a live setting. A wrong
track only scales the heading prior; the scan matcher searches around it and
corrects it every scan. Tick deltas over JUMP_MM in one frame (the dashboard's
"zero encoders" button, a reconnect) are dropped, not integrated.

Also kept: the bot's pitch (imu.theta, degrees from balance) so a scan taken
while the bot is leaning hard can be skipped. A balancing bot tilts the scan
plane every time it brakes, and a tilted scan sees the floor or the ceiling.

Reading it: Odom.pose() -> (x_m, y_m, th_rad, t_monotonic) in the odometry
frame, which starts at 0,0,0 on every connect; consumers use differences.
"""

import base64
import json
import math
import os
import socket
import struct
import threading
import time

# balance_bot include/balance_bot.h
WHEEL_DIAMETER_MM = 117.475
ENCODER_TICKS_PER_REV = 145.1
MM_PER_TICK = WHEEL_DIAMETER_MM * math.pi / ENCODER_TICKS_PER_REV   # ~2.54

JUMP_MM = 150.0          # one telemetry frame (~50 ms) cannot move a wheel this far
STALE_S = 1.0            # no encoder frame for this long -> odometry not trusted


class WSClient:
    """Just enough RFC 6455 for one long-lived text stream.

    Server frames are unmasked, client frames must be masked. Pings are
    answered: server.js terminates clients that miss its heartbeat.
    """

    def __init__(self, host, port, path="/", timeout=5.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        key = base64.b64encode(os.urandom(16)).decode()
        req = (f"GET {path} HTTP/1.1\r\nHost: {host}:{port}\r\n"
               "Upgrade: websocket\r\nConnection: Upgrade\r\n"
               f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n")
        self.sock.sendall(req.encode())
        hdr = b""
        while b"\r\n\r\n" not in hdr:
            chunk = self.sock.recv(1024)
            if not chunk:
                raise ConnectionError("closed during handshake")
            hdr += chunk
        head, self.buf = hdr.split(b"\r\n\r\n", 1)
        if b" 101 " not in head.split(b"\r\n", 1)[0]:
            raise ConnectionError("handshake refused: " + head.split(b"\r\n", 1)[0].decode(errors="replace"))
        self.sock.settimeout(timeout)

    def _read(self, n):
        while len(self.buf) < n:
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionError("closed")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def send(self, opcode, payload=b""):
        if isinstance(payload, str):
            payload = payload.encode()
        mask = os.urandom(4)
        n = len(payload)
        if n < 126:
            hdr = struct.pack("!BB", 0x80 | opcode, 0x80 | n)
        elif n < 65536:
            hdr = struct.pack("!BBH", 0x80 | opcode, 0x80 | 126, n)
        else:
            hdr = struct.pack("!BBQ", 0x80 | opcode, 0x80 | 127, n)
        masked = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
        self.sock.sendall(hdr + mask + masked)

    def recv_text(self):
        """Next complete text message; control frames handled in passing."""
        parts = []
        while True:
            b0, b1 = self._read(2)
            fin, op = b0 & 0x80, b0 & 0x0F
            n = b1 & 0x7F
            if n == 126:
                n = struct.unpack("!H", self._read(2))[0]
            elif n == 127:
                n = struct.unpack("!Q", self._read(8))[0]
            mask = self._read(4) if b1 & 0x80 else None
            data = self._read(n)
            if mask:
                data = bytes(b ^ mask[i % 4] for i, b in enumerate(data))
            if op == 0x9:                      # ping
                self.send(0xA, data)
                continue
            if op == 0xA:                      # pong
                continue
            if op == 0x8:
                raise ConnectionError("server closed")
            parts.append(data)
            if fin:
                return b"".join(parts).decode(errors="replace")

    def close(self):
        try:
            self.send(0x8)
        except OSError:
            pass
        self.sock.close()


class Odom:
    def __init__(self, host="192.168.7.2", port=8675, track_mm=200.0, log=print):
        self.host, self.port = host, port
        self.track_mm = float(track_mm)
        self.log = log
        self._lock = threading.Lock()
        self._want = threading.Event()     # run only while SLAM is on
        self._reset_pose()
        self.connected = False
        self.error = ""
        self.frames = 0
        self.pitch_deg = None
        self.t_pitch = 0.0

    def _reset_pose(self):
        self.x = self.y = self.th = 0.0
        self.t = 0.0
        self.prev = None                   # (left_ticks, right_ticks)

    # ---- control -------------------------------------------------------
    def start(self):
        self._want.set()

    def stop(self):
        self._want.clear()

    def run(self):
        while True:
            self._want.wait()
            try:
                ws = WSClient(self.host, self.port)
            except OSError as e:
                self._fail(f"connect {self.host}:{self.port}: {e}")
                time.sleep(2.0)
                continue
            self.connected, self.error = True, ""
            with self._lock:
                self.prev = None
            self.log(f"bone_odom: connected to {self.host}:{self.port}")
            try:
                ws.send(0x1, json.dumps({"type": "set_telemetry", "encoders": True}))
                last_ask = time.monotonic()
                while self._want.is_set():
                    msg = ws.recv_text()
                    self.feed(msg)
                    # The dashboard can switch encoders off; keep asking while
                    # they are missing, but not on every frame.
                    now = time.monotonic()
                    if self.stale() and now - last_ask > 3.0:
                        ws.send(0x1, json.dumps({"type": "set_telemetry", "encoders": True}))
                        last_ask = now
            except (OSError, ConnectionError, ValueError) as e:
                self._fail(f"stream: {e}")
                time.sleep(1.0)
            finally:
                ws.close()
                self.connected = False

    def _fail(self, msg):
        if msg != self.error:
            self.log("bone_odom: " + msg)
        self.error = msg
        self.connected = False

    # ---- integration ---------------------------------------------------
    def feed(self, text):
        """One telemetry line. Public so tests can drive it without a socket."""
        try:
            d = json.loads(text)
        except ValueError:
            return
        if d.get("type") != "telemetry":
            return
        imu = d.get("imu") or {}
        if "theta" in imu:
            self.pitch_deg = float(imu["theta"])
            self.t_pitch = time.monotonic()
        enc = d.get("encoders")
        if not enc or "left_ticks" not in enc:
            return
        L, R = int(enc["left_ticks"]), int(enc["right_ticks"])
        with self._lock:
            now = time.monotonic()
            if self.prev is not None:
                dl = (L - self.prev[0]) * MM_PER_TICK
                dr = (R - self.prev[1]) * MM_PER_TICK
                if abs(dl) < JUMP_MM and abs(dr) < JUMP_MM:
                    ds = 0.5 * (dl + dr) / 1000.0
                    dth = (dr - dl) / max(50.0, self.track_mm)
                    mid = self.th + 0.5 * dth
                    self.x += ds * math.cos(mid)
                    self.y += ds * math.sin(mid)
                    self.th = math.atan2(math.sin(self.th + dth), math.cos(self.th + dth))
            self.prev = (L, R)
            self.t = now
            self.frames += 1

    def pose(self):
        with self._lock:
            return self.x, self.y, self.th, self.t

    def stale(self):
        return time.monotonic() - self.t > STALE_S

    def pitch(self):
        """Pitch from balance in degrees, or None if not fresh."""
        if self.pitch_deg is None or time.monotonic() - self.t_pitch > STALE_S:
            return None
        return self.pitch_deg

    def status(self):
        x, y, th, _ = self.pose()
        return {"connected": self.connected, "error": self.error,
                "encoders_fresh": not self.stale(), "frames": self.frames,
                "pitch_deg": self.pitch(), "host": f"{self.host}:{self.port}",
                "odom": {"x": round(x, 3), "y": round(y, 3), "th_deg": round(math.degrees(th), 1)}}
