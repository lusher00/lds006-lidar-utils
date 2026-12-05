#!/usr/bin/env python3
"""Off-device tests for slam/: no ROS, no Bone, no scanner needed.

Covers the scan conversion (daemon clockwise bins -> LaserScan), the map
picture, wheel odometry integration, the stdlib websocket client against a
tiny local server (including the ping the Bone's server.js sends), and the
HTTP surface of the bridge with ROS absent.
"""
import base64
import hashlib
import json
import math
import os
import socket
import struct
import sys
import tempfile
import threading
import time
import unittest
import urllib.request
import zlib

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "slam"))
os.environ["SLAM_STATE_DIR"] = tempfile.mkdtemp()
os.environ["SLAM_HTTP_PORT"] = "0"

import bone_odom      # noqa: E402
import slam_bridge    # noqa: E402


class TestScan(unittest.TestCase):
    def test_clockwise_to_ccw(self):
        d = [0] * 360
        d[0] = 1000     # straight ahead
        d[90] = 2000    # daemon: 90 deg clockwise = robot's right
        d[270] = 3000   # robot's left
        r = slam_bridge.daemon_to_ranges(d)
        self.assertEqual(r[0], 1.0)
        # LaserScan +90 deg (index 90) is the robot's LEFT
        self.assertEqual(r[90], 3.0)
        self.assertEqual(r[270], 2.0)

    def test_invalid_is_inf(self):
        d = [-1, 0, 50, 7000] + [1000] * 356
        r = slam_bridge.daemon_to_ranges(d)
        self.assertEqual(r[0], float("inf"))          # stale
        self.assertTrue(all(math.isinf(x) for x in (r[359], r[358], r[357])))


class TestMap(unittest.TestCase):
    def test_png_rows_flipped(self):
        w, h = 4, 3
        data = [-1] * 4 + [0] * 4 + [100] * 4         # south row unknown, north row wall
        png = slam_bridge.grid_to_png(w, h, data)
        self.assertTrue(png.startswith(b"\x89PNG"))
        idat = png[png.index(b"IDAT") + 4:]
        raw = zlib.decompressobj().decompress(idat)
        rows = [raw[i * (w + 1) + 1:(i + 1) * (w + 1)] for i in range(h)]
        self.assertEqual(rows[0], bytes([235] * 4))   # north first
        self.assertEqual(rows[2], bytes([22] * 4))

    def test_pgm(self):
        p = slam_bridge.grid_to_pgm(2, 1, bytes([0, 100]))
        self.assertTrue(p.startswith(b"P5\n2 1\n255\n"))
        self.assertEqual(p[-2:], bytes([254, 0]))


def tele(L, R, theta=0.5):
    return json.dumps({"type": "telemetry", "imu": {"theta": theta},
                       "encoders": {"left_ticks": L, "right_ticks": R}})


class TestOdom(unittest.TestCase):
    def test_straight(self):
        o = bone_odom.Odom(track_mm=200)
        o.feed(tele(0, 0))
        for k in range(1, 41):
            o.feed(tele(k, k))
        x, y, th, _ = o.pose()
        self.assertAlmostEqual(x, 40 * bone_odom.MM_PER_TICK / 1000, places=6)
        self.assertAlmostEqual(y, 0.0, places=9)
        self.assertEqual(o.pitch(), 0.5)

    def test_turn_left_positive(self):
        o = bone_odom.Odom(track_mm=200)
        o.feed(tele(0, 0))
        o.feed(tele(-10, 10))
        _, _, th, _ = o.pose()
        self.assertAlmostEqual(th, 20 * bone_odom.MM_PER_TICK / 200, places=6)
        self.assertGreater(th, 0)

    def test_jump_dropped(self):
        o = bone_odom.Odom()
        o.feed(tele(0, 0))
        o.feed(tele(5000, 5000))        # zero_encoders / reconnect
        x, _, _, _ = o.pose()
        self.assertEqual(x, 0.0)
        o.feed(tele(5001, 5001))        # continues from the new base
        self.assertGreater(o.pose()[0], 0)

    def test_ignores_other_types(self):
        o = bone_odom.Odom()
        o.feed('{"type":"config"}')
        o.feed("not json")
        self.assertEqual(o.frames, 0)


class MiniWS(threading.Thread):
    """Accepts one client, pings it, sends text frames, records what it gets."""

    def __init__(self, frames):
        super().__init__(daemon=True)
        self.srv = socket.socket()
        self.srv.bind(("127.0.0.1", 0))
        self.srv.listen(1)
        self.port = self.srv.getsockname()[1]
        self.frames = frames
        self.got = []

    def run(self):
        c, _ = self.srv.accept()
        req = b""
        while b"\r\n\r\n" not in req:
            req += c.recv(1024)
        key = [ln.split(b": ")[1] for ln in req.split(b"\r\n") if ln.lower().startswith(b"sec-websocket-key")][0]
        acc = base64.b64encode(hashlib.sha1(key + b"258EAFA5-E914-47DA-95CA-C5AB0DC85B11").digest())
        c.sendall(b"HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                  b"Sec-WebSocket-Accept: " + acc + b"\r\n\r\n")
        c.sendall(b"\x89\x02hi")                      # ping
        for f in self.frames:
            b = f.encode()
            if len(b) < 126:
                c.sendall(bytes([0x81, len(b)]) + b)
            else:
                c.sendall(bytes([0x81, 126]) + struct.pack("!H", len(b)) + b)
        c.settimeout(2)
        buf = b""
        try:
            while True:
                d = c.recv(4096)
                if not d:
                    break
                buf += d
        except socket.timeout:
            pass
        # decode client frames (masked)
        while len(buf) >= 6:
            op, n = buf[0] & 0x0F, buf[1] & 0x7F
            mask, payload = buf[2:6], buf[6:6 + n]
            self.got.append((op, bytes(b ^ mask[i % 4] for i, b in enumerate(payload))))
            buf = buf[6 + n:]
        c.close()


class TestWS(unittest.TestCase):
    def test_roundtrip(self):
        big = json.dumps({"type": "telemetry", "pad": "x" * 300})
        srv = MiniWS(["hello", big])
        srv.start()
        ws = bone_odom.WSClient("127.0.0.1", srv.port)
        ws.send(0x1, '{"type":"set_telemetry","encoders":true}')
        self.assertEqual(ws.recv_text(), "hello")
        self.assertEqual(ws.recv_text(), big)
        ws.sock.close()
        srv.join(3)
        self.assertIn((0xA, b"hi"), srv.got)          # ping answered
        self.assertIn((0x1, b'{"type":"set_telemetry","encoders":true}'), srv.got)


class TestHTTP(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from http.server import ThreadingHTTPServer
        cls.b = slam_bridge.Bridge()
        cls.b.ros_error = "no rclpy (test)"
        cls.srv = ThreadingHTTPServer(("127.0.0.1", 0), slam_bridge.make_handler(cls.b))
        cls.url = f"http://127.0.0.1:{cls.srv.server_address[1]}"
        threading.Thread(target=cls.srv.serve_forever, daemon=True).start()

    @classmethod
    def tearDownClass(cls):
        cls.srv.shutdown()

    def post(self, body):
        req = urllib.request.Request(self.url + "/control", json.dumps(body).encode(),
                                     {"Content-Type": "application/json"})
        with urllib.request.urlopen(req) as r:
            return json.loads(r.read())

    def test_status_cors(self):
        with urllib.request.urlopen(self.url + "/status") as r:
            self.assertEqual(r.headers["Access-Control-Allow-Origin"], "*")
            st = json.loads(r.read())
        self.assertFalse(st["ros_ok"])
        self.assertIn("bone", st)

    def test_settings_live_and_saved(self):
        out = self.post({"track_mm": 215, "max_tilt_deg": 4})
        self.assertEqual(out["track_mm"], 215.0)
        self.assertEqual(self.b.odom.track_mm, 215.0)
        with open(self.b.state_path) as f:
            self.assertEqual(json.load(f)["max_tilt_deg"], 4.0)

    def test_enable_without_ros_reports(self):
        out = self.post({"enabled": True})
        self.assertTrue(out["status"]["enabled"])
        self.assertFalse(out["status"]["running"])
        self.assertIn("ROS 2 not available", out["status"]["error"])
        self.post({"enabled": False})

    def test_map_png(self):
        try:
            urllib.request.urlopen(self.url + "/map.png")
            self.b.map_png = None
        except urllib.error.HTTPError as e:
            self.assertEqual(e.code, 404)
        self.b.on_map(3, 2, 0.05, -1.0, -2.0, bytes([0, 100, 255, 0, 0, 0]))
        with urllib.request.urlopen(self.url + "/map.png") as r:
            self.assertEqual(r.headers["Content-Type"], "image/png")
        with urllib.request.urlopen(self.url + "/status") as r:
            m = json.loads(r.read())["map"]
        self.assertEqual((m["w"], m["h"], m["x0"], m["y0"]), (3, 2, -1.0, -2.0))
        saved = self.post({"save": True})["saved"]
        self.assertTrue(os.path.exists(saved + ".pgm") and os.path.exists(saved + ".yaml"))

    def test_bad_body(self):
        req = urllib.request.Request(self.url + "/control", b"[1]")
        with self.assertRaises(urllib.error.HTTPError) as cm:
            urllib.request.urlopen(req)
        self.assertEqual(cm.exception.code, 400)


if __name__ == "__main__":
    unittest.main(verbosity=2)
