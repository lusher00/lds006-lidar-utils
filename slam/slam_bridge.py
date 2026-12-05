#!/usr/bin/env python3
"""slam_bridge.py — the balance bot's 2D SLAM, on the Pi: slam_toolbox fed by
the lidar daemon and the Bone's wheel odometry, with the map served to the HUD.

    lidar_server.py :8081/scan ──▶ /scan (LaserScan) ─┐
    Bone ws :8675 encoders    ──▶ /odom + TF odom→base_link ─┤──▶ slam_toolbox ──▶ /map, TF map→odom
                                                      │                       │
    HUD (tracker page) ◀── :8082 /status /map.png ◀───┴───────────────────────┘

Why a bridge and not ROS drivers: the lidar daemon already owns the serial
port and the Bone already streams its encoders, and both keep working for
everything else. This node only translates. slam_toolbox runs as a child
process, so the HUD switch can start and stop it and Reset is a restart.

HTTP, JSON, CORS-open (the bot dashboard on the Bone is cross-origin too):

  GET  /status    enabled/running, pose in the map, map meta, odometry and
                  scan health, settings
  GET  /map.png   the current map, grey: unknown dark, free mid, walls bright.
                  Row 0 is north (max y); /status map.x0,y0 is the bottom-left
                  corner in metres, map.res metres a pixel
  POST /control   any of {"enabled": bool, "reset": true, "save": true,
                  "track_mm": n, "max_tilt_deg": n, "lidar_x_mm": n}
                  — every setting is live and kept across restarts

Frames: base_link = robot centre on the floor, x forward, y left. laser =
base_link shifted by lidar_x_mm forward (the daemon's angles are already in
the robot's heading, so no rotation). The daemon's angles run clockwise from
forward; LaserScan's run counter-clockwise, so bin i of the published scan is
daemon bin (360 - i) mod 360.

Balancing: the bot leans to brake and accelerate, which tilts the scan plane
into the floor or over the furniture. Scans taken with |pitch| above
max_tilt_deg (pitch from balance, from the Bone's telemetry) are dropped, not
published.

Env: SLAM_HTTP_PORT (8082), SLAM_LIDAR_URL (http://127.0.0.1:8081/scan),
SLAM_BONE_HOST (192.168.7.2), SLAM_BONE_PORT (8675), SLAM_STATE_DIR
(~/.local/share/slam — settings and saved maps; outside the deployed tree so a
deploy cannot wipe them).
"""

import json
import math
import os
import signal
import struct
import subprocess
import threading
import time
import urllib.request
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    from . import bone_odom          # package import (tests)
except ImportError:
    import bone_odom                 # run as a script

HERE = os.path.dirname(os.path.abspath(__file__))
HTTP_PORT = int(os.environ.get("SLAM_HTTP_PORT", "8082"))
LIDAR_URL = os.environ.get("SLAM_LIDAR_URL", "http://127.0.0.1:8081/scan")
BONE_HOST = os.environ.get("SLAM_BONE_HOST", "192.168.7.2")
BONE_PORT = int(os.environ.get("SLAM_BONE_PORT", "8675"))
STATE_DIR = os.path.expanduser(os.environ.get("SLAM_STATE_DIR", "~/.local/share/slam"))
PARAMS = os.path.join(HERE, "slam_params.yaml")

RANGE_MIN_M = 0.12
RANGE_MAX_M = 6.0

DEFAULTS = {"enabled": False, "track_mm": 200.0, "max_tilt_deg": 6.0, "lidar_x_mm": 0.0}


def log(msg):
    print(msg, flush=True)


# ---------------------------------------------------------------- conversions
# Plain functions, no ROS, so the tests can check them anywhere.

def daemon_to_ranges(dist_mm):
    """Daemon bins (mm, clockwise from forward; 0 = no return, -1 = stale)
    -> LaserScan ranges in metres, counter-clockwise from forward.
    No return and stale both become +inf: "nothing seen", which slam_toolbox
    ignores instead of drawing a wall."""
    n = len(dist_mm)
    out = []
    for i in range(n):
        d = dist_mm[(n - i) % n]
        m = d / 1000.0 if d is not None and d > 0 else float("inf")
        out.append(m if RANGE_MIN_M <= m <= RANGE_MAX_M else float("inf"))
    return out


def grid_to_png(width, height, data):
    """OccupancyGrid data (row 0 = south, -1 unknown, 0..100) -> grey PNG,
    row 0 = north."""
    lut = bytearray(256)
    for v in range(256):
        s = v - 256 if v > 127 else v           # int8
        if s < 0:
            lut[v] = 22                          # unknown: near the HUD's black
        elif s < 25:
            lut[v] = 58                          # free
        elif s < 65:
            lut[v] = 120                         # undecided
        else:
            lut[v] = 235                         # wall
    raw = bytes((x & 0xFF) for x in data) if not isinstance(data, (bytes, bytearray)) else bytes(data)
    rows = []
    for r in range(height - 1, -1, -1):
        rows.append(b"\x00" + raw[r * width:(r + 1) * width].translate(lut))
    return png_gray(width, height, b"".join(rows))


def png_gray(w, h, filtered_rows):
    def chunk(t, d):
        c = struct.pack("!I", len(d)) + t + d
        return c + struct.pack("!I", zlib.crc32(t + d) & 0xFFFFFFFF)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack("!IIBBBBB", w, h, 8, 0, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(filtered_rows, 6)) + chunk(b"IEND", b""))


def grid_to_pgm(width, height, data):
    """map_server format (nav2 can load it later): 254 free, 0 wall, 205 unknown."""
    px = bytearray()
    for r in range(height - 1, -1, -1):
        for x in data[r * width:(r + 1) * width]:
            s = x - 256 if x > 127 else x
            px.append(205 if s < 0 else (0 if s >= 65 else (254 if s < 25 else 205)))
    return f"P5\n{width} {height}\n255\n".encode() + bytes(px)


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# -------------------------------------------------------------------- bridge
class Bridge:
    def __init__(self):
        os.makedirs(STATE_DIR, exist_ok=True)
        self.state_path = os.path.join(STATE_DIR, "settings.json")
        self.cfg = dict(DEFAULTS)
        try:
            with open(self.state_path) as f:
                self.cfg.update({k: v for k, v in json.load(f).items() if k in DEFAULTS})
        except (OSError, ValueError):
            pass
        self.lock = threading.Lock()
        self.odom = bone_odom.Odom(BONE_HOST, BONE_PORT, self.cfg["track_mm"], log=log)
        self.proc = None                 # slam_toolbox launch
        self.proc_started = 0.0
        self.error = ""
        self.ros_ok = False
        self.ros_error = ""
        # outputs
        self.map_png = None
        self.map_grid = None             # (w, h, data, res, x0, y0)
        self.map_meta = None
        self.map_version = 0
        self.map_t = 0.0
        self.pose = None                 # (x, y, th, monotonic)
        self.trail = []
        # scan counters
        self.scan_rev = None
        self.scan_t = 0.0
        self.scans_pub = 0
        self.scans_tilt = 0
        self.scan_error = ""
        self.node = None

    # ---- settings ----------------------------------------------------------
    def save_cfg(self):
        try:
            with open(self.state_path + ".tmp", "w") as f:
                json.dump(self.cfg, f)
            os.replace(self.state_path + ".tmp", self.state_path)
        except OSError as e:
            log(f"slam: could not save settings: {e}")

    def control(self, body):
        out = {}
        with self.lock:
            for k in ("track_mm", "max_tilt_deg", "lidar_x_mm"):
                if k in body:
                    self.cfg[k] = float(body[k])
                    out[k] = self.cfg[k]
            self.odom.track_mm = self.cfg["track_mm"]
            if "enabled" in body:
                self.cfg["enabled"] = bool(body["enabled"])
                out["enabled"] = self.cfg["enabled"]
            self.save_cfg()
        if "lidar_x_mm" in body and self.node is not None:
            self.node.send_static_tf(self.cfg["lidar_x_mm"])
        if "enabled" in body:
            self.apply_enabled()
        if body.get("reset"):
            self.reset()
            out["reset"] = True
        if body.get("save"):
            out["saved"] = self.save_map()
        return out

    # ---- slam_toolbox process ---------------------------------------------
    def apply_enabled(self):
        if self.cfg["enabled"]:
            self.odom.start()
            self.start_slam()
        else:
            self.stop_slam()
            self.odom.stop()

    def start_slam(self):
        if self.proc and self.proc.poll() is None:
            return
        if not self.ros_ok:
            self.error = "ROS 2 not available: " + self.ros_error
            return
        cmd = ["ros2", "launch", "slam_toolbox", "online_async_launch.py",
               f"slam_params_file:={PARAMS}", "use_sim_time:=false"]
        log("slam: starting slam_toolbox")
        try:
            self.proc = subprocess.Popen(cmd, start_new_session=True)
            self.proc_started = time.monotonic()
            self.error = ""
        except OSError as e:
            self.error = f"could not start slam_toolbox: {e}"
            log("slam: " + self.error)

    def stop_slam(self):
        p, self.proc = self.proc, None
        if not p or p.poll() is not None:
            return
        log("slam: stopping slam_toolbox")
        for sig, wait in ((signal.SIGINT, 5), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                return
            try:
                p.wait(wait)
                return
            except subprocess.TimeoutExpired:
                continue

    def reset(self):
        """A fresh map: restart slam_toolbox, forget the old picture."""
        self.stop_slam()
        with self.lock:
            self.map_png = self.map_grid = self.map_meta = None
            self.map_version += 1
            self.pose = None
            self.trail = []
        if self.cfg["enabled"]:
            self.start_slam()

    def running(self):
        return bool(self.proc and self.proc.poll() is None)

    def watchdog(self):
        """slam_toolbox died while enabled -> start it again, at most every 5 s."""
        while True:
            time.sleep(1.0)
            if self.cfg["enabled"] and not self.running() and time.monotonic() - self.proc_started > 5:
                if self.proc is not None:
                    self.error = f"slam_toolbox exited ({self.proc.returncode}), restarting"
                    log("slam: " + self.error)
                self.proc = None
                self.start_slam()

    def save_map(self):
        with self.lock:
            g = self.map_grid
        if not g:
            return None
        w, h, data, res, x0, y0 = g
        base = os.path.join(STATE_DIR, "maps", time.strftime("map-%Y%m%d-%H%M%S"))
        os.makedirs(os.path.dirname(base), exist_ok=True)
        with open(base + ".pgm", "wb") as f:
            f.write(grid_to_pgm(w, h, data))
        with open(base + ".png", "wb") as f:
            f.write(self.map_png or b"")
        with open(base + ".yaml", "w") as f:
            f.write(f"image: {os.path.basename(base)}.pgm\nmode: trinary\nresolution: {res}\n"
                    f"origin: [{x0}, {y0}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
        log(f"slam: map saved to {base}.*")
        return base

    # ---- map / pose in (called from the ROS node) ---------------------------
    def on_map(self, w, h, res, x0, y0, data):
        png = grid_to_png(w, h, data)
        with self.lock:
            self.map_grid = (w, h, data, res, x0, y0)
            self.map_png = png
            self.map_version += 1
            self.map_t = time.monotonic()
            self.map_meta = {"res": res, "x0": round(x0, 3), "y0": round(y0, 3),
                             "w": w, "h": h, "version": self.map_version}

    def on_pose(self, x, y, th):
        with self.lock:
            self.pose = (x, y, th, time.monotonic())
            if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.05:
                self.trail.append((round(x, 3), round(y, 3)))
                del self.trail[:-3000]

    # ---- scan pump ----------------------------------------------------------
    def scan_loop(self):
        """Poll the daemon about twice a revolution; publish each new one."""
        while True:
            if not self.cfg["enabled"] or self.node is None:
                time.sleep(0.5)
                continue
            try:
                with urllib.request.urlopen(LIDAR_URL, timeout=1.0) as r:
                    d = json.loads(r.read())
                self.scan_error = ""
            except Exception as e:                          # noqa: BLE001
                self.scan_error = f"lidar daemon: {e}"
                time.sleep(1.0)
                continue
            rev = d.get("rev")
            if rev is not None and rev == self.scan_rev:
                time.sleep(0.05)
                continue
            self.scan_rev = rev
            pitch = self.odom.pitch()
            if pitch is not None and abs(pitch) > self.cfg["max_tilt_deg"]:
                self.scans_tilt += 1
            else:
                self.node.publish_scan(daemon_to_ranges(d.get("dist") or []))
                self.scans_pub += 1
                self.scan_t = time.monotonic()
            time.sleep(0.1)

    # ---- status -------------------------------------------------------------
    def status(self):
        now = time.monotonic()
        with self.lock:
            pose = self.pose
            st = {
                "enabled": self.cfg["enabled"],
                "running": self.running(),
                "ros_ok": self.ros_ok,
                "error": self.error or self.ros_error or self.scan_error,
                "settings": dict(self.cfg),
                "map": dict(self.map_meta) if self.map_meta else None,
                "map_age_s": round(now - self.map_t, 1) if self.map_t else None,
                "pose": None if not pose else {
                    "x": round(pose[0], 3), "y": round(pose[1], 3),
                    "th_deg": round(math.degrees(pose[2]), 1), "age_s": round(now - pose[3], 2)},
                "trail": list(self.trail[-1500:]),
                "scan": {"published": self.scans_pub, "skipped_tilt": self.scans_tilt,
                         "age_s": round(now - self.scan_t, 2) if self.scan_t else None,
                         "error": self.scan_error},
                "bone": self.odom.status(),
            }
        return st


# ------------------------------------------------------------------ ROS side
def make_node(bridge):
    """Everything that needs rclpy. Imported here so the HTTP side (and the
    tests) work on a machine without ROS."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry, OccupancyGrid
    from sensor_msgs.msg import LaserScan
    from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster, Buffer, TransformListener

    class SlamBridgeNode(Node):
        def __init__(self):
            super().__init__("bbot_slam_bridge")
            self.scan_pub = self.create_publisher(LaserScan, "scan", 10)
            self.odom_pub = self.create_publisher(Odometry, "odom", 10)
            self.tfb = TransformBroadcaster(self)
            self.stfb = StaticTransformBroadcaster(self)
            self.send_static_tf(bridge.cfg["lidar_x_mm"])
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(OccupancyGrid, "map", self.on_map, qos)
            self.tf_buf = Buffer()
            self.tf_listen = TransformListener(self.tf_buf, self)
            self.create_timer(0.05, self.pub_odom)        # 20 Hz odom + TF
            self.create_timer(0.2, self.read_pose)        # 5 Hz pose for the HUD

        def _tf(self, parent, child, x, y, th, stamp):
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = parent
            t.child_frame_id = child
            t.transform.translation.x = float(x)
            t.transform.translation.y = float(y)
            t.transform.rotation.z = math.sin(th / 2)
            t.transform.rotation.w = math.cos(th / 2)
            return t

        def send_static_tf(self, lidar_x_mm):
            self.stfb.sendTransform(self._tf("base_link", "laser", lidar_x_mm / 1000.0, 0.0, 0.0,
                                             self.get_clock().now().to_msg()))

        def pub_odom(self):
            # Published even with the Bone gone (pose frozen), so slam_toolbox
            # always has odom->base_link and falls back to scan matching.
            x, y, th, _ = bridge.odom.pose()
            stamp = self.get_clock().now().to_msg()
            self.tfb.sendTransform(self._tf("odom", "base_link", x, y, th, stamp))
            o = Odometry()
            o.header.stamp = stamp
            o.header.frame_id = "odom"
            o.child_frame_id = "base_link"
            o.pose.pose.position.x = float(x)
            o.pose.pose.position.y = float(y)
            o.pose.pose.orientation.z = math.sin(th / 2)
            o.pose.pose.orientation.w = math.cos(th / 2)
            self.odom_pub.publish(o)

        def publish_scan(self, ranges):
            s = LaserScan()
            s.header.stamp = self.get_clock().now().to_msg()
            s.header.frame_id = "laser"
            n = len(ranges)
            s.angle_min = 0.0
            s.angle_increment = 2 * math.pi / n
            s.angle_max = s.angle_increment * (n - 1)
            s.scan_time = 0.2
            s.time_increment = 0.0
            s.range_min = RANGE_MIN_M
            s.range_max = RANGE_MAX_M
            s.ranges = ranges
            self.scan_pub.publish(s)

        def on_map(self, m):
            i = m.info
            bridge.on_map(i.width, i.height, i.resolution, i.origin.position.x,
                          i.origin.position.y,
                          m.data.tobytes() if hasattr(m.data, "tobytes") else bytes(v & 0xFF for v in m.data))

        def read_pose(self):
            try:
                t = self.tf_buf.lookup_transform("map", "base_link", rclpy.time.Time())
            except Exception:                                   # noqa: BLE001
                return
            tr = t.transform.translation
            bridge.on_pose(tr.x, tr.y, yaw_from_quat(t.transform.rotation))

    rclpy.init()
    return rclpy, SlamBridgeNode()


# ---------------------------------------------------------------------- HTTP
def make_handler(bridge):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):
            pass

        def _send(self, code, body, ctype="application/json"):
            raw = body if isinstance(body, bytes) else body.encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(raw)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(raw)

        def do_OPTIONS(self):
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Content-Length", "0")
            self.end_headers()

        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/status":
                self._send(200, json.dumps(bridge.status()))
            elif path == "/map.png":
                png = bridge.map_png
                if png is None:
                    self._send(404, json.dumps({"error": "no map yet"}))
                else:
                    self._send(200, png, "image/png")
            elif path in ("/", "/index.html"):
                self._send(200, "bbot SLAM bridge (slam_toolbox). GET /status, GET /map.png, "
                                "POST /control\n", "text/plain")
            else:
                self._send(404, json.dumps({"error": "not found"}))

        def do_POST(self):
            if self.path.split("?")[0] != "/control":
                self._send(404, json.dumps({"error": "not found"}))
                return
            try:
                n = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(n) or b"{}")
                if not isinstance(body, dict):
                    raise ValueError("expected an object")
                out = bridge.control(body)
            except (ValueError, TypeError) as e:
                self._send(400, json.dumps({"error": f"bad body: {e}"}))
                return
            self._send(200, json.dumps({"ok": True, **out, "status": bridge.status()}))

    return Handler


def main():
    bridge = Bridge()
    threading.Thread(target=bridge.odom.run, daemon=True).start()
    threading.Thread(target=bridge.scan_loop, daemon=True).start()
    threading.Thread(target=bridge.watchdog, daemon=True).start()
    try:
        rclpy, node = make_node(bridge)
        bridge.node = node
        bridge.ros_ok = True
        threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    except Exception as e:                                       # noqa: BLE001
        bridge.ros_error = f"{type(e).__name__}: {e}"
        log("slam: ROS 2 not available, serving status only: " + bridge.ros_error)
    bridge.apply_enabled()
    srv = ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), make_handler(bridge))

    def bye(*_):
        bridge.stop_slam()
        os._exit(0)
    signal.signal(signal.SIGTERM, bye)
    signal.signal(signal.SIGINT, bye)
    log(f"slam bridge: http://0.0.0.0:{HTTP_PORT}  lidar {LIDAR_URL}  bone {BONE_HOST}:{BONE_PORT}"
        f"  enabled={bridge.cfg['enabled']}")
    srv.serve_forever()


if __name__ == "__main__":
    main()
