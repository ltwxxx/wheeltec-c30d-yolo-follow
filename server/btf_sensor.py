#!/usr/bin/env python3
"""BTF sensor bridge — READ ONLY.

Runs inside the existing ROS 2 container.  It subscribes to existing topics,
never publishes a topic, never calls a service, and exposes the latest snapshot
on 127.0.0.1:18812 for the new host-side observation Hub.

Deployed under: /home/wheeltec/phone-bt-follow/btf_sensor.py
"""
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import queue
import signal
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


SENSOR_PORT = 18812

# --- Camera picture modes (selected from the web page via /camera_mode) -----
# smooth: 无敌流畅 (流畅 + 低延迟) — native 640x480, q88, zero-copy, every frame
#         (~30 fps, encode ~5 ms, frame age 1-12 ms, ~41 KB/frame) -> lowest lag.
# hd    : 无敌高清 — native 640x480, q96, sharpest JPEG (~82 KB/frame, still ~30 fps).
CAMERA_MODES = {
    "smooth": {"label": "无敌流畅", "width": 640, "height": 480, "quality": 88, "fps_cap": 60.0},
    "hd": {"label": "无敌高清", "width": 640, "height": 480, "quality": 96, "fps_cap": 60.0},
    # off: 无画面操作 — the image subscription is destroyed (no 921 KB/frame DDS
    # copy, no JPEG encode, no MJPEG upload); CPU + Wi-Fi go to the control loop.
    "off": {"label": "无画面", "width": 0, "height": 0, "quality": 0, "fps_cap": 60.0},
}
DEFAULT_CAMERA_MODE = "smooth"


def finite(v):
    return isinstance(v, (int, float)) and math.isfinite(v)


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RateTracker:
    def __init__(self, window_s=3.0):
        self.window_s = window_s
        self.times = deque()

    def hit(self, now):
        self.times.append(now)
        while self.times and now - self.times[0] > self.window_s:
            self.times.popleft()

    def rate_hz(self, now):
        if len(self.times) < 2:
            return 0.0
        dt = self.times[-1] - self.times[0]
        return round((len(self.times) - 1) / dt, 2) if dt > 0 else 0.0


class SensorBridge(Node):
    def __init__(self):
        super().__init__("btf_sensor_bridge_readonly")
        self.lock = threading.RLock()
        self.scan = None
        self.scan_at = None
        self.scan_rate = RateTracker()
        self.odom = None
        self.odom_at = None
        self.odom_rate = RateTracker()
        self.voltage = None
        self.voltage_at = None
        self.voltage_rate = RateTracker()
        self.camera = {}
        self._cam_jpeg = None
        self._cam_at = None
        self._cam_size = [0, 0]
        self._cam_times = deque(maxlen=40)
        self._cam_last = 0.0
        self._cam_err = None
        # Image conversion/JPEG encode runs in a worker thread: doing it inline
        # in the ROS callback blocked the single-threaded executor, delaying
        # /odom and /scan callbacks by up to the encode time.
        self._cam_q = queue.Queue(maxsize=1)
        self._cam_mode = DEFAULT_CAMERA_MODE
        # Frame notification for the MJPEG stream (push on new frame = low latency).
        self._cam_cond = threading.Condition(self.lock)
        self._cam_seq = 0
        self._cam_cap_ts = 0.0     # monotonic time when the ROS frame was accepted
        self._cam_lat_ms = None    # capture -> encoded latency
        self._cam_qwait_ms = None  # time waiting in the 1-slot queue
        threading.Thread(target=self._camera_worker, name="btf-cam-encode", daemon=True).start()
        self.cmd_vel = {"publishers": [], "subscribers": [], "publisher_count": 0,
                        "subscriber_count": 0, "unique": False, "error": None}
        self.errors = []
        self._spin_hist = deque(maxlen=9)
        self._rays_hist = deque(maxlen=9)
        qos = 10
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos)
        self.create_subscription(Float32, "/PowerVoltage", self.on_voltage, qos)
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self.on_color_info, qos)
        self.create_subscription(CameraInfo, "/camera/depth/camera_info", self.on_depth_info, qos)
        # Live RGB for the new WASD drive page (read-only subscriber; JPEG for the browser).
        self._img_sub = self.create_subscription(Image, "/camera/color/image_raw", self.on_image, qos_profile_sensor_data)
        self.create_timer(1.0, self.poll_graph)

    # ---- subscriptions (no publishers are ever created here) -----------------
    def on_scan(self, msg):
        now = time.monotonic()
        n = len(msg.ranges)
        step = float(msg.angle_increment)
        base = float(msg.angle_min)
        finite_ranges = []
        front = left = right = rear = spin = None
        front_angle = None
        bins = [None] * 360
        for i, r in enumerate(msg.ranges):
            r = float(r)
            if not math.isfinite(r) or r <= 0.0:
                continue
            finite_ranges.append(r)
            deg = math.degrees(base + i * step)
            deg = ((deg + 180.0) % 360.0) - 180.0
            # Sub-0.20 m returns are the chassis/mount/wiring seen by the
            # centred lidar (observed as fixed 165-177 deg echoes at 0.15-0.18 m),
            # not free-space obstacles.  Exclude them from the rotation-clearance
            # metric only; front/left/right/rear and nearest_m keep raw values.
            if r >= 0.20 and (spin is None or r < spin):
                spin = r
            if abs(deg) <= 20.0:
                if front is None or r < front:
                    front = r
                    front_angle = deg
            if 45.0 <= deg <= 135.0 and (left is None or r < left):
                left = r
            if -135.0 <= deg <= -45.0 and (right is None or r < right):
                right = r
            if abs(deg) >= 150.0 and (rear is None or r < rear):
                rear = r
            idx = int(round(deg + 180.0)) % 360
            if bins[idx] is None or r < bins[idx]:
                bins[idx] = round(r, 3)
        self.scan_rate.hit(now)
        # Robust spin clearance: a single stray near return (e.g. 0.15 m at one
        # angle for one frame) must not be mistaken for a solid obstacle.  Use
        # the median of the last 7 frames and count how many frames had any
        # return below 0.30 m.
        stable_spin = spin
        near_frames = 0
        if spin is not None:
            self._spin_hist.append(spin)
            near_frames = sum(1 for v in self._spin_hist if v < 0.30)
            self._rays_hist.append(bins)
            # Robust rotation clearance: take the median across the last 9
            # frames FOR EACH ANGLE first, then the minimum over angles.  Fixed
            # self-occlusion returns at 165-177 deg (0.15-0.18 m, seen in ~35%
            # of frames) do not survive a per-angle median, while a real
            # persistent obstacle does.  Fallback to single-frame min early on.
            if len(self._rays_hist) >= 3:
                per_angle = []
                frames = list(self._rays_hist)
                for idx in range(360):
                    vals = [f[idx] for f in frames if f[idx] is not None and f[idx] >= 0.20]
                    if vals:
                        vals.sort()
                        per_angle.append(vals[len(vals) // 2])
                if per_angle:
                    stable_spin = min(per_angle)
        with self.lock:
            self.scan_at = now
            self.scan = {
                "available": True,
                "frame_id": msg.header.frame_id or "laser",
                "n": n,
                "finite": len(finite_ranges),
                "angle_min": round(base, 6),
                "angle_max": round(float(msg.angle_max), 6),
                "angle_increment": round(step, 8),
                "range_min": round(float(msg.range_min), 4),
                "range_max": round(float(msg.range_max), 4),
                "front_min_m": round(front, 4) if front is not None else None,
                "front_min_angle_deg": round(front_angle, 2) if front_angle is not None else None,
                "left_min_m": round(left, 4) if left is not None else None,
                "right_min_m": round(right, 4) if right is not None else None,
                "rear_min_m": round(rear, 4) if rear is not None else None,
                "spin_min_m": round(spin, 4) if spin is not None else None,
                "spin_min_stable_m": round(stable_spin, 4) if stable_spin is not None else None,
                "spin_near_frames": near_frames, "spin_hist_window": 9,
                "spin_hist_len": len(self._spin_hist),
                "rays_deg": bins,
                "nearest_m": round(min(finite_ranges), 4) if finite_ranges else None,
            }

    def on_odom(self, msg):
        now = time.monotonic()
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        tw = msg.twist.twist
        self.odom_rate.hit(now)
        with self.lock:
            self.odom_at = now
            self.odom = {
                "available": True,
                "frame_id": msg.header.frame_id,
                "child_frame_id": msg.child_frame_id,
                "x": round(float(p.x), 4),
                "y": round(float(p.y), 4),
                "z_raw_field": round(float(p.z), 4),
                "yaw_rad": round(float(quat_yaw(q)), 4),
                "vx_mps": round(float(tw.linear.x), 4),
                "vy_mps": round(float(tw.linear.y), 4),
                "wz_rads": round(float(tw.angular.z), 4),
            }

    def on_voltage(self, msg):
        now = time.monotonic()
        v = float(msg.data)
        self.voltage_rate.hit(now)
        with self.lock:
            self.voltage = v if finite(v) else None
            self.voltage_at = now

    def on_color_info(self, msg):
        self._camera_info("color", msg)

    def on_depth_info(self, msg):
        self._camera_info("depth", msg)

    def _camera_info(self, key, msg):
        now = time.monotonic()
        with self.lock:
            c = self.camera.setdefault(key, {"times": deque(), "width": 0, "height": 0, "frame_id": ""})
            c["times"].append(now)
            while c["times"] and now - c["times"][0] > 3.0:
                c["times"].popleft()
            c["width"] = int(msg.width)
            c["height"] = int(msg.height)
            c["frame_id"] = msg.header.frame_id
            c["at"] = now

    def on_image(self, msg):
        """ROS callback: only copy the raw frame into a 1-slot queue (~8 fps).
        numpy/cv2 conversion + JPEG encode happens in _camera_worker so the
        rclpy executor stays free for odom/scan/lidar callbacks."""
        now = time.monotonic()
        with self.lock:
            cur = self._cam_mode
            mode = CAMERA_MODES.get(cur) or CAMERA_MODES[DEFAULT_CAMERA_MODE]
        if cur == "off":
            return
        if now - self._cam_last < (1.0 / float(mode["fps_cap"])) - 1e-4:
            return
        self._cam_last = now
        try:
            w, h = int(msg.width), int(msg.height)
            if w <= 0 or h <= 0 or w * h > 2_000_000:
                return
            # zero-copy: msg.data is array('B') and stays alive via the tuple ref
            # (bytes(msg.data) copied 921 KB per frame on the ROS executor thread)
            self._cam_cap_ts = now
            item = (msg.data, w, h, int(msg.step), str(msg.encoding), now)
            try:
                self._cam_q.put_nowait(item)
            except queue.Full:
                try:
                    self._cam_q.get_nowait()
                except queue.Empty:
                    pass
                try:
                    self._cam_q.put_nowait(item)
                except queue.Full:
                    pass
        except Exception as exc:  # noqa: BLE001
            with self.lock:
                self._cam_err = f"{type(exc).__name__}: {str(exc)[:100]}"

    def _camera_worker(self):
        try:
            import numpy as np
            import cv2
            # 640x480 encode is faster single-threaded (measured 4.38 ms vs 4.57 ms
            # with 4 threads) and avoids stealing cycles from the camera driver and
            # the legacy follower on this 4-core Pi.
            cv2.setNumThreads(1)
        except Exception as exc:  # noqa: BLE001
            with self.lock:
                self._cam_err = f"cv2 import: {type(exc).__name__}: {str(exc)[:100]}"
            return
        while True:
            try:
                data, w, h, step, enc, cap_ts = self._cam_q.get()
                q_got = time.monotonic()
            except Exception:
                continue
            with self.lock:
                if self._cam_mode == "off":
                    continue
            try:
                arr = np.frombuffer(data, dtype=np.uint8)   # data is array('B') buffer (no copy)
                if len(arr) < h * step:
                    continue
                arr = arr.reshape((h, step))[:, :w * 3].reshape(h, w, 3)
                if enc == "rgb8":
                    bgr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
                elif enc == "bgr8":
                    bgr = arr
                elif enc == "mono8":
                    bgr = cv2.cvtColor(arr[:, :, 0], cv2.COLOR_GRAY2BGR)
                else:
                    continue
                with self.lock:
                    mode = CAMERA_MODES.get(self._cam_mode) or CAMERA_MODES[DEFAULT_CAMERA_MODE]
                tw, th, q = int(mode["width"]), int(mode["height"]), int(mode["quality"])
                # resize only when the source is larger than the target (or target differs)
                if w != tw or h != th:
                    interp = cv2.INTER_AREA if (tw < w) else cv2.INTER_LINEAR
                    small = cv2.resize(bgr, (tw, th), interpolation=interp)
                else:
                    small = bgr
                ok, jenc = cv2.imencode(".jpg", small, [int(cv2.IMWRITE_JPEG_QUALITY), q])
                if not ok:
                    continue
                now = time.monotonic()
                with self.lock:
                    if self._cam_mode == "off":
                        continue          # an in-flight frame finished after switching off
                    self._cam_jpeg = jenc.tobytes()
                    self._cam_at = now
                    self._cam_cap_ts = cap_ts
                    self._cam_lat_ms = round((now - cap_ts) * 1000.0, 2)
                    self._cam_qwait_ms = round((q_got - cap_ts) * 1000.0, 2)
                    self._cam_enc_ms = round((now - q_got) * 1000.0, 2)
                    self._cam_size = [int(small.shape[1]), int(small.shape[0])]
                    self._cam_times.append(now)
                    self._cam_err = None
                    self._cam_seq += 1
                    self._cam_cond.notify_all()
            except Exception as exc:  # noqa: BLE001
                with self.lock:
                    self._cam_err = f"{type(exc).__name__}: {str(exc)[:100]}"

    # ---- graph introspection: tells the UI whether /cmd_vel is still single-owner
    def endpoint_names(self, items):
        # rclpy Humble's TopicEndpointInfo exposes node_name/node_namespace.
        # These stacks run in the root namespace; use node_name and normalise.
        return ["/" + str(item.node_name).lstrip("/") for item in items]

    def poll_graph(self):
        try:
            pubs = self.endpoint_names(self.get_publishers_info_by_topic("/cmd_vel"))
            subs = self.endpoint_names(self.get_subscriptions_info_by_topic("/cmd_vel"))
            unique = (len(pubs) == 1 and pubs[0] == "/codex_follow_actuator"
                      and len(subs) == 1 and subs[0] == "/wheeltec_robot")
            with self.lock:
                self.cmd_vel = {"publishers": pubs, "subscribers": subs,
                                "publisher_count": len(pubs), "subscriber_count": len(subs),
                                "unique": bool(unique), "error": None}
        except Exception as exc:  # pragma: no cover - depends on live graph
            with self.lock:
                self.cmd_vel = {"publishers": [], "subscribers": [], "publisher_count": 0,
                                "subscriber_count": 0, "unique": False, "error": str(exc)[:200]}

    def _attach_camera(self):
        """(Re)subscribe to /camera/color/image_raw."""
        if getattr(self, "_img_sub", None) is None:
            self._img_sub = self.create_subscription(
                Image, "/camera/color/image_raw", self.on_image, qos_profile_sensor_data)

    def _detach_camera(self):
        """Drop the image subscription -> no DDS image copy, no JPEG encode."""
        sub = getattr(self, "_img_sub", None)
        self._img_sub = None
        if sub is not None:
            try:
                self.destroy_subscription(sub)
            except Exception:
                pass

    def set_camera_mode(self, mode):
        mode = str(mode or "").strip().lower()
        if mode not in CAMERA_MODES:
            raise ValueError("unknown camera mode: %r" % (mode,))
        with self.lock:
            prev = self._cam_mode
            self._cam_mode = mode
            if mode == "off":
                self._cam_jpeg = None
                self._cam_seq += 1        # wake any MJPEG stream handlers
            self._cam_cond.notify_all()
        if mode == "off":
            self._detach_camera()
        elif prev == "off":
            self._attach_camera()
        # wake the worker so the next frame uses the new profile immediately
        return self.snapshot()

    # ---- snapshot -------------------------------------------------------------
    def _age(self, at, now):
        return round((now - at) * 1000.0, 1) if at is not None else None

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            scan = dict(self.scan) if self.scan else {"available": False}
            if self.scan:
                scan["age_ms"] = self._age(self.scan_at, now)
                scan["rate_hz"] = self.scan_rate.rate_hz(now)
            odom = dict(self.odom) if self.odom else {"available": False}
            if self.odom:
                odom["age_ms"] = self._age(self.odom_at, now)
                odom["rate_hz"] = self.odom_rate.rate_hz(now)
            voltage = {"available": self.voltage is not None,
                       "value_v": round(self.voltage, 3) if self.voltage is not None else None,
                       "age_ms": self._age(self.voltage_at, now),
                       "rate_hz": self.voltage_rate.rate_hz(now)}
            camera = {}
            for key, c in self.camera.items():
                times = c["times"]
                rate = ((len(times) - 1) / (times[-1] - times[0])) if len(times) > 1 and times[-1] > times[0] else 0.0
                camera[key] = {"available": True, "width": c["width"], "height": c["height"],
                               "frame_id": c["frame_id"], "age_ms": self._age(c["at"], now),
                               "rate_hz": round(rate, 2)}
            cmd_vel = dict(self.cmd_vel)
            cam_stream = {"available": (self._cam_jpeg is not None and self._cam_mode != "off"), "error": self._cam_err}
            if cam_stream["available"] and self._cam_at is not None:
                times = list(self._cam_times)
                rate = ((len(times) - 1) / (times[-1] - times[0])) if len(times) > 1 and times[-1] > times[0] else 0.0
                cam_stream.update({"width": self._cam_size[0], "height": self._cam_size[1],
                                   "age_ms": round((now - self._cam_at) * 1000.0, 1),
                                   "rate_hz": round(rate, 2),
                                   "bytes": len(self._cam_jpeg)})
            cam_stream["mode"] = self._cam_mode
            if self._cam_lat_ms is not None:
                cam_stream["capture_to_encode_ms"] = self._cam_lat_ms
                cam_stream["queue_wait_ms"] = self._cam_qwait_ms
                cam_stream["encode_ms"] = getattr(self, "_cam_enc_ms", None)
                cam_stream["frame_seq"] = self._cam_seq
            cam_stream["modes"] = {k: {"label": v["label"], "width": v["width"],
                                       "height": v["height"], "quality": v["quality"]}
                                   for k, v in CAMERA_MODES.items()}
        out = {
            "v": 1,
            "ts_unix": time.time(),
            "node": "btf_sensor_bridge_readonly",
            "readonly": True,
            "pose_motion_publisher_count": 1,
            "scan": scan,
            "odom": odom,
            "voltage": voltage,
            "camera": camera,
            "camera_stream": cam_stream,
            "cmd_vel": cmd_vel,
            "warnings": [],
        }
        if not scan.get("available"):
            out["warnings"].append("no_scan_yet")
        elif scan.get("age_ms", 1e9) > 500:
            out["warnings"].append("scan_stale")
        if not odom.get("available"):
            out["warnings"].append("no_odom_yet")
        elif odom.get("age_ms", 1e9) > 500:
            out["warnings"].append("odom_stale")
        if not voltage.get("available"):
            out["warnings"].append("no_voltage_yet")
        if not cmd_vel.get("unique"):
            out["warnings"].append("cmd_vel_not_single_expected_publisher")
        return out


class SensorHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 64

    def handle_error(self, request, client_address):
        import sys as _sys
        exc = _sys.exc_info()[1]
        if isinstance(exc, (ConnectionResetError, BrokenPipeError, ConnectionAbortedError, TimeoutError, OSError)):
            return
        super().handle_error(request, client_address)


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def setup(self):
        super().setup()
        try:
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except Exception:
            pass

    def log_message(self, *_args):
        return

    def reply(self, data, status=200):
        body = json.dumps(data, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path == "/snapshot":
            self.reply(self.server.bridge.snapshot())
        elif path == "/camera.jpg":
            bridge = self.server.bridge
            with bridge.lock:
                body = bridge._cam_jpeg
                at = bridge._cam_at
            if not body:
                self.reply({"error": "camera_not_ready", "detail": bridge._cam_err}, 503)
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store, max-age=0")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("X-BTF-Camera-Age-Ms", str(round((time.monotonic() - at) * 1000.0)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif path == "/camera.mjpg":
            # Low-latency push stream: one long-lived multipart/x-mixed-replace
            # response; a frame is written the moment the encoder produces it
            # (no polling interval, no per-frame HTTP handshake).
            bridge = self.server.bridge
            with bridge.lock:
                have = bridge._cam_jpeg is not None
            if not have:
                self.reply({"error": "camera_not_ready", "detail": bridge._cam_err}, 503)
                return
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=btfframe")
            self.send_header("Cache-Control", "no-store, max-age=0")
            self.send_header("Pragma", "no-cache")
            self.send_header("Transfer-Encoding", "chunked")
            self.end_headers()
            last_seq = -1
            try:
                while True:
                    with bridge.lock:
                        if bridge._cam_seq == last_seq:
                            bridge._cam_cond.wait(timeout=1.0)
                        seq = bridge._cam_seq
                        body = bridge._cam_jpeg
                        cam_off = bridge._cam_mode == "off"
                    if cam_off:
                        # no-video mode: end the chunked stream cleanly so the
                        # browser <img> stops downloading (no retry loop).
                        try:
                            self.wfile.write(b"0\r\n\r\n")
                            self.wfile.flush()
                        except Exception:
                            pass
                        self.close_connection = True
                        return
                    if body is None:
                        time.sleep(0.05)
                        continue
                    if seq == last_seq:
                        continue
                    last_seq = seq
                    with bridge.lock:
                        cap = bridge._cam_cap_ts
                        enc_at = bridge._cam_at
                    head = ("--btfframe\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\nX-BTF-Capture-Mono: %.6f\r\nX-BTF-Encoded-Mono: %.6f\r\n\r\n" % (len(body), cap, enc_at)).encode()
                    frame = head + body + b"\r\n"
                    # HTTP/1.1 chunked frame: one write per frame
                    self.wfile.write(("%x\r\n" % len(frame)).encode() + frame + b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                return
        elif path == "/health":
            snap = self.server.bridge.snapshot()
            ok = snap["scan"].get("available") and snap["odom"].get("available") and snap["voltage"].get("available")
            self.reply({"ok": bool(ok), "node": snap["node"], "warnings": snap["warnings"]}, 200 if ok else 503)
        else:
            self.reply({"error": "not_found"}, 404)

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        if path == "/camera_mode":
            try:
                n = int(self.headers.get("Content-Length", "0") or "0")
                body = json.loads(self.rfile.read(min(n, 1024)).decode("utf-8", "replace")) if n else {}
                mode = body.get("mode")
                snap = self.server.bridge.set_camera_mode(mode)
                self.reply({"ok": True, "mode": snap.get("camera_stream", {}).get("mode")})
            except ValueError as exc:
                self.reply({"ok": False, "error": str(exc)}, 400)
            except Exception as exc:  # noqa: BLE001
                self.reply({"ok": False, "error": f"{type(exc).__name__}: {exc}"}, 500)
            return
        self.reply({"error": "read_only_bridge"}, 403)


def main():
    rclpy.init()
    bridge = SensorBridge()
    server = SensorHTTPServer(("127.0.0.1", SENSOR_PORT), Handler)
    server.bridge = bridge
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"BTF_SENSOR_READY http://127.0.0.1:{SENSOR_PORT}/snapshot", flush=True)

    def request_stop(*_args):
        try:
            server.shutdown()
        except Exception:
            pass
        try:
            rclpy.try_shutdown()
        except Exception:
            pass

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    try:
        rclpy.spin(bridge)
    finally:
        try:
            bridge.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        try:
            server.server_close()
        except Exception:
            pass


if __name__ == "__main__":
    main()
