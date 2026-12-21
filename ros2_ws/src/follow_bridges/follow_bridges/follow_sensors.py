"""Read-only ROS sensor bridge for the follow application."""
import base64
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import signal
import socket
import threading
import time
import types

import cv2
cv2.setNumThreads(1)
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from tf2_msgs.msg import TFMessage

from .follow_settings import VERSION
from .lidar_geometry import sector_clearances, summarize_points
from .lab_geometry import project_depth_cloud


SCAN_FRAME_WINDOW_S = 0.20
FRONT_HALF_WIDTH_M = 0.23
TRANSFORM_TOPIC = "/tf"


def rotation_matrix(rotation):
    qx, qy, qz, qw = rotation.x, rotation.y, rotation.z, rotation.w
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    if norm == 0:
        raise ValueError("TF 旋转四元数无效")
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


def stamp_ns(message):
    return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec


def aligned_pair(colors, depths, now):
    colors = [record for record in colors if now - record[0] <= 0.25]
    if not colors:
        raise ValueError("彩色相机数据超时")
    if not depths:
        raise ValueError("未收到深度画面")
    depths = [record for record in depths if now - record[0] <= 0.25]
    if not depths:
        raise ValueError("深度相机数据超时")
    geometry_matched = False
    for color_at, color in sorted(colors, key=lambda record: stamp_ns(record[1]), reverse=True):
        compatible = [(at, depth) for at, depth in depths
                      if depth.header.frame_id == color.header.frame_id
                      and (depth.width, depth.height) == (color.width, color.height)]
        if not compatible:
            continue
        geometry_matched = True
        color_stamp = stamp_ns(color)
        depth_at, depth = min(compatible, key=lambda record: abs(stamp_ns(record[1]) - color_stamp))
        gap_ns = abs(color_stamp - stamp_ns(depth))
        if gap_ns <= 60_000_000:
            return color_at, color, depth_at, depth, gap_ns / 1e9
    if not geometry_matched:
        raise ValueError("深度图未对齐彩色坐标")
    raise ValueError("彩色和深度帧时间未对齐")


def project_scan(scan, transform, info):
    ranges = np.asarray(scan.ranges)
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    beam_indices = np.flatnonzero(valid)
    angles = scan.angle_min + beam_indices * scan.angle_increment
    ranges = ranges[valid]
    points = np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles), np.zeros(len(ranges))))
    points = points @ rotation_matrix(transform.rotation).T
    points += (transform.translation.x, transform.translation.y, transform.translation.z)
    return summarize_points(points, beam_indices, info.k[0] / info.width, info.k[4] / info.height,
                            info.k[2] / info.width, info.k[5] / info.height)


def transform_from_matrix(rotation, translation):
    candidates = [
        np.array([rotation[2, 1] - rotation[1, 2],
                  rotation[0, 2] - rotation[2, 0],
                  rotation[1, 0] - rotation[0, 1],
                  rotation.trace() + 1.0]),
        np.array([rotation[0, 0] - rotation[1, 1] - rotation[2, 2] + 1.0,
                  rotation[1, 0] + rotation[0, 1],
                  rotation[2, 0] + rotation[0, 2],
                  rotation[2, 1] - rotation[1, 2]]),
        np.array([rotation[0, 1] + rotation[1, 0],
                  rotation[1, 1] - rotation[0, 0] - rotation[2, 2] + 1.0,
                  rotation[1, 2] + rotation[2, 1],
                  rotation[0, 2] - rotation[2, 0]]),
        np.array([rotation[0, 2] + rotation[2, 0],
                  rotation[1, 2] + rotation[2, 1],
                  rotation[2, 2] - rotation[0, 0] - rotation[1, 1] + 1.0,
                  rotation[1, 0] - rotation[0, 1]]),
    ]
    quaternion = max(candidates, key=lambda value: np.linalg.norm(value))
    quaternion_norm = np.linalg.norm(quaternion)
    if quaternion_norm == 0:
        raise ValueError("TF 旋转矩阵无效")
    quaternion = quaternion / quaternion_norm
    return types.SimpleNamespace(
        translation=types.SimpleNamespace(x=translation[0], y=translation[1], z=translation[2]),
        rotation=types.SimpleNamespace(x=quaternion[0], y=quaternion[1], z=quaternion[2], w=quaternion[3]),
    )


def inverse_transform(transform):
    rotation = rotation_matrix(transform.rotation).T
    translation = -rotation @ np.array([
        transform.translation.x, transform.translation.y, transform.translation.z])
    return transform_from_matrix(rotation, translation)


def compose_transforms(first, second):
    first_rotation = rotation_matrix(first.rotation)
    second_rotation = rotation_matrix(second.rotation)
    rotation = first_rotation @ second_rotation
    translation = first_rotation @ np.array([
        second.translation.x, second.translation.y, second.translation.z
    ]) + np.array([first.translation.x, first.translation.y, first.translation.z])
    return transform_from_matrix(rotation, translation)


class Sensors(Node):
    def __init__(self):
        super().__init__("codex_follow_sensor_reader")
        self.declare_parameter("color_image_topic", "/camera/color/image_raw")
        self.declare_parameter("depth_image_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/color/camera_info")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("http_port", 18767)
        self.lock = threading.Lock()
        self.color_ready = threading.Condition(self.lock)
        self.color_sequence = 0
        self.colors = deque(maxlen=6)
        self.depths = deque(maxlen=8)
        self.camera_info = None
        self.scan = None
        self.navigation = None
        self.transforms = {}
        self.transform_received = {}
        # Only the latest dynamic pose can match a live scan. Do not queue retransmissions
        # behind old /tf data. Static mounting transforms still need transient-local delivery.
        self.create_subscription(TFMessage, TRANSFORM_TOPIC, self.on_transform, qos_profile_sensor_data)
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(TFMessage, "/tf_static", self.on_transform_static, static_qos)
        for kind, topic, callback in (
            (Image, self.get_parameter("color_image_topic").value, self.on_color),
            (Image, self.get_parameter("depth_image_topic").value, self.on_depth),
            (CameraInfo, self.get_parameter("camera_info_topic").value, self.on_camera_info),
            (LaserScan, self.get_parameter("scan_topic").value, self.on_scan),
        ):
            self.create_subscription(kind, topic, callback, qos_profile_sensor_data)

    def on_color(self, message):
        with self.color_ready:
            if self.colors and stamp_ns(self.colors[-1][1]) == stamp_ns(message):
                return
            self.colors.append((time.monotonic(), message))
            self.color_sequence += 1
            self.color_ready.notify_all()

    def next_color_jpeg(self, previous):
        with self.color_ready:
            if not self.color_ready.wait_for(lambda: self.colors and self.color_sequence != previous, timeout=1):
                return None
            sequence = self.color_sequence
            received, color = self.colors[-1]
        if time.monotonic() - received > .25 or color.encoding != 'rgb8':
            return None
        rgb = np.ndarray((color.height, color.width, 3), dtype=np.uint8,
                         buffer=color.data, strides=(color.step, 3, 1))
        ok, jpeg = cv2.imencode('.jpg', cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 78])
        if not ok:
            raise ValueError('彩色画面压缩失败')
        return sequence, stamp_ns(color), jpeg.tobytes()

    def on_depth(self, message):
        with self.lock:
            if self.depths and stamp_ns(self.depths[-1][1]) == stamp_ns(message):
                return
            self.depths.append((time.monotonic(), message))

    def on_camera_info(self, message):
        with self.lock:
            self.camera_info = message

    def on_scan(self, scan):
        received = time.monotonic()
        ranges = np.asarray(scan.ranges)
        valid = ranges[np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)]
        full_scan = len(ranges) >= 100 and abs(scan.angle_increment) * len(ranges) >= 6.0
        closest = float(valid.min()) if full_scan and len(valid) >= 10 else None
        transform = self.transform_between("base_link", scan.header.frame_id) if full_scan else None
        navigation = sector_clearances(scan, transform) if transform is not None else None
        with self.lock:
            if self.scan and stamp_ns(self.scan[2]) == stamp_ns(scan):
                return
            self.scan = (received, closest, scan)
            self.navigation = navigation

    def on_transform(self, message):
        received = time.monotonic()
        with self.lock:
            for transform in message.transforms:
                key = (transform.header.frame_id, transform.child_frame_id)
                self.transforms[key] = (
                    transform.header.stamp.sec * 10**9 + transform.header.stamp.nanosec,
                    transform.transform)
                self.transform_received[key] = received

    def on_transform_static(self, message):
        with self.lock:
            for transform in message.transforms:
                key = (transform.header.frame_id, transform.child_frame_id)
                self.transforms[key] = (
                    None, transform.transform)
                self.transform_received[key] = None

    def transform_between(self, parent, child, max_age_s=None, sample_stamp_ns=None,
                          max_stamp_gap_s=0.2):
        if parent == child:
            return types.SimpleNamespace(
                translation=types.SimpleNamespace(x=0., y=0., z=0.),
                rotation=types.SimpleNamespace(x=0., y=0., z=0., w=1.),
            )
        with self.lock:
            edges = dict(self.transforms)
            received = dict(self.transform_received)
        if max_age_s is not None:
            now = time.monotonic()
            edges = {
                key: record for key, record in edges.items()
                if received.get(key) is None or now - received.get(key, now) <= max_age_s
            }
        if sample_stamp_ns is not None:
            max_gap_ns = max_stamp_gap_s * 1e9
            edges = {
                key: record for key, record in edges.items()
                if record[0] is None or abs(record[0] - sample_stamp_ns) <= max_gap_ns
            }
        if (parent, child) in edges:
            result = edges[(parent, child)][1]
            try:
                rotation_matrix(result.rotation)
            except ValueError:
                edges.pop((parent, child))
            else:
                return result
        if (child, parent) in edges:
            try:
                return inverse_transform(edges[(child, parent)][1])
            except ValueError:
                edges.pop((child, parent))
        queue = deque([(parent, None)])
        visited = {parent}
        while queue:
            frame, transform = queue.popleft()
            for (edge_parent, edge_child), record in edges.items():
                edge_transform = record[1]
                reverse = edge_child == frame
                next_frame = edge_parent if reverse else edge_child
                if not reverse and edge_parent != frame or next_frame in visited:
                    continue
                candidate = inverse_transform(edge_transform) if reverse else edge_transform
                try:
                    result = candidate if transform is None else compose_transforms(transform, candidate)
                except ValueError:
                    continue
                if result is None:
                    continue
                visited.add(next_frame)
                if next_frame == child:
                    return result
                queue.append((next_frame, result))
        return None

    def scan_mapping(self, message):
        """Match the base and scan plane to this scan. A missing TF only disables map overlays."""
        def lookup(child):
            return self.transform_between(
                "map", child, max_age_s=.45, sample_stamp_ns=stamp_ns(message),
                max_stamp_gap_s=.45,
            )

        try:
            base = lookup("base_footprint")
            laser = lookup(message.header.frame_id)
            if base is None or laser is None:
                return None
            forward = rotation_matrix(base.rotation)[:, 0]
            pose = [base.translation.x, base.translation.y, math.atan2(forward[1], forward[0])]
            # Keep both axes, since the laser can be mounted upside down.
            axes = rotation_matrix(laser.rotation)[:2, :2]
            origin = [laser.translation.x, laser.translation.y]
            if not np.isfinite(pose + origin).all() or abs(np.linalg.det(axes)) < .95:
                return None
            return {"pose": pose, "laser_xy": origin, "axes": axes.tolist()}
        except (TypeError, ValueError, ArithmeticError):
            return None

    def clearance(self):
        """The newest body-frame sectors without camera pairing, map TF or image encoding."""
        with self.lock:
            scan, sectors = self.scan, self.navigation
        if scan is None:
            return {"stamp": None, "scan_age": None, "sectors": None}
        stamp = stamp_ns(scan[2])
        source_age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        # Account for delivery backlog and for a frozen ROS clock independently.
        age = max(time.monotonic() - scan[0], source_age) if source_age >= 0 else None
        return {"stamp": stamp, "scan_age": age, "sectors": sectors}

    def scan_status(self):
        with self.lock:
            scan = self.scan
        if scan is None:
            return {"scan_age": None, "closest": None}
        at, closest, message = scan
        return {
            "mapping": self.scan_mapping(message),
            "scan_age": time.monotonic() - at,
            "closest": closest,
            "stamp": stamp_ns(message),
            "frame_id": message.header.frame_id,
            "angle_min": float(message.angle_min),
            "angle_increment": float(message.angle_increment),
            "range_min": float(message.range_min),
            "range_max": float(message.range_max),
            "ranges": [float(value) if math.isfinite(value) else None for value in message.ranges],
        }

    def mapping_cloud(self):
        with self.lock:
            colors, depths = list(self.colors), list(self.depths)
            info = self.camera_info
        now = time.monotonic()
        color_at, color, depth_at, depth, gap = aligned_pair(colors, depths, now)
        if (info is None or info.header.frame_id != color.header.frame_id
                or (info.width, info.height) != (color.width, color.height)
                or not all(math.isfinite(info.k[index]) for index in (0, 2, 4, 5))
                or info.k[0] <= 0 or info.k[4] <= 0):
            raise ValueError("缺少有效的彩色相机内参")
        if color.encoding != "rgb8" or depth.encoding != "16UC1":
            raise ValueError("RGB-D 图像格式不支持")
        camera_to_map = self.transform_between(
            "map", color.header.frame_id, max_age_s=0.5, sample_stamp_ns=stamp_ns(color),
        )
        if camera_to_map is None:
            raise ValueError("等待 SLAM 提供 map 到相机的 TF 位姿")

        rgb = np.ndarray((color.height, color.width, 3), dtype=np.uint8,
                         buffer=color.data, strides=(color.step, 3, 1))
        depth_mm = np.ndarray(
            (depth.height, depth.width),
            dtype=">u2" if depth.is_bigendian else "<u2",
            buffer=depth.data,
            strides=(depth.step, 2),
        )
        stride = max(4, math.ceil(math.sqrt(color.width * color.height / 1800)))
        points = project_depth_cloud(
            depth_mm, rgb, info.k[0], info.k[4], info.k[2], info.k[5],
            rotation_matrix(camera_to_map.rotation),
            np.array([camera_to_map.translation.x, camera_to_map.translation.y, camera_to_map.translation.z]),
            stride=stride,
        )
        if not len(points):
            raise ValueError("当前深度帧没有有效采样点")
        return {
            "stamp": stamp_ns(color),
            "frame_id": "map",
            "source_frame": color.header.frame_id,
            "point_count": len(points),
            "stride": stride,
            "depth_gap_ms": round(gap * 1000, 1),
            "age": time.monotonic() - min(color_at, depth_at),
            "points": [
                [round(float(point[0]), 3), round(float(point[1]), 3), round(float(point[2]), 3),
                 int(point[3]), int(point[4]), int(point[5])]
                for point in points
            ],
        }

    def projected_lidar(self, scan, color_at, info):
        if scan is None or scan[1] is None or abs(scan[0] - color_at) > SCAN_FRAME_WINDOW_S:
            return None
        at, _, message = scan
        transform = self.transform_between(info.header.frame_id, message.header.frame_id)
        if transform is None:
            return None
        if info.height <= 0 or not all(math.isfinite(info.k[i]) for i in (4, 5)) or info.k[4] <= 0:
            return None
        points, front_m, nearest_m, clusters = project_scan(message, transform, info)
        return {"age": time.monotonic() - at, "points": points, "front_m": front_m,
                "nearest_m": nearest_m, "clusters": clusters, "front_reference": "bumper",
                "sample_at": at, "version": VERSION}

    def health(self):
        now = time.monotonic()
        with self.lock:
            return {"version": VERSION,
                    "color_age_s": now - self.colors[-1][0] if self.colors else None,
                    "depth_age_s": now - self.depths[-1][0] if self.depths else None,
                    "scan_age_s": now - self.scan[0] if self.scan else None}

    def frame(self, *, requested_at=None, after_stamp=None, allow_color_only=False,
              preview_only=False, native_preview=False):
        with self.lock:
            colors, depths = list(self.colors), [] if preview_only else list(self.depths)
            info, scan = self.camera_info, self.scan
            navigation = self.navigation
        now = time.monotonic()
        if allow_color_only or preview_only:
            fresh_colors = [record for record in colors if now - record[0] <= 0.25]
            if not fresh_colors:
                raise ValueError("彩色相机数据超时")
            color_at, color = max(fresh_colors, key=lambda record: stamp_ns(record[1]))
            depth_at, depth, gap = color_at, None, None
            compatible = [(at, item) for at, item in depths if now - at <= .25
                          and item.header.frame_id == color.header.frame_id
                          and (item.width, item.height) == (color.width, color.height)
                          and abs(stamp_ns(item) - stamp_ns(color)) <= 60_000_000]
            if compatible:
                depth_at, depth = min(compatible, key=lambda record: abs(stamp_ns(record[1])-stamp_ns(color)))
                gap = abs(stamp_ns(depth) - stamp_ns(color)) / 1e9
        else:
            color_at, color, depth_at, depth, gap = aligned_pair(colors, depths, now)
        if (info is None or info.header.frame_id != color.header.frame_id
                or info.width != color.width or not math.isfinite(info.k[0]) or info.k[0] <= 0
                or not math.isfinite(info.k[2]) or not 0 < info.k[2] < color.width):
            raise ValueError("缺少有效的彩色相机标定")
        if color.encoding != "rgb8":
            raise ValueError("图像格式不支持")
        if depth is not None and depth.encoding != "16UC1":
            if not allow_color_only:
                raise ValueError("图像格式不支持")
            depth_at, depth, gap = color_at, None, None
        stamp = stamp_ns(color)
        if after_stamp == str(stamp):
            return None
        rgb = np.ndarray((color.height, color.width, 3), dtype=np.uint8,
                         buffer=color.data, strides=(color.step, 3, 1))
        # Fullscreen gets the actual color sensor pixels. Keep the calibrated 320x240
        # geometry and the original bitrate for all other consumers.
        native = preview_only and native_preview
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        preview = bgr if native else cv2.resize(bgr, (320, 240), interpolation=cv2.INTER_AREA)
        color_ok, jpeg = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 95 if native else 50])
        if not color_ok:
            raise ValueError("图像压缩失败")
        if preview_only:
            # Drive video never waits for depth compression or laser projection.
            reference = requested_at if requested_at is not None else time.monotonic()
            return {"stamp": stamp, "request_age": max(0., reference - color_at),
                    "color": base64.b64encode(jpeg).decode("ascii")}
        encoded_depth = None
        if depth is not None:
            depth_mm = np.ndarray((depth.height, depth.width),
                                  dtype=">u2" if depth.is_bigendian else "<u2",
                                  buffer=depth.data, strides=(depth.step, 2)).astype(np.uint16, copy=False)
            small_depth = cv2.resize(depth_mm, (160, 120), interpolation=cv2.INTER_NEAREST)
            depth_ok, png = cv2.imencode(".png", small_depth, [cv2.IMWRITE_PNG_COMPRESSION, 1])
            if not depth_ok and not allow_color_only:
                raise ValueError("图像压缩失败")
            if depth_ok:
                encoded_depth = base64.b64encode(png).decode("ascii")
        now = time.monotonic()
        received_at = color_at if allow_color_only else min(color_at, depth_at)
        return {"stamp": stamp, "sectors": navigation if scan and abs(scan[0] - color_at) <= SCAN_FRAME_WINDOW_S else None,
                "age": now - received_at,
                "request_age": max(0.0, (requested_at if requested_at is not None else now) - received_at),
                "gap_ms": round(gap * 1000, 1) if encoded_depth is not None else None,
                "fx": info.k[0] / color.width, "cx": info.k[2] / color.width,
                "scan_age": now - scan[0] if scan is not None else None,
                "closest": scan[1] if scan is not None else None,
                "lidar": self.projected_lidar(scan, color_at, info) if allow_color_only else None,
                "color": base64.b64encode(jpeg).decode("ascii"), "depth": encoded_depth}


def handler(sensors):
    class Request(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def setup(self):
            super().setup()
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

        def do_GET(self):
            requested_at = time.monotonic()
            if self.path == "/color.mjpg":
                self.color_stream()
                return
            if self.path not in ("/frame", "/teleop-frame", "/scan", "/clearance", "/mapping_cloud", "/health"):
                self.send_error(404)
                return
            try:
                if self.path in ("/frame", "/teleop-frame"):
                    data = sensors.frame(requested_at=requested_at,
                                         after_stamp=self.headers.get("X-After-Frame"),
                                         preview_only=self.path == "/teleop-frame",
                                         native_preview=self.headers.get("X-Preview-Detail") == "native",
                                         allow_color_only=self.headers.get("X-Allow-Color-Only") == "1")
                elif self.path == "/scan":
                    data = sensors.scan_status()
                elif self.path == "/clearance":
                    data = sensors.clearance()
                elif self.path == "/mapping_cloud":
                    data = sensors.mapping_cloud()
                else:
                    data = sensors.health()
                status = 200
            except (ValueError, cv2.error) as exc:
                data, status = {"error": str(exc)}, 503
                sensors.get_logger().warning(f"传感器 HTTP 请求失败: {exc}")
            if data is None:
                self.send_response(204)
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                return
            payload = json.dumps(data, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            try:
                self.wfile.write(payload)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def color_stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=color")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            previous = None
            try:
                while rclpy.ok():
                    frame = sensors.next_color_jpeg(previous)
                    if frame is None:
                        break
                    previous, stamp, jpeg = frame
                    header = (f"--color\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n"
                              f"X-Sequence: {previous}\r\nX-Stamp-Ns: {stamp}\r\n\r\n")
                    self.wfile.write(header.encode("ascii") + jpeg + b"\r\n")
            except (OSError, ValueError, cv2.error):
                return

        def log_message(self, *_args):
            pass

    return Request


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    sensors = Sensors()
    spin_thread = threading.Thread(target=rclpy.spin, args=(sensors,), daemon=True)
    spin_thread.start()
    port = sensors.get_parameter("http_port").value
    server = ThreadingHTTPServer(("127.0.0.1", port), handler(sensors))
    server.daemon_threads = True

    def request_shutdown(_signum, _frame):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, request_shutdown)
    signal.signal(signal.SIGINT, request_shutdown)
    sensors.get_logger().info("READ_ONLY_SENSOR_BRIDGE_READY")
    try:
        server.serve_forever()
    finally:
        server.server_close()
        rclpy.try_shutdown()
        spin_thread.join(timeout=1.0)
        sensors.destroy_node()


if __name__ == "__main__":
    main()
