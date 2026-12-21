"""ROS 2 actuator bridge with independent speed, battery, and watchdog protection."""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import secrets
import signal
import socket
import threading
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

from .battery_state import BatteryState
from .follow_settings import MAX_TELEOP_SPIN_RAD_S, SETTINGS, VERSION


LOW_FORWARD_MPS = 0.10
MAX_FORWARD_MPS = 0.25
FAST_MIN_VOLTAGE = 10.5
MAX_TURN_RAD_S = 0.25
COMMAND_TIMEOUT_S = 0.28
STOP_BURST_S = 1.5
BATTERY_SAMPLE_TIMEOUT_S = 5.0


def forward_limit_mps(battery, *, manual):
    if manual and not SETTINGS.teleop_low_voltage_protection:
        return SETTINGS.max_speed_mps if battery["voltage"] is not None else 0.
    ceiling = SETTINGS.max_speed_mps if manual else SETTINGS.forward_ceiling_mps
    return min(ceiling, battery["limit_mps"])


class Actuator(Node):
    def __init__(self):
        super().__init__("codex_follow_actuator")
        self.declare_parameter("battery_voltage_topic", "/PowerVoltage")
        self.declare_parameter("odometry_topic", "/odom")
        self.declare_parameter("command_topic", "/cmd_vel")
        self.declare_parameter("http_port", 18768)
        self.publisher = self.create_publisher(
            Twist, self.get_parameter("command_topic").value, 10)
        self.lock = threading.Lock()
        self.active = False
        self.forward = 0.0
        self.turn = 0.0
        self.last_command = 0.0
        self.zero_until = time.monotonic() + STOP_BURST_S
        self.battery_sample = None
        self.battery = BatteryState()
        self.odometry = None
        self.pose = None
        self.arm_id = None
        self.manual = False
        self.last_plan_at = 0.0
        self.sent = {"forward_mps": 0.0, "turn_rad_s": 0.0, "at": 0.0}
        self.stop_reason = "启动待机"
        self.create_subscription(
            Float32, self.get_parameter("battery_voltage_topic").value,
            self.on_battery_voltage, 1)
        self.create_subscription(
            Odometry, self.get_parameter("odometry_topic").value,
            self.on_odometry, 1)
        self.create_timer(0.05, self.tick)

    def on_battery_voltage(self, message):
        voltage = float(message.data)
        with self.lock:
            now = time.monotonic()
            self.battery_sample = (now, voltage) if math.isfinite(voltage) and 0 < voltage < 30 else None
            self.battery.observe(voltage, now)
            if not self.battery.latched or (self.manual and not SETTINGS.teleop_low_voltage_protection):
                return
            # Recovery must never make commands from before the stop valid again.
            if self.arm_id or self.active:
                self.arm_id = None
                self.manual = False
                self._zero(now)
                self.stop_reason = self.battery.status(now)["reason"]
            if (self.battery_sample and voltage >= SETTINGS.battery_slow_v
                    and self.odometry and 0 <= now - self.odometry[0] <= .25
                    and abs(self.odometry[1]) < .001 and abs(self.odometry[2]) < .001
                    and self.battery.status(now)["recoverable"]):
                # Clear only the voltage latch. Starting motion still needs a fresh /arm.
                self.battery.arm(now)
                self.stop_reason = "电压已恢复，等待新任务"

    def on_odometry(self, message):
        v = float(message.twist.twist.linear.x)
        w = float(message.twist.twist.angular.z)
        p, q = message.pose.pose.position, message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        pose = (p.x, p.y, yaw)
        if math.isfinite(v) and math.isfinite(w):
            with self.lock:
                self.odometry = (time.monotonic(), v, w)
                self.pose = pose if all(math.isfinite(value) for value in pose) else None

    def _publish(self, forward, turn, now):
        message = Twist()
        message.linear.x, message.angular.z = forward, turn
        self.publisher.publish(message)
        self.sent = {"forward_mps": forward, "turn_rad_s": turn, "at": now}

    def stop(self):
        with self.lock:
            self.arm_id = None
            self.manual = False
            self._zero(time.monotonic())

    def _zero(self, now):
        self.active = False
        self.forward = 0.0
        self.turn = 0.0
        self.zero_until = now + STOP_BURST_S
        self.stop_reason = "人工停止或控制器暂停"
        self._publish(0.0, 0.0, now)

    def arm(self, *, manual=False):
        with self.lock:
            if self.active:
                raise RuntimeError("请先停止当前跟随")
            now = time.monotonic()
            if not manual or SETTINGS.teleop_low_voltage_protection:
                self.battery.arm(now)
            battery = self.battery.status(now)
            if forward_limit_mps(battery, manual=manual) <= 0:
                raise RuntimeError(battery["reason"])
            self.arm_id = secrets.token_hex(16)
            self.manual = manual
            self.last_plan_at = 0.
            return self.arm_id

    def accept(self, payload):
        active = payload.get("active")
        if type(active) is not bool:
            raise ValueError("active must be a boolean")
        if not active:
            with self.lock:
                now = time.monotonic()
                at = payload.get("plan_at")
                if payload.get("arm_id") != self.arm_id or type(at) not in (int, float) or not math.isfinite(at):
                    at = now
                self.last_plan_at = max(self.last_plan_at, min(now, at))
                self._zero(now)
            return
        forward = payload.get("forward_mps")
        turn = payload.get("turn_rad_s")
        if (isinstance(forward, bool) or not isinstance(forward, (int, float))
                or not math.isfinite(forward) or abs(forward) > MAX_FORWARD_MPS
                or isinstance(turn, bool) or not isinstance(turn, (int, float))
                or not math.isfinite(turn) or abs(turn) > MAX_TELEOP_SPIN_RAD_S):
            raise ValueError("velocity is outside the allowed range")
        if self.publisher.get_subscription_count() < 1:
            raise RuntimeError("底盘 /cmd_vel 订阅端未就绪")
        with self.lock:
            now = time.monotonic()
            plan_at = payload.get("plan_at")
            if (not self.arm_id or payload.get("arm_id") != self.arm_id
                    or type(plan_at) not in (int, float) or not math.isfinite(plan_at)
                    or not self.last_plan_at < plan_at <= now or now - plan_at >= COMMAND_TIMEOUT_S):
                raise RuntimeError("运动指令已失效")
            turn_limit = MAX_TURN_RAD_S
            if self.manual:
                turn_limit = SETTINGS.teleop_max_turn_rad_s if forward else SETTINGS.teleop_max_spin_rad_s
            if (abs(turn) > turn_limit or (forward < 0 and not self.manual)
                    or (self.manual and abs(forward) > SETTINGS.max_speed_mps)):
                raise ValueError("速度超出当前模式的范围")
            battery = self.battery.status(now)
            limit = forward_limit_mps(battery, manual=self.manual)
            if limit <= 0:
                raise RuntimeError(battery["reason"])
            if self.odometry is None or now - self.odometry[0] > 1.:
                raise RuntimeError("等待新的底盘里程计")
            self.active = True
            self.forward = math.copysign(min(abs(forward), limit), forward)
            self.turn = float(turn)
            self.last_plan_at = self.last_command = plan_at

    def tick(self):
        now = time.monotonic()
        with self.lock:
            odom_fresh = self.odometry is not None and now - self.odometry[0] <= 1.
            battery = self.battery.status(now)
            limit = forward_limit_mps(battery, manual=self.manual)
            permitted = limit > 0 and odom_fresh
            if self.active and now - self.last_command <= COMMAND_TIMEOUT_S and permitted:
                self.forward = math.copysign(min(abs(self.forward), limit), self.forward)
                forward, turn = self.forward, self.turn
                # Apply the faster pivot rate only after the chassis has stopped translating.
                if self.manual and (abs(self.odometry[1]) > .01 or now - self.odometry[0] > .25):
                    turn = math.copysign(min(abs(turn), SETTINGS.teleop_max_turn_rad_s), turn)
            else:
                if self.active:
                    self.stop_reason = ("等待新的底盘里程计" if not odom_fresh else
                                        "指令看门狗超时" if permitted else battery["reason"])
                    self.active = False
                    self.forward = 0.0
                    self.turn = 0.0
                    self.zero_until = now + STOP_BURST_S
                if now > self.zero_until:
                    return
                forward = turn = 0.0
            self._publish(forward, turn, now)

    def health(self):
        now = time.monotonic()
        with self.lock:
            active = self.active
            age = now - self.last_command if active else None
            battery = self.battery_sample
            battery_status = self.battery.status(now)
            sent = dict(self.sent)
            odom = self.odometry
            pose = self.pose
            reason = self.stop_reason
        voltage = round(battery[1], 2) if battery and now - battery[0] <= BATTERY_SAMPLE_TIMEOUT_S else None
        subscribers = self.publisher.get_subscription_count()
        ready = subscribers > 0 and odom is not None and now - odom[0] <= 1.
        manual_forward = forward_limit_mps(battery_status, manual=True)
        limit_reason = ""
        if not ready:
            limit_reason = "等待底盘连接"
        elif manual_forward < SETTINGS.max_speed_mps:
            limit_reason = battery_status["reason"]
        manual_limits = {"linear_mps": manual_forward if ready else 0.,
                         "turn_rad_s": SETTINGS.teleop_max_turn_rad_s if ready and manual_forward > 0 else 0.,
                         "spin_rad_s": SETTINGS.teleop_max_spin_rad_s if ready and manual_forward > 0 else 0.,
                         "low_voltage_protection": SETTINGS.teleop_low_voltage_protection,
                         "reason": limit_reason}
        return {"ok": ready, "manual_limits": manual_limits,
                "subscribers": subscribers, "active": active, "command_age_s": age, "bridge_time": now,
                "battery_voltage": voltage, "max_forward_mps": MAX_FORWARD_MPS,
                "available_forward_mps": forward_limit_mps(battery_status, manual=False),
                "max_turn_rad_s": MAX_TURN_RAD_S, "battery": battery_status,
                "version": VERSION, "sent": sent, "stop_reason": reason,
                "odometry": ({"age_s": now - odom[0], "at": odom[0], "pose": pose,
                              "forward_mps": odom[1], "turn_rad_s": odom[2]} if odom else None)}


def handler(actuator):
    class Request(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def setup(self):
            super().setup()
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

        def reply(self, data, status=200):
            body = json.dumps(data, allow_nan=False).encode()
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path != "/health":
                self.reply({"error": "not found"}, 404)
                return
            status = actuator.health()
            self.reply(status, 200 if status["ok"] else 503)

        def do_POST(self):
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 <= length <= 2048:
                    raise ValueError("invalid request size")
                body = self.rfile.read(length)
                if body or self.path not in ("/stop", "/arm"):
                    payload = json.loads(body)
                else:
                    payload = {}
                if not isinstance(payload, dict):
                    raise ValueError("request must be an object")
                if self.path == "/command":
                    actuator.accept(payload)
                    response = {"ok": True}
                elif self.path == "/stop":
                    actuator.stop()
                    response = {"ok": True}
                elif self.path == "/arm":
                    mode = payload.get("mode", "normal")
                    if mode not in ("normal", "teleop"):
                        raise ValueError("未知的控制模式")
                    lease = actuator.arm(manual=True) if mode == "teleop" else actuator.arm()
                    response = {"ok": True, "arm_id": lease}
                else:
                    self.reply({"error": "not found"}, 404)
                    return
                self.reply(response)
            except (ValueError, TypeError, json.JSONDecodeError) as exc:
                self.reply({"error": str(exc)}, 400)
            except RuntimeError as exc:
                self.reply({"error": str(exc)}, 503)

        def log_message(self, *_args):
            pass

    return Request


def main(args=None):
    rclpy.init(args=args)
    actuator = Actuator()
    spin_thread = threading.Thread(target=rclpy.spin, args=(actuator,), daemon=True)
    spin_thread.start()
    port = actuator.get_parameter("http_port").value
    server = ThreadingHTTPServer(("127.0.0.1", port), handler(actuator))
    server.daemon_threads = True

    def request_shutdown(_signum, _frame):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, request_shutdown)
    signal.signal(signal.SIGINT, request_shutdown)
    actuator.get_logger().info("FOLLOW_ACTUATOR_READY")
    try:
        server.serve_forever()
    finally:
        server.server_close()
        actuator.stop()
        deadline = time.monotonic() + STOP_BURST_S
        while time.monotonic() < deadline:
            actuator.tick()
            time.sleep(0.05)
        rclpy.try_shutdown()
        spin_thread.join(timeout=1.0)
        actuator.destroy_node()


if __name__ == "__main__":
    main()
