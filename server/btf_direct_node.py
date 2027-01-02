#!/usr/bin/env python3
"""BTF direct /cmd_vel driver for the WASD turbo page (new platform only).

Runs inside the existing ROS 2 container.  It is started on demand by the new
hub (btf_hub.py -> MotionController.arm_direct) and publishes Twist on the
existing /cmd_vel topic, bypassing the old follow_actuator's 0.25 m/s software
ceiling.  Safety checks live in btf_motion.py on the host (LiDAR, voltage,
heartbeat, old-actuator idle).  The node itself only:

  * validates finite values and its configured ceiling;
  * keeps publishing at 20 Hz while a command is valid (TTL, default 0.30 s);
  * publishes zeros for a burst after stop / expiry so the STM32 stops.

HTTP on 127.0.0.1:18813:
  GET  /health            -> {ok, active, forward_mps, turn_rad_s, age_ms, publishers, subscribers, ...}
  POST /command           -> {forward_mps, turn_rad_s, ttl_s}
  POST /stop              -> immediate zero
"""
import json
import math
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

PORT = 18813
MAX_LINEAR = 1.60      # normal direct-drive ceiling (m/s)
MAX_ANGULAR = 6.00     # normal direct-drive ceiling (rad/s)
# "unlimited" mode: no software cap beyond what the serial protocol can carry
# (wheeltec_robot.cpp: transition = linear.x*1000 -> int16, so |v| <= 32.767).
PROTOCOL_MAX_LINEAR = 32.7
PROTOCOL_MAX_ANGULAR = 32.7
DEFAULT_TTL = 0.30
ZERO_BURST_S = 1.2


class DirectNode(Node):
    def __init__(self):
        super().__init__("btf_direct_drive")
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.lock = threading.RLock()
        self._forward = 0.0
        self._turn = 0.0
        self._active = False
        self._expiry = 0.0
        self._zero_until = 0.0
        self._updated = 0.0
        self._last_sent = {"forward_mps": 0.0, "turn_rad_s": 0.0, "at": 0.0}
        self.unlimited = False
        self.create_timer(0.05, self.tick)

    def set_unlimited(self, on):
        with self.lock:
            was = self.unlimited
            self.unlimited = bool(on)
            cur_f, cur_t, cur_active = self._forward, self._turn, self._active
        # turning the cap back on stops any in-flight command that now exceeds it
        if was and not self.unlimited and cur_active and (abs(cur_f) > MAX_LINEAR or abs(cur_t) > MAX_ANGULAR):
            self.stop()
        return self.health()

    def _publish(self, forward, turn):
        msg = Twist()
        msg.linear.x = float(forward)
        msg.angular.z = float(turn)
        self.publisher.publish(msg)
        now = time.monotonic()
        with self.lock:
            self._last_sent = {"forward_mps": round(float(forward), 3), "turn_rad_s": round(float(turn), 3), "at": now}

    def command(self, forward, turn, ttl=DEFAULT_TTL):
        try:
            f, t = float(forward), float(turn)
            ttl = float(ttl) if ttl is not None else DEFAULT_TTL
        except (TypeError, ValueError):
            raise ValueError("velocity must be numeric")
        if not (math.isfinite(f) and math.isfinite(t) and math.isfinite(ttl)):
            raise ValueError("velocity must be finite")
        with self.lock:
            unlimited = self.unlimited
        lin_max = PROTOCOL_MAX_LINEAR if unlimited else MAX_LINEAR
        ang_max = PROTOCOL_MAX_ANGULAR if unlimited else MAX_ANGULAR
        if abs(f) > lin_max + 1e-9:
            raise ValueError(f"|forward| > {lin_max} m/s direct ceiling")
        if abs(t) > ang_max + 1e-9:
            raise ValueError(f"|turn| > {ang_max} rad/s direct ceiling")
        ttl = max(0.08, min(0.60, ttl))
        now = time.monotonic()
        with self.lock:
            self._forward, self._turn = f, t
            self._expiry = now + ttl
            self._active = True
            self._updated = now
        self._publish(f, t)

    def stop(self):
        now = time.monotonic()
        with self.lock:
            self._forward = self._turn = 0.0
            self._active = False
            self._expiry = 0.0
            self._zero_until = now + ZERO_BURST_S
            self._updated = now
        self._publish(0.0, 0.0)

    def tick(self):
        now = time.monotonic()
        with self.lock:
            active = self._active
            if active and now < self._expiry:
                f, t = self._forward, self._turn
                expired = False
            else:
                f = t = 0.0
                expired = active
                if active:
                    self._active = False
                    self._forward = self._turn = 0.0
                    self._zero_until = now + ZERO_BURST_S
            zero_until = self._zero_until
        if active and not expired:
            self._publish(f, t)
        elif expired or now < zero_until:
            self._publish(0.0, 0.0)

    def health(self):
        now = time.monotonic()
        with self.lock:
            active = self._active and now < self._expiry
            age = (now - self._updated) * 1000.0 if self._updated else None
            sent = dict(self._last_sent)
            expires = max(0.0, self._expiry - now) if active else 0.0
            f, t = self._forward, self._turn
        try:
            pubs = self.count_publishers("/cmd_vel")
            subs = self.count_subscribers("/cmd_vel")
        except Exception:
            pubs = subs = None
        with self.lock:
            unlimited = self.unlimited
        return {"ok": True, "node": "btf_direct_drive", "active": bool(active),
                "unlimited": bool(unlimited),
                "forward_mps": round(f, 3), "turn_rad_s": round(t, 3),
                "age_ms": round(age, 1) if age is not None else None,
                "expires_in_s": round(expires, 3), "sent": sent,
                "publisher_count": pubs, "subscriber_count": subs,
                "max_linear": PROTOCOL_MAX_LINEAR if unlimited else MAX_LINEAR,
                "max_angular": PROTOCOL_MAX_ANGULAR if unlimited else MAX_ANGULAR,
                "normal_max_linear": MAX_LINEAR, "normal_max_angular": MAX_ANGULAR,
                "protocol_max_linear": PROTOCOL_MAX_LINEAR, "protocol_max_angular": PROTOCOL_MAX_ANGULAR,
                "ttl_default": DEFAULT_TTL, "now": now}


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *_args):
        return

    def _json(self, obj, status=200):
        body = json.dumps(obj, allow_nan=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _body(self):
        try:
            n = int(self.headers.get("Content-Length", "0") or "0")
        except ValueError:
            n = 0
        if n < 0 or n > 4096:
            return None
        raw = self.rfile.read(n) if n else b""
        try:
            return json.loads(raw.decode("utf-8", "replace")) if raw else {}
        except Exception:
            return None

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        node = self.server.node
        if path == "/health":
            self._json(node.health())
        elif path in ("/command", "/stop", "/unlimited"):
            self._json({"ok": False, "error": "use POST"}, 405)
        else:
            self._json({"error": "not_found"}, 404)

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        node = self.server.node
        body = self._body()
        if body is None or not isinstance(body, dict):
            self._json({"ok": False, "error": "bad_json"}, 400)
            return
        try:
            if path == "/command":
                node.command(body.get("forward_mps", 0.0), body.get("turn_rad_s", 0.0),
                             body.get("ttl_s", DEFAULT_TTL))
                self._json({"ok": True, "sent": node.health()})
            elif path == "/stop":
                node.stop()
                self._json({"ok": True, "sent": node.health()})
            elif path == "/unlimited":
                node.set_unlimited(bool(body.get("on", body.get("unlimited", False))))
                self._json({"ok": True, "sent": node.health()})
            else:
                self._json({"ok": False, "error": "not_found"}, 404)
        except ValueError as exc:
            self._json({"ok": False, "error": str(exc)}, 400)
        except Exception as exc:  # noqa: BLE001
            self._json({"ok": False, "error": f"internal: {type(exc).__name__}: {exc}"}, 500)


def main():
    rclpy.init()
    node = DirectNode()
    server = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    server.daemon_threads = True
    server.node = node
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"BTF_DIRECT_READY http://127.0.0.1:{PORT}/health", flush=True)

    def _stop(*_args):
        try:
            node.stop()
        except Exception:
            pass
        try:
            server.shutdown()
        except Exception:
            pass
        try:
            rclpy.try_shutdown()
        except Exception:
            pass

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    try:
        rclpy.spin(node)
    finally:
        try:
            node.stop()
        except Exception:
            pass
        try:
            node.destroy_node()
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
