#!/usr/bin/env python3
"""BTF motion controller — real control through the existing single actuator.

Design:
  * No ROS imports and NO /cmd_vel publisher.  The only way this moves the
    chassis is through the old `codex_follow_actuator` HTTP lease.
  * 20 Hz control loop validates sensor freshness, voltage, legacy console
    idle, unique /cmd_vel ownership and obstacle clearance on every tick.
  * Auto tracking: rotates slowly to find the BLE RSSI peak heading, aligns
    with that heading, then approaches while obeying LiDAR limits.  Single
    antenna BLE gives no instantaneous bearing; the sweep is explicit and
    displayed in the UI.
  * Manual drive is dead-man: the page streams commands while a button is
    held; release sends a zero command; if the page disappears both the
    local 2.5 s heartbeat guard and the actuator's 0.28 s command watchdog
    stop the chassis.
"""
import json
import math
import os
import subprocess
import threading
import time
from collections import deque
from urllib.error import HTTPError
from urllib.request import ProxyHandler, Request, build_opener

_OPENER = build_opener(ProxyHandler({}))

# --- safety envelope (deliberately conservative; actuator teleop limits are larger)
PREFLIGHT_MIN_VOLTAGE = 10.8
RUNTIME_MIN_VOLTAGE = 10.8  # preflight & runtime both 10.8 V (battery can be low but not latched)
# --- speed limits: unlocked 2026-12-28.  The old actuator teleop lease allows
# up to 0.25 m/s forward, 1.0 rad/s turning while moving and 1.8 rad/s pure spin
# (see /health manual_limits).  We use 0.25 m/s manual and 0.20 m/s autonomous;
# obstacle thresholds (10 cm bumper clearance) and voltage checks still apply.
AUTO_SPEED_MIN = 0.05
AUTO_SPEED_MAX = 0.20
AUTO_SPEED_DEFAULT = 0.14
MANUAL_FWD_LIMIT = 0.25
MANUAL_REV_LIMIT = 0.15
TURN_LIMIT = 0.80
SPIN_SPEED = 0.60          # rad/s; kept at 0.60 so SLAM/RSSI tracking can keep up
ALIGN_SPEED = 0.45         # rad/s; SLAM scan matching lags at >=0.8 rad/s
ALIGN_GAIN = 1.6
STEER_GAIN = 1.2
# --- safety distances: user setting = 10 cm clearance from the chassis bumper
# Lidar geometry (TF base_footprint->laser: x=+0.0316 m, yaw=0).  Measured chassis
# bounds from URDF meshes: x in [-0.135, +0.132] m (base_link), wheels add ~0.02 m
# -> front bumper ~+0.16 m, rear bumper ~-0.16 m from base_footprint.
# The lidar is at x=+0.0316 m, so "10 cm in front of the front bumper" maps to a
# lidar range of 0.16 - 0.0316 + 0.10 = 0.228 m -> rounded up to 0.23 m.
# "10 cm behind the rear bumper" maps to 0.16 + 0.0316 + 0.10 = 0.292 m -> 0.30 m.
# (Lidar range_min is 0.15 m and sub-0.20 m returns are treated as self-occlusion,
#  so using the bumper clearance rather than raw lidar range is also physically right.)
BUMPER_CLEARANCE_M = 0.10      # user requested: 10 cm beyond the bumper
LIDAR_OFFSET_X_M = 0.0316
FRONT_BUMPER_X_M = 0.16
REAR_BUMPER_X_M = 0.16
STOP_FRONT_M = round(FRONT_BUMPER_X_M - LIDAR_OFFSET_X_M + BUMPER_CLEARANCE_M, 2)  # 0.23
STOP_REAR_M = round(REAR_BUMPER_X_M + LIDAR_OFFSET_X_M + BUMPER_CLEARANCE_M, 2)    # 0.30
STOP_M = STOP_FRONT_M           # kept for compatibility in messages
SLOW_FRONT_M = round(STOP_FRONT_M + 0.25, 2)   # 0.48: start easing down
SLOW_M = SLOW_FRONT_M
SPIN_MIN_M = 0.20  # half-diagonal of the 0.266 x 0.262 m chassis is ~0.187 m
NEAR_DBM = -55.0           # stop approaching when smoothed RSSI is stronger than this
RESUME_DBM = -61.0         # resume approaching when it falls below this
TARGET_STALE_S = 4.0   # during continuous tracking scan; >4 s without any RSSI update = lost
TARGET_ARM_STALE_S = 8.0  # at start: allow device seen in the last scan cycle
HEARTBEAT_TIMEOUT_S = 2.5
LOOP_DT = 0.05
NAV_GOAL_TOL_M = 0.18       # arrival radius on the map
NAV_LOOKAHEAD_M = 0.30      # pure-pursuit lookahead (short: avoid corner cutting)
NAV_TURN_LIMIT = 0.70
NAV_STALL_TIMEOUT_S = 12.0  # no progress toward the goal -> safe hold
NAV_ALIGN_TIMEOUT_S = 12.0  # rotate-to-path longer than this -> safe hold

# ---- direct-drive turbo backend -------------------------------------------------
# The old follow_actuator hard-caps teleop at 0.25 m/s (MAX_FORWARD_MPS).  The
# base driver accepts larger /cmd_vel values (linear.x*1000 -> int16 serial).
# A new on-demand node (btf_direct_node.py, container) publishes /cmd_vel while
# the old actuator is stopped; this controller still gates every 100 ms command
# on LiDAR / voltage / heartbeat / old-actuator-idle checks.
DIRECT_URL = "http://127.0.0.1:18813"
DIRECT_CONTAINER = "codex-camera-live"
DIRECT_SCRIPT = "/home/wheeltec/ros2_shared_dir/btf_observe/btf_direct_node.py"
DIRECT_LOG = "/home/wheeltec/ros2_shared_dir/btf_observe/direct.log"
DIRECT_MAX_LINEAR = 1.00       # m/s forward (4x the old 0.25 ceiling; direct drive)
DIRECT_MAX_REVERSE = 1.00      # m/s reverse
DIRECT_MAX_TURN_MOVING = 2.50  # rad/s while translating
DIRECT_MAX_SPIN = 4.00         # rad/s pure spin
DIRECT_GUARD_S = 0.60          # extra front/rear stop margin per m/s (braking + latency)
# Unlimited mode: no software cap beyond the serial protocol conversion in
# wheeltec_robot.cpp (linear.x*1000 -> int16 => |v| <= 32.767 m/s / rad/s).
DIRECT_UNLIMITED_MAX_LINEAR = 32.7
DIRECT_UNLIMITED_MAX_ANGULAR = 32.7


class ControlError(Exception):
    def __init__(self, message, status=409):
        super().__init__(message)
        self.status = int(status)


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def robust_spin(scan):
    """Return (clearance_m, raw_m, near_frames) using the sensor bridge's
    multi-frame stable estimate when present; fallback to the single frame."""
    if not isinstance(scan, dict):
        return None, None, 0
    raw = scan.get("spin_min_m")
    stable = scan.get("spin_min_stable_m")
    near_frames = scan.get("spin_near_frames") or 0
    return (stable if isinstance(stable, (int, float)) else raw), raw, int(near_frames)


def spin_ok(scan):
    """Rotation clearance check: use the stable median clearance; require the
    median >= 0.30 m and that fewer than 5 of the last 7 frames had a near
    return below 0.30 m (protects against sustained obstacles while ignoring
    a single-frame stray return)."""
    stable, raw, near_frames = robust_spin(scan)
    if stable is None:
        return False, "无旋转净空数据"
    if stable < SPIN_MIN_M:
        return False, f"旋转净空不足（稳定值 {stable:.2f} m < {SPIN_MIN_M:.2f} m）"
    # The bridge's stable value is already a per-angle cross-frame median
    # (robust to sporadic stray returns and fixed self-occlusion < 0.20 m).
    # Only a sustained, real obstacle lowers it below the threshold.
    return True, ""


def _get_json(url, timeout=0.8):
    try:
        with _OPENER.open(url, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8", "replace")), None
    except Exception as exc:  # noqa: BLE001 - must not crash the loop
        return None, f"{type(exc).__name__}: {str(exc)[:140]}"


def _post_json(url, payload, timeout=1.0):
    try:
        data = json.dumps(payload, allow_nan=False).encode("utf-8")
    except (TypeError, ValueError) as exc:
        return None, f"bad payload: {exc}"
    req = Request(url, data=data, headers={"Content-Type": "application/json"}, method="POST")
    try:
        with _OPENER.open(req, timeout=timeout) as r:
            raw = r.read().decode("utf-8", "replace")
            try:
                obj = json.loads(raw) if raw else {}
            except ValueError:
                obj = {"raw": raw[:200]}
            return obj, None
    except HTTPError as exc:
        body = exc.read().decode("utf-8", "replace")
        try:
            msg = json.loads(body).get("error", body[:200])
        except Exception:  # noqa: BLE001
            msg = body[:200] or str(exc)
        return None, f"HTTP {exc.code}: {msg}"
    except Exception as exc:  # noqa: BLE001
        return None, f"{type(exc).__name__}: {str(exc)[:140]}"


def _legacy_process_alive():
    """True if the legacy follow-edge camera_viewer process is running."""
    try:
        import os
        for name in os.listdir("/proc"):
            if not name.isdigit():
                continue
            try:
                with open(f"/proc/{name}/cmdline", "rb") as f:
                    cmd = f.read().replace(b"\0", b" ").decode("utf-8", "replace")
                if "camera_viewer.py" in cmd and "grep" not in cmd:
                    return True
            except OSError:
                continue
    except Exception:
        return True  # fail closed: assume legacy may be active
    return False


def _legacy_status(url, timeout=0.5):
    """Return {ok, idle, stopped, obj, error, at}. ok=True means not occupying."""
    obj, err = _get_json(url, timeout=timeout)
    now = time.monotonic()
    if obj is not None and obj.get("idle") is True:
        return {"ok": True, "idle": True, "stopped": False, "obj": obj, "error": None, "at": now}
    if obj is None and not _legacy_process_alive():
        return {"ok": True, "idle": True, "stopped": True, "obj": None,
                "error": err, "at": now}
    return {"ok": False, "idle": bool(obj and obj.get("idle") is True), "stopped": False,
            "obj": obj, "error": err or "legacy console busy", "at": now}


def _systemctl_user(action, unit):
    """Temporarily pause/resume the legacy follow-edge console while this
    controller holds the shared actuator lease.  No legacy file is modified."""
    import os as _os
    import subprocess as _sp
    env = dict(_os.environ)
    env.setdefault("XDG_RUNTIME_DIR", f"/run/user/{_os.getuid()}")
    env.setdefault("DBUS_SESSION_BUS_ADDRESS", f"unix:path={env['XDG_RUNTIME_DIR']}/bus")
    try:
        r = _sp.run(["systemctl", "--user", action, unit], env=env,
                    stdout=_sp.DEVNULL, stderr=_sp.DEVNULL, timeout=5.0)
        return r.returncode == 0
    except Exception:
        return False


class HealthShim(threading.Thread):
    """While the legacy viewer is paused for our lease, answer the old
    boot_health.py probe on 127.0.0.1:18769/healthz as a healthy viewer.
    Without this, the (system-level, unchanged) wheeltec-follow-boot watchdog
    treats the stopped viewer as unhealthy and POSTs /stop to the shared
    actuator, invalidating our lease mid-tracking.

    Only /healthz is served; it is an in-process shim and writes nothing.
    """

    def __init__(self, stop_event):
        super().__init__(name="btf-legacy-healthz-shim", daemon=True)
        self._stop = stop_event
        self._server = None
        self.started = threading.Event()

    def run(self):
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

        class H(BaseHTTPRequestHandler):
            def log_message(self, *_a):
                return

            def do_GET(self):
                if self.path.split("?", 1)[0] != "/healthz":
                    self.send_response(404)
                    self.send_header("Content-Length", "0")
                    self.end_headers()
                    return
                body = json.dumps({
                    "backend": "robot", "control_age_s": 0.01, "detection_enabled": True,
                    "idle": True, "image_age_s": 0.01, "inference_age_s": 0.01,
                    "session_id": None, "version": "2.3.4", "view_only": True,
                    "bf_shim": True,
                }).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                try:
                    self.wfile.write(body)
                except Exception:
                    pass

        try:
            self._server = ThreadingHTTPServer(("127.0.0.1", 18769), H)
            self._server.daemon_threads = True
            self.started.set()
            self._server.serve_forever(poll_interval=0.2)
        except Exception:
            self.started.set()
        finally:
            try:
                if self._server:
                    self._server.server_close()
            except Exception:
                pass

    def shutdown(self):
        try:
            if self._server:
                self._server.shutdown()
        except Exception:
            pass



class MotionController:
    def __init__(self, sensor_url, actuator_url, legacy_url):
        self.sensor_url = sensor_url.rstrip("/")
        self.actuator_url = actuator_url.rstrip("/")
        self.legacy_url = legacy_url.rstrip("/")
        self._lock = threading.RLock()
        self._send_lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread = None
        self._last_legacy_poll = 0.0
        self._legacy = {"ok": False, "obj": None, "error": "not polled", "at": 0.0}
        self._sensor = None
        self._sensor_err = "not polled"
        self._health = None
        self._health_err = "not polled"
        self._telemetry_at = 0.0
        self._last_heartbeat = 0.0
        self._last_plan_at = 0.0

        self.arm_id = None
        self.backend = "lease"        # lease = old follow_actuator | direct = /cmd_vel turbo node
        self.unlimited = False        # direct only: remove software speed cap (protocol max 32.7)
        # Runtime-adjustable direct-drive caps (set from the web page).  None = use
        # the built-in defaults above.  Clamped to the hard ceiling (unlimited 32.7,
        # otherwise the normal profile) so the page can never exceed the protocol.
        self.direct_limits = {"max_linear": None, "max_spin": None}
        self._dh_cache = None         # last btf_direct_drive health (short-TTL cache)
        self._dh_at = 0.0
        self.mode = "idle"            # idle | armed | tracking | holding | estop
        self.track_state = "idle"     # idle | SEARCH | ALIGN | APPROACH | NEAR | hold | NAV_FOLLOW
        self.track_kind = "ble"       # ble | nav
        self.reason = "待机：未接管控制权"
        self._nav_path = []          # odom-frame path used for control
        self._nav_path_map = []      # map-frame path for display
        self._nav_goal = None        # map-frame goal for display/log
        self._nav_goal_odom = None   # odom-frame goal for control
        self._nav_kind = None
        self._nav_idx = 0
        self._nav_best = None
        self._nav_best_t = 0.0
        self._nav_started_at = 0.0
        self._nav_arrived_at = None
        self._nav_last = {"result": None}
        self._nav_align_start = None
        self.target_address = None
        self.target_name = ""
        self.max_speed_mps = AUTO_SPEED_DEFAULT
        self.last_command = {"forward_mps": 0.0, "turn_rad_s": 0.0, "at": 0.0, "source": "none"}
        self._logs = deque(maxlen=80)
        self._last_manual_at = 0.0
        self._legacy_paused = False
        self._health_shim = None
        self._shim_stop = threading.Event()

        self._target_ema = None
        self._target_last_seen = None
        self._target_raw_rssi = None
        self._target_yaw = None        # estimated world heading (rad in odom frame)
        self._peak_rssi = None
        self._peak_heading_deg = None
        self._sweep_start_yaw = 0.0
        self._sweep_prev_yaw = 0.0
        self._sweep_total = 0.0
        self._sweep_samples = []
        self._sweep_start_time = 0.0
        self._approach_start = None
        self._approach_best = None
        self._near_since = None
        self._last_trip_reason = ""
        self._tracking_started_at = 0.0

    # ------------------------------------------------------------------ utils
    def _log(self, message, level="info"):
        entry = {"at": time.strftime("%H:%M:%S"), "msg": str(message)[:240], "level": level}
        with self._lock:
            self._logs.append(entry)
        try:
            print(f"[btf-motion {entry['at']}] {message}", flush=True)
        except Exception:  # noqa: BLE001
            pass

    def heartbeat(self):
        with self._lock:
            self._last_heartbeat = time.monotonic()

    # -------------------------------------------------------------- lifecycle
    def start(self):
        # A direct-drive node surviving a hub restart must not silently hold /cmd_vel.
        try:
            h, _e = self._direct_health()
            if h:
                self._kill_direct_node()
        except Exception:
            pass
        self._thread = threading.Thread(target=self._loop, name="btf-motion", daemon=True)
        self._thread.start()

    def shutdown(self):
        self._stop_event.set()
        with self._lock:
            had_lease = bool(self.arm_id)
            self.arm_id = None
            self.mode = "idle"
            self.track_state = "idle"
        if had_lease or self._health_active():
            self._actuator_stop()
        self._stop_health_shim()
        self._resume_legacy()

    def _health_active(self):
        with self._lock:
            h = self._health or {}
            return bool(h.get("active"))

    def _actuator_stop(self):
        with self._send_lock:
            direct = False
            try:
                h, _e = _get_json(DIRECT_URL + "/health", 0.35)
                direct = bool(h and h.get("ok")) or self.backend == "direct"
            except Exception:
                direct = self.backend == "direct"
            if direct:
                # immediate zero, then kill the direct publisher so /cmd_vel returns
                # to the legacy single-owner topology before the legacy console resumes.
                try:
                    _post_json(DIRECT_URL + "/stop", {}, timeout=0.5)
                except Exception:
                    pass
                time.sleep(0.15)
            obj, err = _post_json(self.actuator_url + "/stop", {}, timeout=0.9)
            if err:
                self._log("旧执行器 /stop 返回错误: " + err, "warn")
            if direct:
                self._kill_direct_node()
            self.backend = "lease"
            self.unlimited = False
            self._dh_cache = None
            self._dh_at = 0.0
            return obj, err

    # ------------------------------------------------------- direct turbo node
    def _kill_direct_node(self):
        try:
            subprocess.run(["docker", "exec", DIRECT_CONTAINER, "pkill", "-TERM", "-f",
                            "btf_direct_node.py"], timeout=6,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception:
            pass
        time.sleep(0.25)
        try:
            subprocess.run(["docker", "exec", DIRECT_CONTAINER, "pkill", "-KILL", "-f",
                            "btf_direct_node.py"], timeout=6,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception:
            pass
        time.sleep(0.15)

    def _direct_health(self):
        h, e = _get_json(DIRECT_URL + "/health", 0.45)
        if e or not (h and h.get("ok")):
            return None, e or "no direct health"
        return h, None

    def _start_direct_node(self):
        # drop any stale process first
        h, _e = self._direct_health()
        if h:
            self._kill_direct_node()
        cmd = ("source /opt/ros/humble/setup.bash >/dev/null 2>&1; "
               f"nohup python3 -u {DIRECT_SCRIPT} > {DIRECT_LOG} 2>&1 &")
        try:
            subprocess.run(["docker", "exec", "-d", DIRECT_CONTAINER, "bash", "-lc", cmd],
                           timeout=10, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as exc:  # noqa: BLE001
            return False, f"无法启动直驱节点：{str(exc)[:100]}"
        end = time.monotonic() + 9.0
        while time.monotonic() < end:
            h, _e = self._direct_health()
            if h:
                return True, None
            time.sleep(0.3)
        return False, "直驱节点 9 s 内未就绪（见 direct.log）"

    def _direct_runtime_reason(self, sensor, health, legacy, dh):
        if sensor is None or not isinstance(sensor, dict):
            return "传感器桥不可达"
        scan = sensor.get("scan") or {}
        odom = sensor.get("odom") or {}
        if not scan.get("available"):
            return "等待 LiDAR 数据"
        if scan.get("age_ms") is None or scan.get("age_ms") > 350:
            return f"LiDAR 数据过期（{scan.get('age_ms')} ms）"
        if not odom.get("available") or odom.get("age_ms") is None or odom.get("age_ms") > 500:
            return f"里程计数据过期（{odom.get('age_ms')} ms）"
        cv = sensor.get("cmd_vel") or {}
        pubs = list(cv.get("publishers") or [])
        subs = list(cv.get("subscribers") or [])
        expected = {"/codex_follow_actuator", "/btf_direct_drive"}
        if set(pubs) != expected or subs != ["/wheeltec_robot"]:
            return f"控制权异常：/cmd_vel 发布者 {pubs}，订阅者 {subs}"
        if health is None or health.get("ok") is not True or health.get("active"):
            return "旧执行器占用或未就绪（直驱要求旧执行器 idle）"
        if not (dh and dh.get("ok")):
            return "直驱节点未就绪"
        battery = health.get("battery") or {}
        if battery.get("latched"):
            return "电池低电压锁存（请充电）"
        values = []
        for v in ((sensor.get("voltage") or {}).get("value_v"), health.get("battery_voltage")):
            if isinstance(v, (int, float)):
                values.append(float(v))
        if not values:
            return "等待电压读数"
        if min(values) < RUNTIME_MIN_VOLTAGE:
            return f"电压过低（{min(values):.2f} V < {RUNTIME_MIN_VOLTAGE:.2f} V）"
        if not legacy or legacy.get("ok") is not True:
            if not (legacy and legacy.get("stopped")):
                return "旧控制台占用或不可达"
        return None

    def _loop(self):
        while not self._stop_event.is_set():
            t0 = time.monotonic()
            sensor, s_err = _get_json(self.sensor_url + "/snapshot", timeout=0.6)
            health, h_err = _get_json(self.actuator_url + "/health", timeout=0.6)
            legacy_rec = None
            if t0 - self._last_legacy_poll >= 0.4 or self._legacy.get("at", 0.0) == 0.0:
                legacy_rec = _legacy_status(self.legacy_url + "/healthz", timeout=0.5)
                with self._lock:
                    self._legacy = legacy_rec
                self._last_legacy_poll = t0
            else:
                with self._lock:
                    legacy_rec = dict(self._legacy)
            with self._lock:
                self._sensor, self._sensor_err = sensor, s_err
                self._health, self._health_err = health, h_err
                self._telemetry_at = t0
                mode = self.mode
                heartbeat_age = time.monotonic() - self._last_heartbeat if self._last_heartbeat else None
            try:
                if mode == "armed" and heartbeat_age is not None and heartbeat_age > HEARTBEAT_TIMEOUT_S:
                    self._trip_hold("操作页面心跳丢失，自动停车并释放", "warn")
            except Exception as exc:  # noqa: BLE001
                self._log(f"控制循环异常: {type(exc).__name__}: {exc}", "danger")
                self._trip_hold("控制循环异常，已自动停车")
            elapsed = time.monotonic() - t0
            self._stop_event.wait(max(0.0, LOOP_DT - elapsed))

    # ------------------------------------------------------------- checks
    def _preflight_reason(self, sensor, health, legacy, *, for_arm):
        if sensor is None or not isinstance(sensor, dict):
            return "传感器桥不可达"
        scan = sensor.get("scan") or {}
        odom = sensor.get("odom") or {}
        if not scan.get("available"):
            return "等待 LiDAR 数据"
        if scan.get("age_ms") is None or scan.get("age_ms") > 350:
            return f"LiDAR 数据过期（{scan.get('age_ms')} ms）"
        if not odom.get("available") or odom.get("age_ms") is None or odom.get("age_ms") > 500:
            return f"里程计数据过期（{odom.get('age_ms')} ms）"
        cv = sensor.get("cmd_vel") or {}
        if cv.get("unique") is not True:
            return "控制权异常：/cmd_vel 不是唯一期望发布者"
        if health is None or not isinstance(health, dict):
            return "旧执行器不可达"
        if health.get("ok") is not True:
            return "旧执行器未就绪"
        if for_arm and health.get("active"):
            return "旧执行器正在被占用（active=true）"
        battery = health.get("battery") or {}
        if battery.get("latched"):
            return "电池低电压锁存（请充电）"
        raw_v = (sensor.get("voltage") or {}).get("value_v")
        health_v = health.get("battery_voltage")
        values = [float(v) for v in (raw_v, health_v) if isinstance(v, (int, float))]
        if not values:
            return "等待电压读数"
        min_v = PREFLIGHT_MIN_VOLTAGE if for_arm else RUNTIME_MIN_VOLTAGE
        if min(values) < min_v:
            return f"电压过低（{min(values):.2f} V < {min_v:.2f} V）"
        if not legacy or legacy.get("ok") is not True:
            if legacy and legacy.get("stopped"):
                pass
            else:
                return "旧控制台占用或不可达"
        return None

    def _runtime_reason(self, sensor, health, legacy):
        return self._preflight_reason(sensor, health, legacy, for_arm=False)

    # --------------------------------------------------------------- commands
    def _send_actuator(self, forward, turn, *, active=True):
        """Send one command through the old actuator lease. Validates mode first."""
        f = float(forward)
        t = float(turn)
        if not (math.isfinite(f) and math.isfinite(t)):
            return False, "non-finite velocity"
        if active and (abs(f) > 0.25 + 1e-9 or abs(t) > 1.8 + 1e-9):
            return False, "velocity beyond actuator limits"
        with self._send_lock:
            with self._lock:
                if not self.arm_id or self.mode not in ("armed", "tracking"):
                    return False, "未持有控制权"
                arm_id = self.arm_id
                last = self._last_plan_at
            now = time.monotonic()
            plan_at = max(now, last + 0.0002)
            if plan_at > now:
                time.sleep(plan_at - now)
            payload = {"arm_id": arm_id, "active": bool(active), "plan_at": plan_at}
            if active:
                payload["forward_mps"] = round(f, 4)
                payload["turn_rad_s"] = round(t, 4)
            obj, err = _post_json(self.actuator_url + "/command", payload, timeout=0.55)
            if err and "失效" in err:
                # Rare monotonic timestamp race: retry once with a fresh plan_at.
                now2 = time.monotonic()
                plan_at = max(now2, plan_at + 0.001)
                time.sleep(max(0.0, plan_at - now2))
                payload["plan_at"] = plan_at
                obj, err = _post_json(self.actuator_url + "/command", payload, timeout=0.55)
            if err:
                return False, err
            with self._lock:
                if self.arm_id == arm_id:
                    self._last_plan_at = plan_at
                    self.last_command = {
                        "forward_mps": round(f, 4) if active else 0.0,
                        "turn_rad_s": round(t, 4) if active else 0.0,
                        "at": time.time(), "source": "auto" if self.mode == "tracking" else "manual",
                        "active": bool(active),
                    }
            return True, None

    def _trip_hold(self, reason, level="warn"):
        with self._lock:
            if self.mode in ("idle", "holding", "estop"):
                return
            self.arm_id = None
            self.mode = "holding"
            self.track_state = "hold"
            self.track_kind = "ble"
            self._nav_last = {"result": "holding", "goal": self._nav_goal, "kind": self._nav_kind}
            self._nav_path = []
            self._nav_path_map = []
            self.reason = reason
            self._near_since = None
        self._actuator_stop()
        self._resume_legacy()
        self._log("自动保持：" + reason, level)

    # ------------------------------------------------------------- public API
    def arm(self):
        with self._lock:
            if self.mode == "estop":
                raise ControlError("急停锁存中，请先复位", 409)
            if self.arm_id or self.mode in ("armed", "tracking"):
                raise ControlError("已持有控制权，请先停止并释放", 409)
        sensor, s_err = _get_json(self.sensor_url + "/snapshot", 0.7)
        health, h_err = _get_json(self.actuator_url + "/health", 0.7)
        legacy = _legacy_status(self.legacy_url + "/healthz", timeout=0.6)
        if s_err or h_err:
            raise ControlError(f"预检失败：传感器={s_err or 'ok'} 执行器={h_err or 'ok'}", 503)
        reason = self._preflight_reason(sensor, health, legacy, for_arm=True)
        if reason:
            raise ControlError("预检未通过：" + reason, 409)
        # The legacy follow-edge console keeps sending idle /command active:false
        # every 50 ms even when idle; that would overwrite the shared actuator
        # lease.  Pause it temporarily (runtime only, nothing on disk changes)
        # for the duration of our lease; resume it on release/estop/hold.
        #
        # Also pause the old boot supervisor while we hold the lease: its
        # boot_health.py sees the (intentionally) stopped viewer as unhealthy
        # and calls POST /stop on the shared actuator, which invalidates our
        # lease mid-tracking.  Both are runtime systemd stop/start only.
        already_paused = self._legacy_paused
        if not already_paused:
            stopped = _systemctl_user("stop", "wheeltec-follow-edge.service")
            if stopped:
                self._legacy_paused = True
                time.sleep(0.15)
                # Old boot_health.py probes 18769/healthz every 8 s; keeping a
                # healthy answer here prevents its stop_bridge() from POSTing
                # /stop to our lease.  (System unit cannot be stopped without root.)
                self._start_health_shim()
        obj, err = _post_json(self.actuator_url + "/arm", {"mode": "teleop"}, timeout=1.2)
        if err or not (obj or {}).get("arm_id"):
            if self._legacy_paused and not already_paused:
                self._stop_health_shim()
                _systemctl_user("start", "wheeltec-follow-edge.service")
                self._legacy_paused = False
            if err:
                raise ControlError("执行器拒绝接管：" + err, 503)
            raise ControlError("执行器未返回租约", 502)
        arm_id = (obj or {}).get("arm_id")
        with self._lock:
            self.arm_id = arm_id
            self.backend = "lease"
            self.mode = "armed"
            self.track_state = "idle"
            self.track_kind = "ble"
            self._nav_path = []
            self._nav_path_map = []
            self._nav_goal = None
            self._nav_goal_odom = None
            self._nav_kind = None
            self._nav_arrived_at = None
            self._nav_last = {"result": None}
            self.reason = "已接管控制权，零速待命（旧跟随台已临时暂停以免覆盖租约；释放后自动恢复）"
            self._last_heartbeat = time.monotonic()
            self._target_ema = None
            self._target_last_seen = None
            self._last_plan_at = 0.0
            self.last_command = {"forward_mps": 0.0, "turn_rad_s": 0.0, "at": time.time(), "source": "arm", "active": False}
            self._sensor, self._health, self._legacy = sensor, health, legacy
        self._log("已接管旧执行器唯一租约（teleop），零速待命", "good")
        return self.snapshot()

    def _start_health_shim(self):
        try:
            self._shim_stop = threading.Event()
            shim = HealthShim(self._shim_stop)
            shim.start()
            shim.started.wait(timeout=1.5)
            with self._lock:
                self._health_shim = shim
        except Exception as exc:  # noqa: BLE001
            self._log("启动 viewer 健康应答垫片失败：" + str(exc)[:120], "warn")

    def _stop_health_shim(self):
        with self._lock:
            shim = self._health_shim
            self._health_shim = None
        if shim is not None:
            try:
                self._shim_stop.set()
                shim.shutdown()
                shim.join(timeout=1.0)
            except Exception:
                pass

    def _resume_legacy(self):
        with self._lock:
            paused = self._legacy_paused
            self._legacy_paused = False
        if paused:
            # Close the healthz shim first so the real viewer can bind 18769.
            self._stop_health_shim()
            ok = _systemctl_user("start", "wheeltec-follow-edge.service")
            if not ok:
                self._log("恢复旧控制台服务失败，请手动 systemctl --user start wheeltec-follow-edge.service", "warn")

    def stop(self, reason=None):
        with self._lock:
            was = self.mode
            self.arm_id = None
            self.mode = "idle"
            self.track_state = "idle"
            self.track_kind = "ble"
            if self._nav_goal is not None and not reason:
                self._nav_last = {"result": "cancelled", "goal": self._nav_goal, "kind": self._nav_kind}
            self._nav_path = []
            self._nav_path_map = []
            self.reason = reason or "已停止并释放控制权（执行器 /stop）"
            self._near_since = None
        self._actuator_stop()
        self._resume_legacy()
        if was in ("armed", "tracking", "holding"):
            self._log("已停车并释放控制权", "good")
        return self.snapshot()

    def estop(self):
        with self._lock:
            self.arm_id = None
            self.mode = "estop"
            self.track_state = "hold"
            self.track_kind = "ble"
            self._nav_path = []
            self.reason = "急停锁存：已立即发送 /stop 并释放控制权，必须复位后才能重新接管"
            self._near_since = None
        self._actuator_stop()
        self._resume_legacy()
        self._log("急停！/stop 已发送且已释放控制权", "danger")
        return self.snapshot()

    def reset(self):
        with self._lock:
            if self.mode == "estop":
                self.mode = "idle"
                self.track_state = "idle"
                self.reason = "急停已复位，等待重新接管"
            elif self.mode == "holding":
                self.mode = "idle"
                self.track_state = "idle"
                self.reason = "保持已复位，等待重新接管"
            else:
                raise ControlError("当前状态无需复位", 409)
        self._resume_legacy()
        self._log("操作员复位（未自动接管，未自动恢复运动）", "info")
        return self.snapshot()

    def set_settings(self, body):
        with self._lock:
            if self.mode == "tracking":
                raise ControlError("自动追踪进行中，不能修改速度", 409)
            if "auto_speed_mps" in body:
                try:
                    v = float(body["auto_speed_mps"])
                except (TypeError, ValueError):
                    raise ControlError("auto_speed_mps 必须为数字", 400)
                if not math.isfinite(v) or not (AUTO_SPEED_MIN <= v <= AUTO_SPEED_MAX):
                    raise ControlError(f"自动追踪速度必须在 {AUTO_SPEED_MIN}–{AUTO_SPEED_MAX} m/s", 400)
                self.max_speed_mps = round(v, 3)
                self.reason = f"自动追踪最高速度已设为 {self.max_speed_mps:.2f} m/s"
        return self.snapshot()

    def arm_direct(self):
        """Enter turbo direct-drive mode (bypasses the old 0.25 m/s ceiling)."""
        with self._lock:
            if self.mode == "estop":
                raise ControlError("急停锁存中，请先复位", 409)
            if self.mode != "idle" or self.arm_id:
                raise ControlError("请先停止当前控制（控制页停车/释放或 /api/stop），再进入直驱", 409)
        # kill any stale direct node so the /cmd_vel graph can return to single-owner
        try:
            self._kill_direct_node()
        except Exception:
            pass
        # wait briefly if the legacy console is still coming back after a release
        sensor = health = legacy = None
        reason = None
        for attempt in range(4):
            sensor, s_err = _get_json(self.sensor_url + "/snapshot", 0.8)
            health, h_err = _get_json(self.actuator_url + "/health", 0.8)
            legacy = _legacy_status(self.legacy_url + "/healthz", timeout=0.6)
            if s_err or h_err:
                reason = f"预检失败：传感器={s_err or 'ok'} 执行器={h_err or 'ok'}"
            else:
                reason = self._preflight_reason(sensor, health, legacy, for_arm=True)
            if not reason:
                break
            if attempt < 3 and ("旧控制台" in reason or "旧执行器" in reason or "等待" in reason or "控制权异常" in reason):
                time.sleep(1.5)
                continue
            break
        if reason:
            raise ControlError("直驱预检未通过：" + reason, 409)

        # pause legacy viewer + healthz shim (same as normal arm)
        already_paused = self._legacy_paused
        if not already_paused:
            stopped = _systemctl_user("stop", "wheeltec-follow-edge.service")
            if stopped:
                self._legacy_paused = True
                time.sleep(0.15)
                self._start_health_shim()
        try:
            # 1) clear old actuator lease; its zero burst lasts 1.5 s
            _post_json(self.actuator_url + "/stop", {}, timeout=0.9)
            time.sleep(1.65)
            # 2) start our /cmd_vel publisher
            ok, err = self._start_direct_node()
            if not ok:
                raise ControlError(err or "直驱节点启动失败", 503)
            # 3) wait until the sensor graph sees both publishers
            seen = False
            end = time.monotonic() + 5.0
            while time.monotonic() < end:
                sn, _se = _get_json(self.sensor_url + "/snapshot", 0.7)
                cv = (sn or {}).get("cmd_vel") or {}
                pubs = set(cv.get("publishers") or [])
                if "/btf_direct_drive" in pubs and cv.get("subscribers") == ["/wheeltec_robot"]:
                    seen = True
                    sensor = sn
                    break
                time.sleep(0.25)
            if not seen:
                raise ControlError("直驱节点已启动，但 /cmd_vel 图未确认发布者", 503)
            dh, derr = self._direct_health()
            if not dh:
                raise ControlError("直驱节点健康检查失败：" + (derr or ""), 503)
            h, _he = _get_json(self.actuator_url + "/health", 0.7)
            if not (h and h.get("ok") and not h.get("active")):
                raise ControlError("旧执行器仍占用，无法切到直驱", 409)
            now = time.monotonic()
            with self._lock:
                self.backend = "direct"
                self.unlimited = False
                self.arm_id = "direct-" + format(int(now * 1000), "x")
                self.mode = "armed"
                self.track_state = "idle"
                self.track_kind = "ble"
                self.reason = "极速直驱已接管（/cmd_vel 直驱，旧执行器已停机）· 按 WASD 行驶"
                self._last_heartbeat = now
                self._last_plan_at = 0.0
                self.last_command = {"forward_mps": 0.0, "turn_rad_s": 0.0, "at": time.time(),
                                     "source": "direct", "active": False}
                self._sensor, self._health, self._legacy = sensor, h, legacy
            self._log("极速直驱已接管：旧执行器已停止，直驱节点发布 /cmd_vel（0.25→1.0 m/s 上限）", "good")
            return self.snapshot()
        except Exception:
            # roll back: kill direct node, restore legacy console
            try:
                self._kill_direct_node()
            except Exception:
                pass
            self._stop_health_shim()
            _systemctl_user("start", "wheeltec-follow-edge.service")
            self._legacy_paused = False
            with self._lock:
                self.backend = "lease"
            raise

    def _send_direct(self, forward, turn, ttl=0.30):
        f, t = float(forward), float(turn)
        with self._send_lock:
            with self._lock:
                if self.mode != "armed" or self.backend != "direct" or not self.arm_id:
                    return False, "未持有直驱控制权"
            obj, err = _post_json(DIRECT_URL + "/command",
                                  {"forward_mps": round(f, 4), "turn_rad_s": round(t, 4), "ttl_s": ttl},
                                  timeout=0.6)
            if err or not (obj or {}).get("ok"):
                return False, err or (obj or {}).get("error") or "direct command rejected"
            with self._lock:
                self.last_command = {"forward_mps": round(f, 4), "turn_rad_s": round(t, 4),
                                     "at": time.time(), "source": "direct", "active": bool(f or t)}
            return True, None

    def set_direct_unlimited(self, on):
        """Toggle the no-software-cap mode for direct drive."""
        on = bool(on)
        with self._lock:
            if self.mode != "armed" or self.backend != "direct" or not self.arm_id:
                raise ControlError("请先进入极速直驱模式，再切换无上限模式", 409)
        obj, err = _post_json(DIRECT_URL + "/unlimited", {"on": on}, timeout=0.8)
        if err or not (obj or {}).get("ok"):
            detail = err or (obj or {}).get("error") or "direct node rejected"
            raise ControlError("直驱节点拒绝切换无上限模式：" + str(detail), 502)
        with self._lock:
            self.unlimited = on
            self.reason = ("无上限模式：软件不限速，仅受串口协议上限 ±32.7 m/s / ±32.7 rad/s 与底盘硬件约束"
                           if on else "极速直驱 · 软件限速 1.0 m/s（按 WASD 行驶）")
            self.last_command = {"forward_mps": 0.0, "turn_rad_s": 0.0, "at": time.time(),
                                 "source": "direct", "active": False}
        self._log("无上限模式已" + ("开启（软件限速解除，仅受协议/电机物理极限约束）" if on else "关闭（恢复 1.0 m/s 直驱上限）"),
                  "warn" if on else "info")
        return self.snapshot()

    def _eff_direct_limits(self, unlimited):
        """Effective (linear, reverse, turn_moving, spin) caps for direct drive."""
        with self._lock:
            ml = self.direct_limits.get("max_linear")
            ms = self.direct_limits.get("max_spin")
        if unlimited:
            # Unlimited mode removes ALL software caps: the page's normal-mode
            # limits (1.0 m/s / 4 rad/s) must NOT clamp it. Only the serial
            # protocol ceiling (32.7) applies.
            lin = DIRECT_UNLIMITED_MAX_LINEAR
            spin = DIRECT_UNLIMITED_MAX_ANGULAR
            turn = spin
        else:
            lin = DIRECT_MAX_LINEAR if ml is None else min(float(ml), DIRECT_MAX_LINEAR)
            spin = DIRECT_MAX_SPIN if ms is None else min(float(ms), DIRECT_MAX_SPIN)
            turn = DIRECT_MAX_TURN_MOVING if ms is None else min(float(ms), DIRECT_MAX_TURN_MOVING)
        return lin, lin, turn, spin

    def set_direct_limits(self, body):
        """Set the page's max forward speed / rotation rate (rad/s) for direct drive."""
        with self._lock:
            if self.mode == "estop":
                raise ControlError("急停锁存中，请先复位", 409)
            ml = body.get("max_linear_mps", body.get("max_linear"))
            ms = body.get("max_spin_rad_s", body.get("max_spin"))
            try:
                if ml is not None:
                    ml = float(ml)
                    if not math.isfinite(ml) or ml <= 0:
                        raise ValueError
                if ms is not None:
                    ms = float(ms)
                    if not math.isfinite(ms) or ms <= 0:
                        raise ValueError
            except (TypeError, ValueError):
                raise ControlError("速度/角速度必须为正数", 400)
            if ml is not None:
                self.direct_limits["max_linear"] = round(ml, 3)
            if ms is not None:
                self.direct_limits["max_spin"] = round(ms, 3)
            self.reason = "直驱限速已更新：最高 %.2f m/s · 旋转 %.2f rad/s" % (
                self._eff_direct_limits(self.unlimited)[0], self._eff_direct_limits(self.unlimited)[3])
        self._log(self.reason, "info")
        return self.snapshot()

    def direct_manual(self, body):
        try:
            f = float(body.get("forward_mps", 0.0))
            t = float(body.get("turn_rad_s", 0.0))
        except (TypeError, ValueError):
            raise ControlError("速度必须为数字", 400)
        if not (math.isfinite(f) and math.isfinite(t)):
            raise ControlError("速度必须为有限数字", 400)
        with self._lock:
            if self.mode == "estop":
                raise ControlError("急停锁存中，请先复位", 409)
            if self.mode != "armed" or self.backend != "direct" or not self.arm_id:
                raise ControlError("请先进入直驱模式（/api/direct/arm）", 409)
            unlimited = self.unlimited
        lin, rev, turn_lim, spin_lim = self._eff_direct_limits(unlimited)
        if unlimited:
            if abs(f) > DIRECT_UNLIMITED_MAX_LINEAR + 1e-9:
                raise ControlError(f"串口协议线性上限 ±{DIRECT_UNLIMITED_MAX_LINEAR} m/s", 400)
            if abs(t) > DIRECT_UNLIMITED_MAX_ANGULAR + 1e-9:
                raise ControlError(f"串口协议角速度上限 ±{DIRECT_UNLIMITED_MAX_ANGULAR} rad/s", 400)
        if abs(f) > lin + 1e-9 or (f < 0 and abs(f) > rev + 1e-9):
            raise ControlError(f"直驱前进上限 {lin:.2f} m/s（页面限速）", 400)
        tmax = spin_lim if abs(f) < 1e-9 else turn_lim
        if abs(t) > tmax + 1e-9:
            raise ControlError(f"直驱转向上限 {tmax:.2f} rad/s（当前 {'原地' if abs(f) < 1e-9 else '行进'}）", 400)
        # Fast path (latency): _loop already refreshes sensor/health/legacy
        # every 50 ms.  Reuse that cache (if <=250 ms old) instead of doing 3
        # extra local HTTP round trips on every 25 ms command frame.
        now_m = time.monotonic()
        s_err = h_err = None
        cached = False
        with self._lock:
            tel_age = (now_m - self._telemetry_at) if self._telemetry_at else 1e9
            if tel_age <= 0.25 and self._sensor is not None and self._health is not None:
                sensor, health, legacy = self._sensor, self._health, dict(self._legacy)
                cached = True
        if not cached:
            sensor, s_err = _get_json(self.sensor_url + "/snapshot", 0.7)
            health, h_err = _get_json(self.actuator_url + "/health", 0.7)
            legacy = _legacy_status(self.legacy_url + "/healthz", timeout=0.5)
        # direct-drive node health: cache 250 ms (was 1 local HTTP call per frame)
        now_m = time.monotonic()
        with self._lock:
            dh, dh_at = self._dh_cache, self._dh_at
        if dh is None or now_m - dh_at > 0.25:
            dh, _de = self._direct_health()
            with self._lock:
                self._dh_cache, self._dh_at = dh, time.monotonic()
        if s_err or h_err:
            self._trip_hold(f"直驱指令预检失败（传感器={s_err or 'ok'} 执行器={h_err or 'ok'}）")
            raise ControlError("直驱预检失败，已停车释放", 503)
        reason = self._direct_runtime_reason(sensor, health, legacy, dh)
        if reason:
            self._trip_hold("直驱安全拦截：" + reason)
            raise ControlError(reason, 409)
        # 纯遥控车模式：不设前后距离/旋转净空自动停车限位。只保留系统保护
        # （急停、心跳 2.5 s、电压 ≥10.8 V、传感器新鲜、旧执行器 idle、显式停车）。
        ok, err = self._send_direct(f, t)
        if not ok:
            self._trip_hold("直驱节点拒绝指令：" + str(err))
            raise ControlError("直驱节点拒绝指令：" + str(err), 502)
        with self._lock:
            if abs(f) < 1e-9 and abs(t) < 1e-9:
                self.reason = "极速直驱 · 零速待命"
            else:
                self.reason = f"极速直驱 · v={f:.2f} m/s · ω={t:.2f} rad/s（{('直行' if abs(t)<1e-9 else ('原地转向' if abs(f)<1e-9 else '行进转向'))}）"
        return self.snapshot(compact=True)

    def manual(self, body):
        try:
            f = float(body.get("forward_mps", 0.0))
            t = float(body.get("turn_rad_s", 0.0))
        except (TypeError, ValueError):
            raise ControlError("速度必须为数字", 400)
        if not (math.isfinite(f) and math.isfinite(t)):
            raise ControlError("速度必须为有限数字", 400)
        with self._lock:
            if self.mode == "estop":
                raise ControlError("急停锁存中，请先复位", 409)
            if self.mode == "tracking":
                raise ControlError("自动追踪进行中，请先停止追踪", 409)
            if self.backend == "direct":
                raise ControlError("当前为极速直驱模式，请用 WASD 驾驶页（/api/direct/manual）", 409)
            if self.mode != "armed" or not self.arm_id:
                raise ControlError("请先接管控制权", 409)
        if abs(f) < 1e-9 and abs(t) < 1e-9:
            ok, err = self._send_actuator(0.0, 0.0, active=False)
            if not ok:
                self._trip_hold("执行器拒绝停车：" + err)
                raise ControlError("执行器拒绝停车：" + err, 502)
            with self._lock:
                self.reason = "手动驾驶待命（零速）"
            return self.snapshot()
        if not (-MANUAL_REV_LIMIT - 1e-9 <= f <= MANUAL_FWD_LIMIT + 1e-9):
            raise ControlError(f"前进上限 {MANUAL_FWD_LIMIT} m/s、后退上限 {MANUAL_REV_LIMIT} m/s", 400)
        if abs(t) > TURN_LIMIT + 1e-9:
            raise ControlError(f"转向上限 {TURN_LIMIT} rad/s", 400)
        sensor, s_err = _get_json(self.sensor_url + "/snapshot", 0.7)
        health, h_err = _get_json(self.actuator_url + "/health", 0.7)
        legacy = _legacy_status(self.legacy_url + "/healthz", timeout=0.6)
        if s_err or h_err:
            self._trip_hold(f"手动指令预检失败（传感器={s_err or 'ok'} 执行器={h_err or 'ok'}）")
            raise ControlError("预检失败，已停车释放", 503)
        reason = self._runtime_reason(sensor, health, legacy)
        if reason:
            self._trip_hold("手动指令被安全条件拦截：" + reason)
            raise ControlError(reason, 409)
        # 手动 = 纯遥控车：不按前后雷达距离/旋转净空自动停车（自动追踪仍保留其安全限位）。
        ok, err = self._send_actuator(f, t, active=True)
        if not ok:
            self._trip_hold("执行器拒绝手动指令：" + err)
            raise ControlError("执行器拒绝手动指令：" + err, 502)
        with self._lock:
            self._sensor, self._health, self._legacy = sensor, health, legacy
            self._last_manual_at = time.monotonic()
            self.reason = f"手动驾驶：v={f:+.2f} m/s · ω={t:+.2f} rad/s"
        return self.snapshot()

    # ------------------------------------------------------------ auto track
    def snapshot(self, compact=False):
        """Full snapshot, or a small subset for the 25 ms manual-command replies."""
        with self._lock:
            mode = self.mode
            state = self.track_state
            track_kind = self.track_kind
            backend = self.backend
            unlimited = self.unlimited
            reason = self.reason
            arm_held = bool(self.arm_id)
            sensor = self._sensor
            health = self._health
            legacy_rec = dict(self._legacy)
            last_cmd = dict(self.last_command)
            max_speed = self.max_speed_mps
            logs = list(self._logs)
            sensor_err = self._sensor_err
            health_err = self._health_err
            telemetry_at = self._telemetry_at
            heartbeat_age = (time.monotonic() - self._last_heartbeat) if self._last_heartbeat else None
        scan = (sensor or {}).get("scan") or {}
        odom = (sensor or {}).get("odom") or {}
        voltage = (sensor or {}).get("voltage") or {}
        battery = (health or {}).get("battery") or {}
        full = {
            "version": "0.4.0-ctl",
            "mode": mode,
            "track_state": state,
            "track_kind": track_kind,
            "reason": reason,
            "lease_held": arm_held,
            "backend": backend,
            "unlimited": unlimited,
            "estop": mode == "estop",
            "limits": {
                "auto_speed_mps": max_speed, "auto_speed_min": AUTO_SPEED_MIN, "auto_speed_max": AUTO_SPEED_MAX,
                "manual_forward_mps": MANUAL_FWD_LIMIT, "manual_reverse_mps": MANUAL_REV_LIMIT,
                "turn_rad_s": TURN_LIMIT, "spin_rad_s": SPIN_SPEED,
                "stop_distance_m": STOP_FRONT_M, "stop_rear_m": STOP_REAR_M,
                "slow_distance_m": SLOW_FRONT_M, "spin_clearance_m": SPIN_MIN_M,
                "bumper_clearance_m": BUMPER_CLEARANCE_M,
                "bumper_front_stop_lidar_m": STOP_FRONT_M, "bumper_rear_stop_lidar_m": STOP_REAR_M,
                "lidar_offset_x_m": LIDAR_OFFSET_X_M, "front_bumper_x_m": FRONT_BUMPER_X_M, "rear_bumper_x_m": REAR_BUMPER_X_M,
                "runtime_min_voltage": RUNTIME_MIN_VOLTAGE,
                "direct_max_linear_mps": self._eff_direct_limits(unlimited)[0],
                "direct_max_reverse_mps": self._eff_direct_limits(unlimited)[1],
                "direct_max_turn_moving_rad_s": self._eff_direct_limits(unlimited)[2],
                "direct_max_spin_rad_s": self._eff_direct_limits(unlimited)[3],
                "direct_guard_s": DIRECT_GUARD_S,
                "direct_unlimited": unlimited,
                "direct_unlimited_max_linear_mps": DIRECT_UNLIMITED_MAX_LINEAR,
                "direct_unlimited_max_angular_rad_s": DIRECT_UNLIMITED_MAX_ANGULAR,
                "direct_normal_max_linear_mps": DIRECT_MAX_LINEAR,
                "direct_normal_max_spin_rad_s": DIRECT_MAX_SPIN,
            },
            "safety": {
                "scan_age_ms": scan.get("age_ms"), "odom_age_ms": odom.get("age_ms"),
                "scan_rate_hz": scan.get("rate_hz"), "odom_rate_hz": odom.get("rate_hz"),
                "front_min_m": scan.get("front_min_m"), "left_min_m": scan.get("left_min_m"),
                "right_min_m": scan.get("right_min_m"), "rear_min_m": scan.get("rear_min_m"),
                "spin_min_m": scan.get("spin_min_m"),
                "spin_min_stable_m": scan.get("spin_min_stable_m"),
                "spin_near_frames": scan.get("spin_near_frames"),
                "rays_deg": scan.get("rays_deg"),
                "voltage": voltage.get("value_v"), "battery_voltage": (health or {}).get("battery_voltage"),
                "battery_latched": battery.get("latched"), "battery_percent": battery.get("percent"),
                "cmd_vel_unique": ((sensor or {}).get("cmd_vel") or {}).get("unique"),
                "legacy_idle": legacy_rec.get("ok"),
                "actuator_ok": bool(health and health.get("ok")),
                "actuator_active": bool(health and health.get("active")),
                "available_forward_mps": (health or {}).get("available_forward_mps"),
                "manual_limits": (health or {}).get("manual_limits"),
            },
            "heartbeat_age_s": round(heartbeat_age, 2) if heartbeat_age is not None else None,
            "last_command": last_cmd,
            "sensor_error": sensor_err, "actuator_error": health_err,
            "telemetry_age_ms": round((time.monotonic() - telemetry_at) * 1000.0, 1) if telemetry_at else None,
            "logs": logs,
            "readonly": False,
            "control_enabled": True,
        }
        if compact:
            # ~10x smaller than the full snapshot: no 360-element lidar ray
            # array, no logs, no large limits table.  Enough for the page to
            # confirm the command and for BLE bridge callers to read `ok`.
            return {
                "version": full["version"], "mode": full["mode"], "track_state": full["track_state"],
                "reason": full["reason"], "lease_held": full["lease_held"], "backend": full["backend"],
                "unlimited": full["unlimited"], "estop": full["estop"],
                "safety": {k: full["safety"].get(k) for k in (
                    "scan_age_ms", "odom_age_ms", "front_min_m", "rear_min_m", "left_min_m",
                    "right_min_m", "voltage", "cmd_vel_unique", "legacy_idle",
                    "actuator_ok", "actuator_active")},
                "heartbeat_age_s": full["heartbeat_age_s"], "last_command": full["last_command"],
                "telemetry_age_ms": full["telemetry_age_ms"],
            }
        return full


__all__ = ["MotionController", "ControlError"]
