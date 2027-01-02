#!/usr/bin/env python3
"""BTF control hub — independent from the legacy console, single actuator lease.

* Reads the new read-only ROS sensor bridge on 127.0.0.1:18812.
* Reads (GET only) the existing actuator /health and legacy console /healthz.
* Serves the manual-driving platform on 0.0.0.0:12345 (LAN accessible):
  camera + WASD + direct-drive unlimited mode.  BLE tracking was removed.
* Normal lease motion goes through the old `codex_follow_actuator`; the
  "unlimited" direct mode starts a separate new /cmd_vel node while the old
  actuator is idle.  `btf_motion.MotionController` enforces sensor/voltage/
  heartbeat checks; manual driving is a pure RC mode (no distance auto-stop).

Deployed under: /home/wheeltec/phone-bt-follow/btf_hub.py
"""
import argparse
import json
import mimetypes
import re
import os
import socket
from pathlib import Path
import signal
import threading
import time
from urllib.parse import urlsplit
from urllib.request import ProxyHandler, build_opener

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

VERSION = "0.4.0-ctl"
ROOT = Path(__file__).resolve().parent
UI_DIR = ROOT / "ui"
if str(ROOT) not in os.sys.path:
    os.sys.path.insert(0, str(ROOT))

try:
    from btf_motion import MotionController, ControlError
except Exception as _motion_import_exc:  # pragma: no cover - surfaced in /api/health
    MotionController = None
    class ControlError(Exception):
        status = 500
    _MOTION_IMPORT_ERROR = repr(_motion_import_exc)
else:
    _MOTION_IMPORT_ERROR = None

def legacy_process_alive():
    """True if the old follow-edge camera_viewer process is running on this host."""
    try:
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
        return True
    return False


def fetch_json(url, timeout=1.2):
    """GET a JSON endpoint; returns (obj, error_str, elapsed_ms)."""
    t0 = time.monotonic()
    try:
        with _OPENER.open(url, timeout=timeout) as r:
            raw = r.read(2_000_000)
            obj = json.loads(raw.decode("utf-8", "replace"))
            if not isinstance(obj, dict):
                return None, "response is not an object", (time.monotonic() - t0) * 1000
            return obj, None, (time.monotonic() - t0) * 1000
    except Exception as exc:  # network / parse error; observation must not fail hard
        return None, f"{type(exc).__name__}: {str(exc)[:160]}", (time.monotonic() - t0) * 1000


_OPENER = build_opener(ProxyHandler({}))  # localhost calls must never use a proxy


class Aggregator(threading.Thread):
    def __init__(self, stop_event, args, motion=None):
        super().__init__(name="btf-aggregator", daemon=True)
        self.stop_event = stop_event
        self.args = args
        self.motion = motion
        self._lock = threading.Lock()
        self._snapshot = None

    def snapshot(self):
        with self._lock:
            return self._snapshot

    def run(self):
        while not self.stop_event.is_set():
            t0 = time.monotonic()
            errors = []
            warnings = []
            sensor, err, sensor_ms = fetch_json(self.args.sensor_url + "/snapshot", 1.5)
            if err:
                errors.append("sensor bridge: " + err)
            actuator, a_err, a_ms = fetch_json(self.args.actuator_url + "/health", 1.0)
            if a_err:
                errors.append("existing actuator /health: " + a_err)
            legacy, l_err, l_ms = fetch_json(self.args.legacy_url + "/healthz", 1.0)
            if l_err and legacy_process_alive():
                errors.append("legacy console /healthz: " + l_err)

            sensor_ok = bool(sensor)
            actuator_ok = bool(actuator and actuator.get("ok") is True)
            actuator_reachable = actuator is not None
            actuator_active = bool(actuator.get("active")) if actuator_ok else None
            legacy_stopped = False
            if legacy is not None:
                old_idle = bool(legacy.get("idle") is True)
            elif not legacy_process_alive():
                old_idle = True
                legacy_stopped = True
            else:
                old_idle = None
            cmd_vel = (sensor or {}).get("cmd_vel") or {}
            unique_cmd = bool(cmd_vel.get("unique"))
            scan = (sensor or {}).get("scan") or {}
            odom = (sensor or {}).get("odom") or {}
            voltage = (sensor or {}).get("voltage") or {}
            scan_age = scan.get("age_ms")
            odom_age = odom.get("age_ms")
            voltage_v = voltage.get("value_v")
            if voltage_v is None and actuator_ok:
                voltage_v = actuator.get("battery_voltage")
            motion_snap = self.motion.snapshot() if self.motion is not None else None
            ctrl_mode = (motion_snap or {}).get("mode", "idle")
            ctrl_lease = bool((motion_snap or {}).get("lease_held"))
            ctrl_estop = bool((motion_snap or {}).get("estop"))

            gates = [
                {
                    "key": "actuator", "label": "底盘执行器健康",
                    "ok": bool(actuator_ok and unique_cmd),
                    "state": "通过" if (actuator_ok and unique_cmd) else "阻断",
                    "detail": (f"/cmd_vel 发布者 {cmd_vel.get('publisher_count', '—')} · "
                               f"{', '.join(cmd_vel.get('publishers') or []) or '—'}") if sensor_ok
                              else "传感器桥不可达",
                },
                {
                    "key": "old", "label": "旧控制台空闲",
                    "ok": old_idle, "state": "通过" if old_idle else ("阻断" if legacy else "未知"),
                    "detail": ("旧控制台已停止（不占用执行器）" if legacy_stopped
                               else (f"healthz idle={str(legacy.get('idle')).lower()} · "
                                     f"session={legacy.get('session_id')}") if legacy
                                    else "旧控制台健康接口不可达"),
                },
                {
                    "key": "lease", "label": "控制权可取得",
                    "ok": (True if (ctrl_lease and ctrl_mode in ("armed", "tracking"))
                           else (bool(not actuator_active and old_idle and unique_cmd) if actuator_active is not None else None)),
                    "state": ("已持有" if ctrl_lease and ctrl_mode in ("armed", "tracking")
                              else (("通过" if (not actuator_active and old_idle and unique_cmd) else "阻断")
                                    if actuator_active is not None else "未知")),
                    "detail": (f"本平台已持有唯一租约（{ctrl_mode}）" if ctrl_lease and ctrl_mode in ("armed", "tracking")
                               else (f"执行器 active={str(actuator_active).lower()} · 旧台空闲={old_idle} · 可接管"
                                     if actuator_active is not None else "执行器不可达")),
                },
                {
                    "key": "sensor", "label": "安全传感器新鲜",
                    "ok": bool(scan_age is not None and odom_age is not None and scan_age <= 350 and odom_age <= 350),
                    "state": ("通过" if (scan_age is not None and odom_age is not None and scan_age <= 350 and odom_age <= 350) else "阻断") if sensor_ok else "未知",
                    "detail": (f"LiDAR {scan_age} ms · 里程计 {odom_age} ms"
                               if scan_age is not None and odom_age is not None else "等待传感器数据"),
                },
                {
                    "key": "power", "label": "电压允许起步",
                    "ok": bool(voltage_v is not None and voltage_v >= 10.8),
                    "state": ("通过" if (voltage_v is not None and voltage_v >= 10.8) else "阻断") if voltage_v is not None else "未知",
                    "detail": (f"{voltage_v:.2f} V · 阈值 10.80 V" if voltage_v is not None else "等待电压数据"),
                },
            ]

            state = {
                "v": 2, "version": VERSION, "ts_unix": time.time(),
                "mode": "control", "motion_enabled": True, "readonly": False,
                "state": ctrl_mode if motion_snap else "UNAVAILABLE",
                "track_state": (motion_snap or {}).get("track_state", "idle"),
                "can_arm": bool(motion_snap and motion_snap.get("mode") == "idle" and not ctrl_estop
                                and all(g["ok"] is not False for g in gates)),
                "motion": motion_snap,
                "control_error": _MOTION_IMPORT_ERROR,
                "sources": {
                    "sensor": {"ok": sensor_ok, "error": err, "latency_ms": round(sensor_ms, 1)},
                    "actuator": {"ok": actuator_reachable, "healthy": actuator_ok, "error": a_err, "latency_ms": round(a_ms, 1)},
                    "legacy_console": {"ok": bool(legacy) or not legacy_process_alive(),
                                       "error": None if (legacy or not legacy_process_alive()) else l_err,
                                       "latency_ms": round(l_ms, 1)},
                },
                "errors": errors, "warnings": warnings,
                "sensor": sensor or {"available": False, "scan": {}, "odom": {}, "voltage": {}, "camera": {}, "cmd_vel": {}},
                "actuator": {
                    "reachable": actuator_reachable, "ok": actuator_ok,
                    "active": actuator_active,
                    "available_forward_mps": actuator.get("available_forward_mps") if actuator else None,
                    "max_forward_mps": actuator.get("max_forward_mps") if actuator else None,
                    "max_turn_rad_s": actuator.get("max_turn_rad_s") if actuator else None,
                    "battery_voltage": actuator.get("battery_voltage") if actuator else None,
                    "battery": actuator.get("battery") if actuator else None,
                    "stop_reason": actuator.get("stop_reason") if actuator else None,
                    "manual_limits": actuator.get("manual_limits") if actuator else None,
                },
                "legacy_console": {
                    "reachable": bool(legacy),
                    "stopped": legacy_stopped,
                    "idle": legacy.get("idle") if legacy else (True if legacy_stopped else None),
                    "session_id": legacy.get("session_id") if legacy else None,
                    "view_only": legacy.get("view_only") if legacy else None,
                    "version": legacy.get("version") if legacy else None,
                    "image_age_s": legacy.get("image_age_s") if legacy else None,
                },
                "gates": gates,
                "gate_summary": {
                    "passed": sum(1 for g in gates if g["ok"] is True),
                    "total": len(gates),
                    "blocked": [g["label"] for g in gates if g["ok"] is False],
                },
                "build_ms": round((time.monotonic() - t0) * 1000.0, 1),
            }
            # JSON NaN safety: data from live services is validated by json parser on both ends.
            with self._lock:
                self._snapshot = state
            self.stop_event.wait(0.5)


class HubHTTPServer(ThreadingHTTPServer):
    """Higher accept backlog (default 5) + reuseaddr so bursts of camera/control
    requests never get SYN-dropped/timeouts."""
    daemon_threads = True
    allow_reuse_address = True
    request_queue_size = 128

    def handle_error(self, request, client_address):
        # MJPEG stream clients close the socket constantly; those are normal.
        import sys as _sys
        exc = _sys.exc_info()[1]
        if isinstance(exc, (ConnectionResetError, BrokenPipeError, ConnectionAbortedError, TimeoutError, OSError)):
            return
        super().handle_error(request, client_address)


class Handler(BaseHTTPRequestHandler):
    server_version = "BTF-Observe/0.2"

    def setup(self):
        super().setup()
        # Small JSON replies are split into header + body writes; without
        # TCP_NODELAY Nagle + delayed-ACK can add tens of ms to every frame.
        try:
            self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except Exception:
            pass
    # HTTP/1.1 + Content-Length on every response => the browser's fetch can
    # reuse one TCP connection for the 25 ms control frames instead of paying a
    # new TCP handshake per command (the default HTTP/1.0 closes each time).
    protocol_version = "HTTP/1.1"
    timeout = 65   # idle keep-alive sockets are closed after 65 s

    def log_message(self, fmt, *args):
        if args and str(args[0]).find("/api/state") >= 0:
            return
        return

    def _headers(self, code, ctype, length):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(length))
        self.send_header("Cache-Control", "no-store, max-age=0")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.end_headers()

    def _json(self, obj, code=200):
        body = json.dumps(obj, allow_nan=False).encode("utf-8")
        self._headers(code, "application/json; charset=utf-8", len(body))
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _file(self, path):
        path = Path(path).resolve()
        if not str(path).startswith(str(UI_DIR.resolve()) + os.sep) or not path.is_file():
            self._json({"error": "not_found"}, 404)
            return
        body = path.read_bytes()
        ctype = mimetypes.guess_type(str(path))[0] or "application/octet-stream"
        if path.suffix in (".html", ".htm"):
            ctype = "text/html; charset=utf-8"
        elif path.suffix in (".js", ".mjs"):
            ctype = "application/javascript; charset=utf-8"
        elif path.suffix == ".css":
            ctype = "text/css; charset=utf-8"
        self._headers(200, ctype, len(body))
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        path = urlsplit(self.path).path
        if path in ("/", "/drive", "/drive/", "/drive.html"):
            self._file(UI_DIR / "drive.html")
        elif path in ("/drive.js", "/drive.css"):
            self._file(UI_DIR / path.lstrip("/"))
        elif path in ("/control.css", "/styles.css"):
            self._file(UI_DIR / path.lstrip("/"))
        elif path == "/favicon.ico":
            self._headers(204, "image/x-icon", 0)
        elif path == "/api/state":
            snap = self.server.aggregator.snapshot()
            if snap is None:
                self._json({"ok": False, "error": "warming_up"}, 503)
            else:
                self._json(snap)
        elif path == "/api/speed":
            # light-weight live speed for the HUD: read the fresh odom straight
            # from the sensor bridge (aggregator snapshot is only 0.5 s fresh).
            try:
                import urllib.request as _ur
                base = (self.server.aggregator.args.sensor_url if getattr(self.server, "aggregator", None) else "http://127.0.0.1:18812")
                with _OPENER.open(base.rstrip("/") + "/snapshot", timeout=0.6) as r:
                    sn = json.loads(r.read().decode("utf-8", "replace"))
                o = (sn or {}).get("odom") or {}
                self._json({"ok": True, "vx_mps": o.get("vx_mps"), "vy_mps": o.get("vy_mps"),
                            "wz_rads": o.get("wz_rads"), "age_ms": o.get("age_ms"),
                            "rate_hz": o.get("rate_hz"), "available": o.get("available", False)})
            except Exception as exc:  # noqa: BLE001
                self._json({"ok": False, "error": f"{type(exc).__name__}: {str(exc)[:80]}"}, 503)
        elif path == "/api/camera.mjpg":
            # Low-latency MJPEG push proxy: stream the sensor bridge's
            # multipart response straight through (no polling, no re-encode).
            try:
                import urllib.request as _ur
                base = (self.server.aggregator.args.sensor_url if getattr(self.server, "aggregator", None) else "http://127.0.0.1:18812")
                src = _ur.urlopen(base.rstrip("/") + "/camera.mjpg", timeout=5)
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=btfframe")
                self.send_header("Cache-Control", "no-store, max-age=0")
                self.send_header("Pragma", "no-cache")
                self.send_header("Transfer-Encoding", "chunked")
                self.end_headers()
                # HTTP/1.1 chunked framing: streaming clients (Tornado, browsers)
                # need either Content-Length or chunked to push frames immediately.
                try:
                    read_fn = getattr(src, "read1", None) or src.read
                    while True:
                        chunk = read_fn(65536)
                        if not chunk:
                            break
                        self.wfile.write(("%x\r\n" % len(chunk)).encode() + chunk + b"\r\n")
                        self.wfile.flush()
                    self.wfile.write(b"0\r\n\r\n")
                    self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError, OSError):
                    pass
                finally:
                    try:
                        src.close()
                    except Exception:
                        pass
            except Exception:
                try:
                    self._json({"ok": False, "error": "camera_unavailable"}, 503)
                except Exception:
                    pass
        elif path == "/api/camera.jpg":
            try:
                with _OPENER.open("http://127.0.0.1:18812/camera.jpg", timeout=1.5) as r:
                    body = r.read()
                    age = r.headers.get("X-BTF-Camera-Age-Ms", "")
                self._headers(200, "image/jpeg", len(body))
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            except Exception:
                self._json({"ok": False, "error": "camera_unavailable"}, 503)
        elif path == "/api/health":
            snap = self.server.aggregator.snapshot()
            summary = None if snap is None else {
                "mode": "control", "motion_enabled": True,
                "state": snap["state"], "track_state": snap.get("track_state"),
                "errors": snap["errors"],
                "gates": snap["gate_summary"],
                "motion": {k: (snap.get("motion") or {}).get(k)
                           for k in ("mode", "track_state", "lease_held", "reason", "estop")},
            }
            self._json({"ok": snap is not None, "version": VERSION, "summary": summary}, 200 if snap else 503)
        elif path == "/api/readonly":
            self._json({"ok": True, "mode": "control", "motion_enabled": True, "readonly": False,
                        "note": "Manual-driving platform (WASD /drive): direct /cmd_vel unlimited mode; no BLE tracking",
                        "write_routes": ["/api/direct/arm", "/api/direct/manual", "/api/direct/unlimited",
                                         "/api/direct/limits", "/api/camera/mode", "/api/direct/stop", "/api/arm", "/api/stop",
                                         "/api/estop", "/api/reset", "/api/manual", "/api/settings"]})
        else:
            self._json({"error": "not_found"}, 404)

    def do_POST(self):
        path = urlsplit(self.path).path
        motion = getattr(self.server, "motion", None)
        if motion is None:
            self._json({"error": "motion_unavailable", "detail": _MOTION_IMPORT_ERROR or "not initialized"}, 503)
            return
        try:
            length = int(self.headers.get("Content-Length", "0") or "0")
            if length < 0 or length > 8192:
                raise ControlError("请求体过大", 400)
            raw = self.rfile.read(length) if length else b""
            body = json.loads(raw.decode("utf-8", "replace")) if raw else {}
            if not isinstance(body, dict):
                raise ControlError("请求体必须为 JSON 对象", 400)
            # Every control route counts as a heartbeat from the page.  Only a
            # motion-capable page calls these; a pure observer cannot arm.
            motion.heartbeat()
            if path == "/api/direct/arm":
                result = motion.arm_direct()
            elif path == "/api/direct/manual":
                result = motion.direct_manual(body)
            elif path == "/api/camera/mode":
                import urllib.request as _ur
                base = (self.server.aggregator.args.sensor_url if getattr(self.server, "aggregator", None) else "http://127.0.0.1:18812")
                data = json.dumps({"mode": body.get("mode")}).encode()
                req = _ur.Request(base.rstrip("/") + "/camera_mode", data=data,
                                  headers={"Content-Type": "application/json"}, method="POST")
                try:
                    with _OPENER.open(req, timeout=3) as r:
                        out = json.loads(r.read().decode("utf-8", "replace"))
                    self._json(out)
                except Exception as exc:  # noqa: BLE001
                    self._json({"ok": False, "error": f"camera_mode: {exc}"}, 502)
                return
            elif path == "/api/direct/unlimited":
                result = motion.set_direct_unlimited(bool(body.get("on", body.get("unlimited", False))))
            elif path == "/api/direct/limits":
                result = motion.set_direct_limits(body)
            elif path == "/api/direct/stop":
                result = motion.stop("已停止极速直驱并释放控制权")
            elif path == "/api/arm":
                result = motion.arm()
            elif path == "/api/stop":
                result = motion.stop()
            elif path == "/api/estop":
                result = motion.estop()
            elif path == "/api/reset":
                result = motion.reset()
            elif path == "/api/manual":
                result = motion.manual(body)
            elif path == "/api/settings":
                result = motion.set_settings(body)
            elif path == "/api/heartbeat":
                result = motion.snapshot()
            else:
                self._json({"error": "not_found"}, 404)
                return
            self._json({"ok": True, "motion": result})
        except ControlError as exc:
            self._json({"ok": False, "error": str(exc)}, exc.status)
        except (ValueError, TypeError, json.JSONDecodeError) as exc:
            self._json({"ok": False, "error": f"bad request: {exc}"}, 400)
        except Exception as exc:  # noqa: BLE001
            self._json({"ok": False, "error": f"internal: {type(exc).__name__}: {exc}"}, 500)

    do_PUT = do_POST
    do_PATCH = do_POST
    do_DELETE = do_POST


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", type=int, default=12345)
    p.add_argument("--host", default="0.0.0.0", help="bind address; default 0.0.0.0 = LAN accessible")
    p.add_argument("--sensor-url", default="http://127.0.0.1:18812")
    p.add_argument("--actuator-url", default="http://127.0.0.1:18768")
    p.add_argument("--legacy-url", default="http://127.0.0.1:18769")
    args = p.parse_args()

    stop = threading.Event()
    motion = None
    if MotionController is not None:
        # BLE tracking was removed: MotionController runs without a BLE observer.
        motion = MotionController(args.sensor_url, args.actuator_url, args.legacy_url)
        motion.start()
    agg = Aggregator(stop, args, motion)
    agg.start()

    server = HubHTTPServer((args.host, args.port), Handler)
    server.aggregator = agg
    server.motion = motion
    _lan = ''
    try:
        import socket as _socket
        _s = _socket.socket(_socket.AF_INET, _socket.SOCK_DGRAM)
        _s.settimeout(0.5)
        try:
            _s.connect(("192.168.1.1", 1))
            _lan = "  LAN=http://" + _s.getsockname()[0] + f":{args.port}/"
        except Exception:
            pass
        finally:
            _s.close()
    except Exception:
        pass
    print(f"[btf-hub] READY bind={args.host}:{args.port}/{_lan} (control platform; motion via existing actuator lease)", flush=True)

    def request_stop(_signum=None, _frame=None):
        stop.set()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    try:
        server.serve_forever(poll_interval=0.25)
    finally:
        stop.set()
        if motion is not None:
            try:
                motion.shutdown()
            except Exception:
                pass
        try:
            server.server_close()
        except Exception:
            pass
        print("[btf-hub] stopped", flush=True)


if __name__ == "__main__":
    main()
