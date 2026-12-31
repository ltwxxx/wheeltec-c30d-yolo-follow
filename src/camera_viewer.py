from http.client import HTTPConnection, HTTPException
from io import BytesIO
import base64
import json
import logging
from logging.handlers import QueueHandler, QueueListener
import os
from pathlib import Path
from queue import SimpleQueue
import secrets
import socket
import struct
import subprocess
from collections import deque
from follow_session import FollowSession
from lab_mission import LabMission, candidates, map_picture, nav_path, scene_from, stationary
from multimodal import Passage, TRIAL_SECONDS, TRIAL_STARTUP_SECONDS, TRIAL_SPEED_MPS, trial_clearance_reason
from object_search import ObjectSearch
from search_patrol import NavClient, Patrol, bridge as room_bridge, load_grid, target_offset
from teleop import OdomTrail, Teleop, VIDEO_TIMEOUT, drive_limits, drive_unavailable, preview_frames
from teleop_recording import CameraRecorder
from follow_settings import SETTINGS, TRIAL_BODY_CLEARANCE_M, VERSION
from runtime_paths import RESOURCE_ROOT, TEMPLATES_DIR, config_path
import threading
import time

from flask import Flask, Response, jsonify, render_template, request, send_from_directory

from follow_control import (ARRIVAL_DISTANCE_M, AUTO_MAX_FORWARD_MPS, FRAME_TIMEOUT, MAX_FORWARD_MPS,
                            fetch_frame, fresh_lidar, observe_person)

app = Flask(__name__, template_folder=str(TEMPLATES_DIR))
app.config["TRUSTED_HOSTS"] = ["127.0.0.1", "localhost"]
app.config["MAX_CONTENT_LENGTH"] = 512 * 1024
logging.getLogger("werkzeug").setLevel(logging.ERROR)
EDGE_MODEL = os.environ.get('WHEELTEC_EDGE_MODEL')
VIEW_ONLY = os.environ.get('WHEELTEC_VIEW_ONLY') == '1'
VIEWER_PORT = int(os.environ.get('WHEELTEC_VIEWER_PORT', '8769'))
if EDGE_MODEL:
    from edge_detector import Detector
    from edge_tracking import EdgeTracker, draw_tracks
else:
    import cv2
    import torch
    from ultralytics import YOLO

    DEVICE = 'mps' if torch.backends.mps.is_available() else 'cpu'
    torch.set_num_threads(2)
    torch.set_num_interop_threads(1)
    cv2.setNumThreads(1)

DISPLAY_RESULT_TIMEOUT = 1.25
TRACKER_CONFIG = str(config_path('botsort_reid.yaml'))
lock = threading.Lock()
observations_changed = threading.Condition(lock)
teleop_frame_ready = threading.Condition(lock)
motion_lock = threading.Lock()
state = {'enabled': bool(EDGE_MODEL), 'status': '正在连接相机', 'frame': None,
         'ids': [], 'generation': 0, 'detect_ms': None}
session = FollowSession()
passage = Passage()
teleop = Teleop()
recorder = CameraRecorder(Path.home() / '.local' / 'share' / 'wheeltec-recordings')
search = ObjectSearch()
nav_client = NavClient()
patrol = None
completed_patrol = None
gpu_supports_search = False
gpu_supports_lab = False
lab_run = None
latest_search_sensors = None
floor_detector = None
floor_detector_lock = threading.Lock()
follow = session.data
performance = deque(maxlen=600)
control_performance = deque(maxlen=600)
request_cache = {}
shutting_down = False
observations = {}
observation_time = 0.0
observation_sensors = None
WEIGHTS = os.environ.get('WHEELTEC_YOLO_WEIGHTS', str(RESOURCE_ROOT / 'models' / 'wheeltec-yolo11n.pt'))
latest = threading.Condition()
raw = None
sequence = 0
capture_epoch = 0
SENSOR_ERRORS = (OSError, HTTPException, ValueError, KeyError, TypeError)
CONTROL_URL = "127.0.0.1"
CONTROL_PORT = 18768
CONTROL_TIMEOUT = 0.22
CONTROL_PERIOD_S = 0.05
EDGE_CAPTURE_PERIOD_S = 0.05
EDGE_PREVIEW_PERIOD_S = 0.25
# Public restart marker for idempotent starts, never an authorization credential.
BOOT_MARKER = secrets.token_hex(8)
SHUTDOWN_KEY_FILE = Path.home() / '.config' / 'wheeltec-follow' / 'shutdown.key'
GPU_KEY_FILE = SHUTDOWN_KEY_FILE.with_name('gpu.key')
PASSAGE_COMMISSIONED = SETTINGS.calibrated and os.getenv('WHEELTEC_PASSAGE_COMMISSIONED') == '1'
SEARCH_COMMISSIONED = PASSAGE_COMMISSIONED and os.getenv('WHEELTEC_SEARCH_COMMISSIONED') == '1'
command_ready = threading.Condition(lock)
pending_command = None
brake_trial_id = None
brake_trial_speed = TRIAL_SPEED_MPS
health_wake = threading.Event()
control_wake = threading.Event()
arm_id = None
AUTO_TARGET = 'auto'
UNLOCKED_TARGET = 'unlocked'
AUTO_TARGETS = (AUTO_TARGET, UNLOCKED_TARGET)
LOCAL_TRIAL_SECONDS = 10
LOCAL_TRIAL_FORWARD_MPS = 0.07
_http_connections = threading.local()
control_link = {'ready': False, 'subscribers': 0, 'battery_voltage': None,
                'fast_forward': False, 'error': '正在连接底盘控制桥', 'available_forward_mps': 0., 'battery': {}, 'sent': {}, 'odometry': None}
last_page_heartbeat = 0.0
page_heartbeats = {}
page_actions = {}
start_generation = 0


@app.before_request
def check_local_request():
    if request.host.split(':', 1)[0] not in ('127.0.0.1', 'localhost'):
        return {'error': '请从本机控制台访问'}, 400
    origin = request.headers.get('Origin')
    if origin and origin != f'http://{request.host}':
        return {'error': '请求来源无效'}, 403
    body_limit = 512 * 1024 if request.path == '/lab/export' and request.method == 'POST' else 4096
    if request.content_length is not None and request.content_length > body_limit:
        return {'error': '请求体过大'}, 413


@app.after_request
def protect_console(response):
    response.headers['Cache-Control'] = 'no-store'
    response.headers['X-Frame-Options'] = 'DENY'
    return response


def actuator_request(method, path, payload=None):
    body = json.dumps(payload).encode() if payload is not None else None
    headers = {'Content-Type': 'application/json'} if body is not None else {}
    connection = getattr(_http_connections, 'bridge', None)
    if connection is None:
        connection = _http_connections.bridge = HTTPConnection(CONTROL_URL, CONTROL_PORT, timeout=CONTROL_TIMEOUT)
    try:
        connection.request(method, path, body=body, headers=headers)
        response = connection.getresponse()
        data = json.loads(response.read(4096))
        if response.status != 200:
            raise RuntimeError(data.get('error', f'控制桥 HTTP {response.status}'))
        return data
    except (OSError, HTTPException, ValueError, RuntimeError):
        connection.close()
        _http_connections.bridge = None
        raise


def refresh_health():
    while True:
        try:
            health = actuator_request('GET', '/health')
            with lock:
                control_link.update(health)
                control_link.update(ready=bool(health.get('ok')), error='', health_at=time.monotonic())
        except (OSError, HTTPException, ValueError, RuntimeError) as exc:
            with lock:
                control_link.update(ready=False, error=f'底盘控制桥不可用：{exc}')
        health_wake.wait(.06 if passage.execute or lab_active() or teleop.token or time.monotonic() < teleop.tail_until else .5)
        health_wake.clear()


def supervised_brake_step(mark, speed=TRIAL_SPEED_MPS):
    """One fixed forward pulse, owned by the normal planner and common stop button."""
    global start_generation, arm_id, brake_trial_id, brake_trial_speed
    if type(speed) not in (int, float) or speed not in (TRIAL_SPEED_MPS, .07):
        raise ValueError('短测仅支持 0.04 或 0.07 米/秒')
    with motion_lock:
        with lock:
            now = time.monotonic()
            if (not isinstance(mark, list) or len(mark) != 3 or mark[0] != BOOT_MARKER
                    or type(mark[1]) not in (int, float) or not now - 1 <= mark[1] <= now
                    or mark[2] != start_generation or session.armed or passage.id or teleop.token or shutting_down):
                raise ValueError('请从最新待机状态开始')
            reason = brake_trial_block(now, speed)
            if reason or now - passage.heartbeat > .24:
                raise ValueError(reason or '需在线电脑')
        health = actuator_request('GET', '/health')
        received = time.monotonic()
        odo = health.get('odometry') or {}
        if (not health.get('ok') or health.get('active') or health.get('available_forward_mps', 0) < speed
                or odo.get('age_s', 1) > .15 or not odo.get('pose') or abs(odo['forward_mps']) > .007
                or abs(odo['turn_rad_s']) > .02 or health['sent']['forward_mps'] or health['sent']['turn_rad_s']):
            raise ValueError('底盘未确认静止或电量受限')
        lease = actuator_request('POST', '/arm', {})['arm_id']
        try:
            with lock:
                now = time.monotonic()
                reason = brake_trial_block(now, speed)
                if reason:
                    raise ValueError(reason)
                if health['bridge_time'] >= control_link.get('bridge_time', 0):
                    control_link.update(health, ready=True, health_at=received, error='')
                passage.start('现场低速制动短测', True, now)
                arm_id, brake_trial_id, brake_trial_speed = lease, passage.id, speed
                passage.action, passage.until, passage.pose = 'forward', now + TRIAL_STARTUP_SECONDS, tuple(odo['pose'])
                passage.reason = '现场低速制动短测'
                start_generation += 1
                health_wake.set()
                return {'started': True, 'session_id': passage.id, 'max_seconds': TRIAL_STARTUP_SECONDS + TRIAL_SECONDS}
        except Exception:
            actuator_request('POST', '/stop', {})
            raise


def perception_fault(now):
    if not state['enabled'] or state.get('inference_error', True) or not 0 <= now - observation_time <= FRAME_TIMEOUT:
        return '等待新的人物识别结果'
    return ''


def brake_trial_block(now, speed):
    f = passage.frame or {}
    reason = perception_fault(now)
    if reason:
        return reason
    if observations:
        return '画面有人，停车等待'
    if now - f.get('captured_at', 0) > .35 or now - f.get('scan_at', 0) > .25:
        return '相机或雷达观测过期'
    return trial_clearance_reason(f, now, speed)


def listen_brake_trial():
    # The abstract socket is local to Linux. Only the service's own OS user can request a pulse.
    with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as listener:
        listener.bind('\0wheeltec-brake-' + str(os.getuid()) + '-' + BOOT_MARKER)
        listener.listen(1)
        while True:
            conn, _ = listener.accept()
            with conn:
                try:
                    _, uid, _ = struct.unpack('3i', conn.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
                    if uid != os.getuid():
                        continue
                    conn.settimeout(.5)
                    msg = json.loads(conn.recv(512))
                    if not isinstance(msg, dict) or msg.get('op') != 'supervised-forward-stop':
                        continue
                    reply = supervised_brake_step(msg.get('start_status'), msg.get('speed', TRIAL_SPEED_MPS))
                except (OSError, HTTPException, ValueError, RuntimeError, KeyError) as exc:
                    reply = {'error': str(exc)}
                try:
                    conn.sendall(json.dumps(reply).encode())
                except OSError:
                    pass


def plan_tick(now):
    global pending_command, completed_patrol, start_generation
    with command_ready:
        previous = state.get('control_tick_at')
        if previous is not None:
            state['control_jitter_ms'] = round(abs(now - previous - CONTROL_PERIOD_S) * 1000, 2)
        state['control_tick_at'] = now
        try:
            session.update(observations, observation_sensors, observation_time, now,
                           health_view(now), enabled=state['enabled'] and not state.get('inference_error', False))
        except Exception:
            logging.getLogger(__name__).exception('Control update failed')
            session._wait('fault_paused', '控制计算异常，等待有效传感器数据', now)
        if not VIEW_ONLY:
            if search.active(passage.id):
                search.expire(now)
            # Single latest plan: network stalls cannot build a backlog of motion.
            if teleop.token or now < teleop.tail_until:
                teleop.trail.observe(health_view(now).get('odometry'))
            if teleop.token:
                forward, turn = teleop.velocity(passage.frame, health_view(now), now)
                # Dispatch and timing must refer to the exposure actually acknowledged by this driver.
                frame_at = teleop.view_at if forward or turn else 0.
            elif passage.id:
                try:
                    health = health_view(now)
                    if passage.id == brake_trial_id:
                        if passage.action != 'stop':
                            reason = brake_trial_block(now, brake_trial_speed)
                            if reason:
                                passage.finish_step(now, reason)
                        forward, turn = passage.velocity(now, health, trial_speed=brake_trial_speed)
                        result = passage.settled_trial_result(now, health) if passage.id and passage.action == 'stop' else None
                        if result:
                            passage.stop(now, result)
                            start_generation += 1
                    elif lab_active():
                        forward, turn = lab_run.tick(passage, health, now, perception_fault(now))
                        if not lab_active():
                            start_generation += 1
                    elif patrol and search.active(passage.id) and passage.execute and now-passage.heartbeat <= passage.link_timeout:
                        forward, turn = patrol.velocity(now, search, passage.motion_frame(), latest_search_sensors,
                                                        health, perception_fault(now))
                        if patrol.stage in ('done','blocked'):
                            completed_patrol=dict(patrol.status(), query=search.query, distance_m=search.distance)
                            passage.stop(now,patrol.reason)
                            start_generation+=1
                            forward=turn=0.
                    else:
                        if passage.execute and passage.action != 'stop':
                            reason = perception_fault(now)
                            if reason:
                                passage.finish_step(now, reason)
                        forward, turn = passage.velocity(now, health)
                except Exception:
                    if lab_active():
                        lab_run.end(passage, now, '补图控制异常，已停车')
                    passage.stop(now, '多模态控制计算异常')
                    forward = turn = 0.
                frame_at = (passage.frame or {}).get('captured_at', 0.)
            else:
                forward, turn, frame_at = follow['forward_mps'], follow['turn_rad_s'], observation_time
            if patrol and not search.active(passage.id):
                patrol_cancel()
            pending_command = (now, start_generation, frame_at, forward, turn)
            command_ready.notify()


def control_loop():
    while True:
        # Coalesce transitions into the most recent axes without queuing commands.
        control_wake.clear()
        tick = time.monotonic()
        plan_tick(tick)
        control_wake.wait(max(.001, CONTROL_PERIOD_S - (time.monotonic() - tick)))


def send_latest_command():
    global pending_command
    # Serialize the final dispatch with manual arm/stop. Planning never takes this lock.
    with motion_lock:
        with lock:
            if pending_command is None:
                return
            tick, generation, frame_at, forward, turn = pending_command
            pending_command = None
            if generation != start_generation:
                return
            now = time.monotonic()
            if teleop.token and (forward, turn) != teleop.velocity(passage.frame, health_view(now), now):
                forward = turn = 0.
            armed = session.armed or bool(passage.id and passage.execute) or bool(teleop.token)
            if passage.id and not (patrol and search.active(passage.id)) and (passage.action == 'stop' or now >= passage.until):
                forward = turn = 0.
            if (forward or turn) and passage.execute and passage.id != brake_trial_id:
                # A new return or a scan timeout can occur between planning and dispatch.
                measured = (health_view(now).get('odometry') or {}).get('forward_mps')
                limit, veto = passage.limit('forward' if forward else 'left' if turn > 0 else 'right',
                                            now, measured, reserve_scan=lab_active())
                if lab_active():
                    veto = veto or lab_run.guard(now) or perception_fault(now)
                if veto or now - passage.heartbeat > passage.link_timeout:
                    forward = turn = 0.
                    if lab_active():
                        lab_run.end(passage, now, veto or '电脑连接中断')
                    elif patrol and search.active(passage.id):
                        patrol.block(now, veto or '电脑连接中断')
                    else:
                        passage.finish_step(now, veto or '电脑连接中断')
                elif forward > limit:
                    forward = limit
            frame_valid = (0 <= now - frame_at <= VIDEO_TIMEOUT if teleop.token
                           else now - frame_at <= FRAME_TIMEOUT)
            active = bool(armed and (forward or turn) and now - tick < .10
                          and frame_valid and health_view(now)['ready'])
            payload = {'active': active}
            if armed and 'bridge_time' in control_link:
                # Estimate the bridge monotonic timestamp conservatively from its last reply.
                plan_at = control_link['bridge_time'] + (tick - control_link['health_at'])
                payload.update(arm_id=arm_id, plan_at=plan_at)
            if active:
                payload.update(forward_mps=forward, turn_rad_s=turn)
        try:
            actuator_request('POST', '/command', payload)
            with lock:
                session.sent(forward if active else 0., turn if active else 0.)
                if frame_at and frame_at != state.get('ack_frame_at'):
                    ack = time.monotonic()
                    control_performance.append((ack, ack - frame_at))
                    state['ack_frame_at'] = frame_at
        except (OSError, HTTPException, ValueError, RuntimeError) as exc:
            with lock:
                control_link.update(ready=False, error=f'底盘控制通道中断：{exc}')


def command_sender():
    while True:
        with command_ready:
            command_ready.wait_for(lambda: pending_command is not None)
        send_latest_command()


def follow_armed():
    return session.armed


def health_view(now):
    view = dict(control_link)
    if now - view.get('health_at', float('-inf')) > 1. or 'bridge_time' not in view:
        view['ready'] = False
    if view.get('odometry'):
        view['odometry'] = dict(view['odometry'])
        view['odometry']['age_s'] += max(0., now - view.get('health_at', now))
    return view


def stop_follow(reason, distance=None):
    session.stop(time.monotonic(), reason)


def patrol_cancel():
    global patrol
    if patrol is not None:
        nav_client.activate(None)
        patrol = None


def publish_frame(image, captured_at, sensors):
    global raw, sequence
    with latest:
        raw = (image, captured_at, sensors)
        sequence += 1
        latest.notify()


def disconnect(reason):
    global raw, capture_epoch, observation_sensors
    with latest:
        raw = None
        capture_epoch += 1
        with lock:
            state.update(status=reason, frame=None, ids=[])
            passage.frame = None
            teleop_frame_ready.notify_all()
            observations.clear()
            observation_sensors = None
            observations_changed.notify_all()


def refresh_clearance():
    # Do not wait for camera encoding or inference on the laser path, or for HTTP on the control thread.
    connection = HTTPConnection('127.0.0.1', 18767, timeout=.12)
    while True:
        started = time.monotonic()
        try:
            connection.request('GET', '/clearance')
            response = connection.getresponse()
            if response.status != 200:
                raise ValueError('雷达数据桥不可用')
            packet = json.loads(response.read())
            if not isinstance(packet, dict):
                raise ValueError('雷达数据无效')
        except SENSOR_ERRORS:
            connection.close()
            packet = {}
        with lock:
            passage.update_scan(packet, started)
        time.sleep(max(0., .05 - (time.monotonic() - started)))


def capture():
    global latest_search_sensors
    last_stamp = None
    last_received = 0.0
    misses = 0
    failure_status = '相机数据桥连接失败'
    while True:
        tick = time.monotonic()
        try:
            packet = fetch_frame(as_pil=bool(EDGE_MODEL), after_stamp=last_stamp if EDGE_MODEL else None,
                                 allow_color_only=bool(EDGE_MODEL))
            if packet is None or (last_stamp is not None and packet[0] <= last_stamp):
                misses += 1
                failure_status = '相机画面没有更新，正在重连'
            else:
                stamp, image, captured_at, sensors = packet
                publish_frame(image, captured_at, sensors)
                with lock:
                    passage.frame = dict(observation_id=str(stamp), captured_at=captured_at,
                                         scan_at=sensors.scan_at, sectors=sensors.sectors, jpeg=sensors.jpeg)
                    teleop_frame_ready.notify_all()
                    latest_search_sensors = sensors
                    state['capture_fetch_ms'] = round((time.monotonic() - tick) * 1000, 1)
                    state['capture_age_ms'] = round((time.monotonic() - captured_at) * 1000, 1)
                last_stamp = stamp
                last_received = time.monotonic()
                misses = 0
        except SENSOR_ERRORS:
            misses += 1
            failure_status = '相机或深度暂不可用'
        now = time.monotonic()
        if misses >= 3 and (not EDGE_MODEL or now - last_received >= FRAME_TIMEOUT):
            disconnect(failure_status)
            last_stamp = None
            misses = 0
        period = EDGE_CAPTURE_PERIOD_S if EDGE_MODEL else 0.1
        time.sleep(max(0.02 if EDGE_MODEL else 0.03, period - (now - tick)))


def worker():
    global observation_time, observation_sensors
    model = None
    tracker = None
    seen = 0
    previous_generation = None
    next_preview = 0.0
    while True:
        with latest:
            latest.wait_for(lambda: raw is not None and sequence != seen)
            (frame, frame_time, sensors), seen, epoch = raw, sequence, capture_epoch
        with lock:
            enabled, generation = state['enabled'], state['generation']
            use_depth = not follow['unlocked']
            state['worker_start_age_ms'] = round((time.monotonic() - frame_time) * 1000, 1)
        ids = []
        tracked_people = {}
        boxes = {}
        visible_boxes = {}
        detect_ms = None
        status = '识别已关闭'
        failed = False
        if enabled:
            try:
                if EDGE_MODEL and tracker is None:
                    with lock:
                        state['status'] = '正在加载车端模型'
                    tracker = EdgeTracker(Detector(EDGE_MODEL))
                elif not EDGE_MODEL and model is None:
                    with lock:
                        state['status'] = '正在加载模型'
                    model = YOLO(WEIGHTS)
                session = generation if EDGE_MODEL else (generation, epoch)
                if session != previous_generation:
                    if EDGE_MODEL:
                        tracker.reset()
                    elif model.predictor is not None:
                        for previous_tracker in getattr(model.predictor, 'trackers', ()):
                            previous_tracker.reset()
                previous_generation = session
                if EDGE_MODEL:
                    started = time.monotonic()
                    with lock:
                        selected_id, locked_mode = follow['target'], not follow['unlocked']
                    boxes = tracker.track(frame, frame_time, selected_id=selected_id, locked=locked_mode)
                    detect_ms = round((time.monotonic() - started) * 1000, 1)
                    ids = tracker.known_ids
                    visible_boxes = tracker.visible_boxes
                    for track_id, box in boxes.items():
                        left, top, right, bottom = box
                        tracked_people[track_id] = observe_person((left / frame.width, top / frame.height,
                                                                   right / frame.width, bottom / frame.height),
                                                                  sensors, use_depth=use_depth)
                    status = f'车端识别中 · {len(boxes)} 人'
                else:
                    result = model.track(frame, persist=True, tracker=TRACKER_CONFIG, classes=[0],
                                         imgsz=480, verbose=False, device=DEVICE)[0]
                    if result.boxes.id is not None:
                        ids = result.boxes.id.int().tolist()
                        tracked_people = {track_id: observe_person(box, sensors)
                                          for track_id, box in zip(ids, result.boxes.xyxyn.tolist())}
                    frame = result.plot()
                    status = f'识别中 · {len(result.boxes)} 人'
                if ids:
                    status += ' · 跟踪编号 ' + ', '.join(map(str, ids))
            except Exception as exc:
                logging.getLogger(__name__).exception('Person tracking failed')
                status = f'模型错误：{exc}'
                failed = True
        with latest:
            if raw is None or epoch != capture_epoch:
                continue
            with lock:
                if generation != state['generation']:
                    continue
                state.update(status=status, ids=ids, detect_ms=detect_ms)
                state['worker_end_age_ms'] = round((time.monotonic() - frame_time) * 1000, 1)
                observations.clear()
                observations.update(tracked_people)
                observation_time = frame_time
                observation_sensors = sensors
                if not failed:
                    performance.append((time.monotonic(), time.monotonic() - frame_time))
                state['inference_error'] = failed
                state['reid'] = tracker.reid_status if EDGE_MODEL and tracker else {}
                selected = follow['target']
                observations_changed.notify_all()
        if failed and EDGE_MODEL:
            time.sleep(0.25)
        if EDGE_MODEL:
            now = time.monotonic()
            if now < next_preview:
                continue
            next_preview = now + EDGE_PREVIEW_PERIOD_S
            output = BytesIO()
            if selected in visible_boxes:
                boxes[selected] = visible_boxes[selected]
            draw_tracks(frame, boxes, selected).save(output, format='JPEG', quality=48)
            jpeg = output.getvalue()
        else:
            ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
            if not ok:
                continue
            jpeg = encoded.tobytes()
        with latest:
            with lock:
                if epoch == capture_epoch and generation == state['generation']:
                    state['frame'] = jpeg


@app.get('/')
def home():
    return render_template('follow.html', max_speed=min(SETTINGS.forward_ceiling_mps, AUTO_MAX_FORWARD_MPS if EDGE_MODEL else MAX_FORWARD_MPS),
                           low_speed=min(SETTINGS.forward_ceiling_mps, MAX_FORWARD_MPS),
                           follow_distance=ARRIVAL_DISTANCE_M, edge=bool(EDGE_MODEL),
                           trial_seconds=LOCAL_TRIAL_SECONDS, trial_speed=LOCAL_TRIAL_FORWARD_MPS)


@app.post('/detection')
def detection():
    global start_generation
    data = request.get_json(silent=True) or {}
    if not isinstance(data, dict) or type(data.get('enabled')) is not bool:
        return {'error': 'invalid request'}, 400
    with motion_lock, lock:
        if passage.id or teleop.token:
            return {'error': '请先停止当前控制任务'}, 409
        if follow['unlocked'] and not data['enabled']:
            return {'error': '请先点击停止不认主跟随'}, 409
        if state['enabled'] != data['enabled']:
            state.update(enabled=data['enabled'], ids=[], frame=None)
            state['generation'] += 1
            state['status'] = '正在启动识别' if data['enabled'] else '识别已关闭'
        if not data['enabled']:
            observations.clear()
            stop_follow('已停止：识别关闭')
            start_generation += 1
            observations_changed.notify_all()
    return {'ok': True}


@app.post('/follow')
def set_follow():
    global start_generation, arm_id
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or 'target' not in data:
        return {'error': '请选择人物编号'}, 400
    target = data['target']
    if target is not None and target not in AUTO_TARGETS and (type(target) is not int or target < 1):
        return {'error': '人物编号无效'}, 400
    trial = data.get('local_trial', False)
    if type(trial) is not bool:
        return {'error': '试跑参数无效'}, 400
    owner = request.headers.get('X-Follow-Page', '')
    seq = data.get('seq')
    with motion_lock:
        if target is None:
            with lock:
                start_generation += 1
                teleop.stop(time.monotonic(), '人工停止')
                if lab_active():
                    lab_run.end(passage, time.monotonic(), '人工停止')
                passage.stop(time.monotonic(), '人工停止')
                patrol_cancel()
                search.begin(None, '')
                if len(owner) == 36 and type(seq) is int:
                    page_actions[owner] = max(seq, page_actions.get(owner, 0))
                session.stop(time.monotonic())
            try:
                actuator_request('POST', '/stop', {})
            except (OSError, HTTPException, ValueError, RuntimeError):
                return {'error': '会话已取消，底盘停止确认暂未收到'}, 503
            return session.snapshot()
        with lock:
            now = time.monotonic()
            if VIEW_ONLY or shutting_down:
                return {'error': '当前不能启动跟随'}, 409
            if len(owner) != 36 or type(seq) is not int:
                return {'error': '请刷新控制页面'}, 400
            key = (owner, seq)
            cached = request_cache.get(key)
            if cached is not None:
                if (cached['generation'] == start_generation and cached['payload'] == data
                        and cached['session_id'] == follow['session_id'] and session.armed):
                    return session.snapshot()
                return {'error': '此启动请求已取消或参数已改变'}, 409
            if seq <= page_actions.get(owner, 0):
                return {'error': '启动请求已过期'}, 409
            snapshot = data.get('start_status')
            if not (isinstance(snapshot, list) and len(snapshot) == 3
                    and snapshot[0] == BOOT_MARKER and snapshot[2] == start_generation
                    and type(snapshot[1]) in (int, float) and now - 2.5 <= snapshot[1] <= now):
                return {'error': '页面状态已更新，请等待刷新后重试'}, 409
            if session.armed or passage.id or teleop.token:
                return {'error': '请先停止当前任务'}, 409
            if not state['enabled'] or not health_view(now)['ready']:
                return {'error': '请等待识别和底盘就绪'}, 503
            if target not in AUTO_TARGETS and target not in state['ids']:
                return {'error': '所选人物编号已失效，请重新选择'}, 409
            page_actions[owner] = seq
        try:
            response = actuator_request('POST', '/arm', {})
            arm_id = response.get('arm_id')
            if not arm_id:
                raise RuntimeError('执行器版本不匹配，请同步部署控制服务和执行器')
        except (OSError, HTTPException, ValueError, RuntimeError) as exc:
            return {'error': str(exc)}, 503
        with lock:
            session.start(target, time.monotonic(), LOCAL_TRIAL_SECONDS if trial else None)
            request_cache[key] = dict(generation=start_generation, payload=data, session_id=follow['session_id'])
            while len(request_cache) > 256:
                del request_cache[next(iter(request_cache))]
            return session.snapshot()


@app.post('/shutdown')
def shutdown_host():
    global start_generation, shutting_down
    data = request.get_json(silent=True) or {}
    if (not isinstance(data, dict) or data.get('confirm') != 'shutdown-host'
            or data.get('boot_id') != BOOT_MARKER):
        return {'error': '请确认关闭车载主机'}, 400
    if not EDGE_MODEL or VIEW_ONLY:
        return {'error': '仅车端控制入口可关闭主机'}, 409
    audit = logging.getLogger('follow.shutdown')
    try:
        key = SHUTDOWN_KEY_FILE.read_bytes().strip()
    except OSError:
        audit.warning('shutdown denied: operator credential unavailable')
        return {'error': '请先配置车端关机授权码'}, 503
    supplied = data.get('operator_key')
    if len(key) < 32 or not isinstance(supplied, str) or not secrets.compare_digest(key, supplied.encode('utf-8', 'replace')):
        audit.warning('shutdown denied: invalid operator credential')
        return {'error': '关机授权码无效'}, 403
    audit.warning('shutdown authorized: requesting stop')
    with motion_lock:
        with lock:
            if shutting_down:
                return {'error': '关机已在进行中'}, 409
            shutting_down = True
            teleop.stop(time.monotonic(), '准备关闭车载主机')
            if lab_active():
                lab_run.end(passage, time.monotonic(), '准备关闭车载主机')
            passage.stop(time.monotonic(), '准备关闭车载主机')
            patrol_cancel()
            search.begin(None, '')
            start_generation += 1
            session.stop(time.monotonic(), '准备关闭车载主机')
        try:
            actuator_request('POST', '/stop', {})
            deadline = time.monotonic() + 2
            stopped_since = None
            while time.monotonic() < deadline:
                health = actuator_request('GET', '/health')
                sent, odom = health.get('sent', {}), health.get('odometry')
                stopped = (not health.get('active') and sent.get('forward_mps') == 0
                           and sent.get('turn_rad_s') == 0 and odom and odom['age_s'] < .5
                           and abs(odom['forward_mps']) < .01 and abs(odom['turn_rad_s']) < .02)
                if stopped:
                    sample_at = odom['at']
                    if stopped_since is None or sample_at < stopped_since:
                        stopped_since = sample_at
                    if sample_at - stopped_since >= .3:
                        break
                else:
                    stopped_since = None
                time.sleep(.05)
            else:
                raise RuntimeError('未确认底盘持续零速度，未执行关机')
            audit.warning('shutdown approved: stationary, requesting poweroff')
            subprocess.run(['sudo', '-n', 'systemctl', 'poweroff'], check=True, timeout=3)
        except (OSError, HTTPException, ValueError, KeyError, TypeError, RuntimeError, subprocess.SubprocessError) as exc:
            audit.warning('shutdown aborted: %s', exc)
            with lock:
                shutting_down = False
            return {'error': str(exc)}, 503
    return {'ok': True, 'message': '车载主机正在关闭，电池总开关仍需手动关闭'}


@app.post('/heartbeat')
def heartbeat():
    global last_page_heartbeat
    with lock:
        now = time.monotonic()
        if EDGE_MODEL:
            owner = request.headers.get('X-Follow-Page', '')
            if len(owner) != 36:
                return {'error': '请刷新跟随页面'}, 400
            for page, sent_at in list(page_heartbeats.items()):
                if now - sent_at > 60:
                    del page_heartbeats[page]
            page_heartbeats[owner] = now
        else:
            last_page_heartbeat = now
    return {'ok': True}


@app.get('/healthz')
def healthz():
    with lock:
        now = time.monotonic()
        return {'backend': 'robot' if EDGE_MODEL else 'wsl', 'view_only': VIEW_ONLY,
                'version': VERSION, 'image_age_s': now - observation_time if observation_time else None,
                'detection_enabled': state['enabled'],
                'inference_age_s': now - performance[-1][0] if performance else None,
                'control_age_s': now - state.get('control_tick_at', 0),
                'idle': not session.armed and not passage.id and not teleop.token,
                'session_id': ('teleop' if teleop.token else passage.id or follow['session_id'])}


@app.get('/status')
def status():
    with lock:
        now = time.monotonic()
        age = now - observation_time
        fresh = age <= FRAME_TIMEOUT
        sensors = observation_sensors if fresh else None
        distances = {str(key): round(obs.lidar_distance_m - (SETTINGS.camera_to_front_m or 0), 3)
                     for key, obs in observations.items() if fresh and obs.lidar_distance_m is not None}
        view = session.snapshot()
        view['local_trial_seconds'] = round(max(0, session.deadline - now), 1) if session.deadline else None
        measurements = [item for item in performance if now - item[0] <= 30]
        latencies = sorted(item[1] * 1000 for item in control_performance if now - item[0] <= 30)
        fps = ((len(measurements) - 1) / max(.001, measurements[-1][0] - measurements[0][0])) if len(measurements) > 1 else 0
        return jsonify(status=state['status'], enabled=state['enabled'],
                       ids=sorted(state['ids']) if age <= DISPLAY_RESULT_TIMEOUT else [], follow=view,
                       distances_m=distances, sensors={'aligned': bool(sensors and sensors.has_depth),
                           'lidar': fresh_lidar(sensors, now) is not None,
                           'image_age_s': age if observation_time else None,
                           'lidar_age_s': now - sensors.lidar.at if sensors and sensors.lidar else None,
                           'trial_block_reason': None},
                       control_ready=health_view(now)['ready'], control_error=control_link['error'],
                       battery_voltage=control_link.get('battery_voltage'), battery=control_link.get('battery', {}),
                       actuator={'sent': control_link.get('sent'), 'odometry': health_view(now).get('odometry')},
                       video=state['frame'] is not None, view_only=VIEW_ONLY,
                       backend='robot' if EDGE_MODEL else 'wsl', detect_ms=state['detect_ms'], version=VERSION,
                       teleop={'active': bool(teleop.token), 'reason': teleop.reason},
                       passage=passage.status(now), passage_commissioned=PASSAGE_COMMISSIONED,
                       lab_mission=lab_status(now),
                       search=search.status() if search.active(passage.id) else None,
                       search_available=gpu_supports_search and now-passage.heartbeat <= 2,
                       search_commissioned=SEARCH_COMMISSIONED, patrol=patrol.status() if patrol else None,
                       last_patrol=completed_patrol,
                       performance={'fps': round(fps, 2), 'latency_p95_ms': round(latencies[min(len(latencies)-1, int(len(latencies)*.95))], 1) if latencies else None,
                                    'control_jitter_ms': state.get('control_jitter_ms'),
                                    'capture_fetch_ms': state.get('capture_fetch_ms'), 'capture_age_ms': state.get('capture_age_ms'),
                                    'worker_start_age_ms': state.get('worker_start_age_ms'), 'worker_end_age_ms': state.get('worker_end_age_ms'),
                                    'latency_basis': 'camera receive to control bridge acknowledgement'},
                       reid=state.get('reid', {}), calibration={'geometry': SETTINGS.geometry_verified,
                           'braking': SETTINGS.braking_verified, 'basis': '原厂模型，安装位置未改动'},
                       events=list(session.events)[-10:], start_status=[BOOT_MARKER, now, start_generation])


@app.post('/passage/start')
@app.post('/search/start')
def start_passage():
    global arm_id, start_generation, patrol, completed_patrol
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        return {'error': '任务无效'}, 400
    finding = request.path == '/search/start'
    task = data.get('query' if finding else 'task')
    execute = data.get('execute', False) if finding else data.get('execute')
    if not isinstance(task, str) or not 1 <= len(task.strip()) <= 300 or type(execute) is not bool:
        return {'error': '请输入 1～300 字的任务'}, 400
    with motion_lock:
        with lock:
            now = time.monotonic()
            mark = data.get('start_status')
            if not (isinstance(mark, list) and len(mark) == 3 and mark[0] == BOOT_MARKER
                    and mark[2] == start_generation and type(mark[1]) in (float, int) and now-2.5 <= mark[1] <= now):
                return {'error': '页面状态已更新'}, 409
            if not EDGE_MODEL or VIEW_ONLY or shutting_down or session.armed or passage.id or teleop.token:
                return {'error': '请先停止已有会话'}, 409
            if finding and (not gpu_supports_search or (execute and (not SEARCH_COMMISSIONED or not state['enabled']))):
                return {'error': '需要在线找物服务；巡搜另需人物识别和实车停车验收'}, 409
            if execute and not (PASSAGE_COMMISSIONED and health_view(now)['ready']):
                return {'error': '实车停车验收或底盘就绪检查尚未通过'}, 409
        try:
            if finding and execute:
                if not room_bridge('state')['pose']:
                    return {'error':'请先载入房间地图并确认定位'}, 409
                grid = load_grid()
            lease = actuator_request('POST', '/arm', {})['arm_id'] if execute else None
            with lock:
                passage.start(task.strip(), execute, time.monotonic())
                search.begin(passage.id if finding else None, task.strip() if finding else '')
                if finding and execute:
                    completed_patrol=None
                    patrol = Patrol(grid,passage.id,nav_client)
                arm_id = lease
                start_generation += 1
                return passage.status(time.monotonic())
        except (KeyError, ValueError, RuntimeError, HTTPException, OSError) as exc:
            if execute:
                try:
                    actuator_request('POST','/stop',{})
                except (OSError,RuntimeError,ValueError,HTTPException):
                    pass
            return {'error': str(exc)}, 409


@app.get('/passage/observation')
def passage_observation():
    with lock:
        if lab_active():
            return lab_run.job or ({'error': '等待新的补图候选'}, 409)
        if passage.id and passage.id == brake_trial_id:
            return {'error': '现场短测由车端控制'}, 409
        try:
            frame = passage.observe(time.monotonic())
            if search.active(passage.id):
                if patrol and not patrol.observing(time.monotonic()):
                    return {'error':'等待停稳观察'}, 409
                frame['kind'] = 'search'
                frame['static_search'] = not passage.execute
                frame['accepted_interpretation'] = search.accepted_interpretation
                if not search.issue(frame, latest_search_sensors):
                    return {'error': '等待选择候选'}, 409
            return frame
        except ValueError as exc:
            return {'error': str(exc)}, 503


@app.post('/passage/<operation>')
def passage_worker(operation):
    global gpu_supports_search, gpu_supports_lab
    if operation not in ('heartbeat', 'decision', 'matches', 'waypoint'):
        return {}, 404
    try:
        key = GPU_KEY_FILE.read_bytes().strip()
    except OSError:
        return {'error': '电脑凭据未配置'}, 503
    if len(key) < 32 or not secrets.compare_digest(key, request.headers.get('X-GPU-Key', '').encode()):
        return {'error': '电脑身份校验失败'}, 403
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or not isinstance(data.get('worker'), str) or len(data['worker']) != 32:
        return {'error': '电脑会话无效'}, 400
    with lock:
        now = time.monotonic()
        if operation == 'heartbeat':
            gpu_supports_lab = data.get('supports_lab') is True
            if lab_active() and (not gpu_supports_lab or passage.worker != data['worker']
                                 or now - passage.heartbeat > passage.link_timeout):
                lab_run.end(passage, now, '补图服务连接中断，请重新启动')
            passage.beat(data['worker'], now)
            gpu_supports_search = data.get('supports_search') is True
            rtt = data.get('reply_ms')
            if type(rtt) in (int, float) and 0 <= rtt < 60000:
                passage.reply_ms = round(rtt, 1)
        elif operation == 'waypoint' or lab_active():
            if operation != 'waypoint' or not lab_active():
                return {'error': '补图会话只接收当前候选编号'}, 409
            try:
                lab_run.accept(passage, data, now)
            except ValueError as exc:
                return {'error': str(exc)}, 409
        elif passage.id and passage.id == brake_trial_id:
            return {'error': '现场短测不接受模型指令'}, 409
        elif operation == 'matches':
            if (not search.active(passage.id) or passage.id != data.get('session_id')
                    or passage.worker != data['worker'] or now-passage.heartbeat > passage.link_timeout):
                return {'error': '找物会话已失效'}, 409
            try:
                interpretation = data.get('interpretation', '')
                if passage.execute and interpretation:
                    raise ValueError('巡搜仅接受原描述的结果')
                search.apply(data.get('observation_id'), data.get('boxes'), now,
                             data.get('inference_ok') is True, interpretation)
            except ValueError as exc:
                return {'error': str(exc)}, 409
        elif search.active(passage.id):
            return {'error': '找物结果不能作为通行动作'}, 409
        else:
            try:
                passage.decide(data, now)
            except (ValueError, TypeError) as exc:
                return {'error': str(exc)}, 409
        return {'session_id': passage.id, 'reason': passage.reason, 'latency': passage.latency,
                'static_search': (search.active(passage.id) or lab_active()) and not passage.execute}


@app.get('/search/photo/<session_id>/<observation_id>')
def search_photo(session_id, observation_id):
    with lock:
        if not search.active(passage.id) or session_id != passage.id or observation_id not in search.photos:
            return '', 404
        photo = search.photos[observation_id]
    return Response(base64.b64decode(photo), mimetype='image/jpeg')


@app.post('/search/select')
def select_search_object():
    data = request.get_json(silent=True)
    with lock:
        if not isinstance(data, dict) or not search.active(passage.id) or passage.id != data.get('session_id'):
            return {'error': '找物会话已失效'}, 409
        try:
            search.select(data.get('observation_id'), data.get('index'), time.monotonic())
        except ValueError as exc:
            return {'error': str(exc)}, 409
        return search.status()


@app.post('/search/remember')
def remember_search():
    data = request.get_json(silent=True)
    with lock:
        if (not EDGE_MODEL or VIEW_ONLY or not isinstance(data, dict)
                or not search.active(passage.id) or passage.execute or shutting_down
                or data.get('session_id') != passage.id or data.get('observation_id') != search.last_id):
            return {'error': '请在当前静止找物画面中记录'}, 409
        sample = search.issued.get(search.last_id)
        now = time.monotonic()
        if (search.phase != 'confirmed' or not search.anchor or search.distance is None
                or not sample or sample.sensors is None or sample.at != search.last_at
                or not 0 <= now - sample.at <= 3 or now - passage.heartbeat > passage.link_timeout):
            return {'error': '等待新画面确认目标与距离'}, 409
        payload = dict(stamp=search.last_id, label=search.accepted_interpretation or search.query,
                       source=search.source, offset=target_offset(search, sample.sensors))
    # The ROS bridge resolves TF at exposure time. Never hold the control lock for I/O.
    try:
        return room_bridge('remember', payload)
    except (OSError, ValueError, RuntimeError, HTTPException) as exc:
        return {'error': str(exc)}, 409


@app.post('/search/refine')
def refine_search():
    global start_generation, patrol
    data = request.get_json(silent=True)
    with motion_lock, lock:
        if (not isinstance(data, dict) or not search.active(passage.id)
                or (passage.execute and search.phase != 'ambiguous')
                or data.get('session_id') != passage.id):
            return {'error': '当前无法修改描述'}, 409
        query = data.get('query')
        if not isinstance(query, str) or not 1 <= len(query.strip()) <= 300:
            return {'error': '请输入有效物体描述'}, 400
        now = time.monotonic()
        if now-passage.heartbeat > passage.link_timeout:
            return {'error': '等待电脑重连'}, 409
        execute = passage.execute
        grid = patrol.cover.grid if patrol else None
        passage.stop(now, '更新描述')
        patrol_cancel()
        passage.start(query.strip(), execute, now)
        search.begin(passage.id, query.strip())
        if execute and grid:
            patrol = Patrol(grid,passage.id,nav_client)
        start_generation += 1
        return search.status()


def teleop_conflict():
    if not EDGE_MODEL or VIEW_ONLY or shutting_down:
        return '当前控制台仅可观看'
    if session.armed or passage.id:
        return '请先停止当前任务'
    return ''


@app.get('/teleop')
def teleop_page():
    if not EDGE_MODEL:
        return '', 404
    return render_template('teleop.html', video_timeout_ms=round(VIDEO_TIMEOUT * 1000),
                           pull_preview=request.headers.get('X-Wheeltec-Direct') == '1')


def fresh_teleop_frame(frame):
    return bool(frame and frame.get('jpeg') and 0 <= time.monotonic() - frame['captured_at'] <= VIDEO_TIMEOUT)


def teleop_video_frames(period):
    connection = HTTPConnection('127.0.0.1', 18767, timeout=VIDEO_TIMEOUT)
    try:
        yield from preview_frames(connection, period)
    except SENSOR_ERRORS:
        # End the stream on transport faults. EventSource will open a clean connection.
        return
    finally:
        connection.close()

    # Only a bridge without /teleop-frame (404) falls back to the shared capture slot.
    previous = None
    while True:
        with teleop_frame_ready:
            teleop_frame_ready.wait_for(lambda: passage.frame is not previous, timeout=.5)
            previous = passage.frame
        yield previous


def teleop_jpeg(encoded, small):
    """Resize a preview copy without changing the image used for control or recording."""
    jpeg = base64.b64decode(encoded, validate=True)
    if not small and len(jpeg) <= 48 * 1024:
        return jpeg
    from PIL import Image
    output = BytesIO()
    with Image.open(BytesIO(jpeg), formats=['JPEG']) as image:
        if small:
            image.thumbnail((224, 168), Image.Resampling.BILINEAR)
        image.save(output, 'JPEG', quality=40 if small else 58, optimize=True)
    return output.getvalue()


@app.get('/teleop/frames')
def teleop_frames():
    if not EDGE_MODEL:
        return '', 404
    # Old open tabs used fps=60 for native video. Both requests follow the actual camera.
    period = None if request.args.get('fps') in ('30', '60') else EDGE_CAPTURE_PERIOD_S

    # Previously opened pages still subscribe to the low-rate SSE feed until reloaded.
    small = request.args.get('fps') == '10'
    frames = teleop_video_frames(.1 if small else period)

    def events():
        yield b'retry: 150\n\n'
        last_id = None
        for frame in frames:
            if not fresh_teleop_frame(frame) or frame['observation_id'] == last_id:
                yield b': waiting\n\n'
                continue
            jpeg = frame['jpeg']
            if small and len(jpeg) > 8 * 1024:
                jpeg = base64.b64encode(teleop_jpeg(jpeg, True)).decode('ascii')
                if not fresh_teleop_frame(frame):
                    continue
            last_id = frame['observation_id']
            with lock:
                teleop.offered_frame(frame)
            packet = dict(boot=BOOT_MARKER, id=last_id, captured_at=frame['captured_at'], jpeg=jpeg)
            yield b'data: ' + json.dumps(packet, separators=(',', ':')).encode() + b'\n\n'

    response = Response(events(), mimetype='text/event-stream', headers={'X-Accel-Buffering': 'no'})
    response.call_on_close(frames.close)
    return response


def latest_teleop_preview(detail):
    """Deliver one exposure on demand, with no stream backlog on slow wireless links."""
    if not EDGE_MODEL or detail not in ('small', 'normal', 'native'):
        return '', 404
    if request.args.get('boot') != BOOT_MARKER:
        return '', 409
    frames = teleop_video_frames(None if detail == 'native' else EDGE_CAPTURE_PERIOD_S)
    try:
        frame = next(frames, None)
    finally:
        frames.close()
    if not fresh_teleop_frame(frame) or request.args.get('after') == frame['observation_id']:
        return '', 204

    # Keep JPEG processing outside the control lock. The small rendition still
    # identifies the exact RGB exposure that must be acknowledged by the driver.
    jpeg = teleop_jpeg(frame['jpeg'], detail == 'small')
    with lock:
        if not fresh_teleop_frame(frame):
            return '', 204
        teleop.offered_frame(frame)
    # Both gateway paths forward these headers. This is the same monotonic
    # clock as /teleop/state, never the time the HTTP response was written.
    return Response(jpeg, mimetype='image/jpeg', headers={
        'X-Frame-Id': frame['observation_id'],
        'X-Stamp-Ns': str(int(frame['captured_at'] * 1_000_000_000)),
    })


@app.get('/teleop/frame.jpg')
def teleop_frame():
    if 'preview' in request.args:
        return latest_teleop_preview(request.args['preview'])
    with lock:
        frame = passage.frame
        if not fresh_teleop_frame(frame):
            return {'error': '等待车头画面'}, 503
        identifier = frame['observation_id']
        if request.args.get('after') == identifier:
            return '', 204
        teleop.offered_frame(frame)
        jpeg = frame['jpeg']
    return Response(base64.b64decode(jpeg), mimetype='image/jpeg', headers={'X-Frame-Id': identifier})


@app.get('/teleop/state')
def teleop_state():
    recording = recorder.status() if EDGE_MODEL and not VIEW_ONLY else None
    with lock:
        now = time.monotonic()
        health = health_view(now)
        camera = teleop.drive_frame(passage.frame, now)
        reason = teleop_conflict() or drive_unavailable(camera, health, now, starting=True)
        return dict(active=bool(teleop.token), reason=teleop.reason, unavailable=reason, recording=recording,
                    blocked=bool(teleop.token and teleop.blocked), video=teleop.video_status(passage.frame, now),
                    speed_limits=drive_limits(health), battery=health.get('battery'), odometry=health.get('odometry'),
                    trail=teleop.trail.snapshot(request.args.get('track'), request.args.get('offset', 0, type=int)),
                    start_status=[BOOT_MARKER, now, start_generation])


@app.post('/teleop/recording/<action>')
def teleop_recording(action):
    if not EDGE_MODEL or VIEW_ONLY or action not in ('start', 'stop'):
        return '', 404
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        return {'error': '请从遥控驾驶页面操作录像'}, 400
    try:
        if action == 'start':
            if shutting_down:
                return {'error': '车载主机正在关机'}, 409
            recorder.start()
        else:
            recorder.stop(data.get('id'))
    except ValueError as exc:
        return {'error': str(exc)}, 409
    return recorder.status()


@app.get('/teleop/recordings')
def teleop_recordings():
    if not EDGE_MODEL or VIEW_ONLY:
        return '', 404
    return dict(clips=recorder.clips())


@app.get('/teleop/recordings/<name>')
def teleop_download(name):
    if not EDGE_MODEL or VIEW_ONLY or not recorder.available(name):
        return '', 404
    return send_from_directory(recorder.directory, name, as_attachment=True, mimetype='video/mp4')


@app.post('/teleop/start')
def start_teleop():
    global arm_id, start_generation
    data = request.get_json(silent=True)
    mark = data.get('start_status') if isinstance(data, dict) else None
    with motion_lock:
        with lock:
            now = time.monotonic()
            if not (isinstance(mark, list) and len(mark) == 3 and mark[0] == BOOT_MARKER
                    and type(mark[1]) in (int, float) and now-2.5 <= mark[1] <= now and mark[2] == start_generation):
                return {'error': '页面状态已更新，请重新接管'}, 409
            reason = teleop_conflict()
            if reason or teleop.token:
                return {'error': reason or '已有页面接管遥控'}, 409
        try:
            health = actuator_request('GET', '/health')
            received = time.monotonic()
            view = dict(health, ready=bool(health.get('ok')))
            with lock:
                now = time.monotonic()
                reason = drive_unavailable(teleop.drive_frame(passage.frame, now), view, now, starting=True)
                if reason:
                    return {'error': reason}, 409
                odom = view['odometry']
                if health.get('active') or abs(odom['forward_mps']) > .01 or abs(odom['turn_rad_s']) > .02:
                    return {'error': '请先等底盘停稳'}, 409
            lease = actuator_request('POST', '/arm', {'mode': 'teleop'})['arm_id']
        except (OSError, HTTPException, KeyError, ValueError, RuntimeError) as exc:
            return {'error': str(exc)}, 503
        with lock:
            if health['bridge_time'] >= control_link.get('bridge_time', 0):
                control_link.update(view, health_at=received, error='')
            arm_id = lease
            start_generation += 1
            teleop.trail.observe(odom)
            token = teleop.start(time.monotonic())
            health_wake.set()
            return {'token': token}


@app.post('/teleop/input')
def teleop_input():
    global pending_command
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        return {'error': '遥控指令无效'}, 400
    with motion_lock:
        with lock:
            previous = teleop.axes
            now = time.monotonic()
            try:
                teleop.input(data, now)
            except ValueError as exc:
                return {'error': str(exc)}, 409
            released = any(previous) and not any(teleop.axes)
            if previous != teleop.axes:
                pending_command = None
                if not released:
                    # Latch an unsafe key-down even if a fresh image arrives before the next tick.
                    teleop.velocity(passage.frame, health_view(now), now)
                    control_wake.set()
        if released:
            try:
                actuator_request('POST', '/command', {'active': False})
            except (OSError, HTTPException, ValueError, RuntimeError):
                return {'error': '已松键，等待底盘停车确认'}, 503
    return {'ok': True}


@app.post('/teleop/end')
def end_teleop():
    global start_generation
    data = request.get_json(silent=True)
    with motion_lock:
        with lock:
            if not isinstance(data, dict) or not teleop.token or data.get('token') != teleop.token:
                return {'error': '遥控权已失效'}, 409
            teleop.stop(time.monotonic(), '已结束遥控')
            start_generation += 1
        try:
            actuator_request('POST', '/stop', {})
        except (OSError, HTTPException, ValueError, RuntimeError):
            return {'error': '已结束遥控，等待底盘停车确认'}, 503
    return {'ok': True}


@app.post('/teleop/trail/reset')
def reset_teleop_trail():
    data = request.get_json(silent=True)
    with lock:
        if (not isinstance(data, dict) or data.get('track') != teleop.trail.id or teleop.token
                or time.monotonic() < teleop.tail_until):
            return {'error': '请结束遥控并等底盘停稳后新建轨迹'}, 409
        teleop.trail = OdomTrail()
    return {'ok': True}


@app.get('/room')
def room_page():
    return render_template('room.html') if EDGE_MODEL else ('',404)


@app.route('/room/<operation>', methods=['GET','POST'])
def room_maps(operation):
    if not EDGE_MODEL or VIEW_ONLY:
        return {'error':'仅车端提供房间地图'}, 409
    try:
        if request.method=='GET' and operation in ('map','state','sightings'):
            return room_bridge(operation)
        if request.method == 'POST' and operation == 'forget':
            data = request.get_json(silent=True)
            if not isinstance(data, dict):
                return {'error': '记录请求无效'}, 400
            return room_bridge('forget', dict(revision=data.get('revision'), id=data.get('id')))
        if request.method=='POST' and operation in ('mapping','save','localize','initial','idle'):
            with motion_lock:
                with lock:
                    if session.armed or passage.id or teleop.token or shutting_down:
                        return {'error':'请先停止当前任务'},409
                data = request.get_json(silent=True) or {}
                if not isinstance(data, dict):
                    return {'error': '地图请求无效'}, 400
                if operation == 'mapping' and data.get('reuse') is True and room_bridge('state')['mode'] == 'mapping':
                    return {'mode': 'mapping'}
                return room_bridge(operation, data, 15)
        return {},404
    except (OSError,ValueError,RuntimeError) as exc:
        return {'error':str(exc)},409


def lab_sensor_data(path):
    if path not in ('/scan', '/mapping_cloud'):
        raise ValueError('未知传感器数据')
    connection = HTTPConnection('127.0.0.1', 18767, timeout=0.8)
    try:
        connection.request('GET', path)
        response = connection.getresponse()
        data = json.loads(response.read(256_000))
        if response.status != 200:
            raise RuntimeError(data.get('error', '传感器桥暂不可用'))
        return data
    finally:
        connection.close()


def lab_active():
    return lab_run is not None and lab_run.active(passage)


def lab_status(now):
    result = lab_run.status(passage, now) if lab_run else dict(active=False, stage='idle', reason='待机')
    return dict(result, available=gpu_supports_lab and now - passage.heartbeat <= 2.,
                trial_clearance_m=TRIAL_BODY_CLEARANCE_M,
                commissioned=PASSAGE_COMMISSIONED, busy=bool(shutting_down or session.armed or passage.id
                                                              or teleop.token or VIEW_ONLY))


def lab_scene(blocked):
    snapshot = room_bridge('map', timeout=.65)
    requested = time.monotonic()
    return scene_from(snapshot, lab_sensor_data('/scan'), blocked, requested)


def advance_lab(run):
    # Never hold the control lock over HTTP, graph search, image encoding or Nav2.
    try:
        scene = lab_scene(run.blocked)
    except (OSError, HTTPException, RuntimeError, ValueError) as exc:
        with lock:
            if run.active(passage):
                run.stable_since = None
                if run.stage == 'drive':
                    run.end(passage, time.monotonic(), '补图定位或扫描丢失')
                elif run.stage == 'prepare':
                    run.reason = str(exc)
        return
    with lock:
        now = time.monotonic()
        if not run.active(passage):
            return
        run.update(scene, now)
        if run.stage not in ('prepare', 'plan') or run.guard(now) or run.still_since is None or now - run.still_since < .3:
            return
        if run.stage == 'prepare':
            veto = passage.limit('forward', now, 0.)[1]
            run.reason = veto or '核对连续定位和车头画面'
            if (run.stable_since is None or now - run.stable_since < (.5 if not run.execute else 2.)
                    or not 0 <= now - (passage.frame or {}).get('captured_at', 0.) < .35
                    or veto):
                return
            visited = run.visited + run.avoided
            inspected = list(run.inspected)
            goal = None
        elif run.stage == 'plan' and scene.at > run.since:
            if not run.same_origin(scene):
                run.end(passage, now, '地图或起点已变化，需重新选路')
                return
            if run.pending_path is not None:
                if scene.at > run.planned_at and not passage.limit('forward', now, 0.)[1]:
                    run.install(passage, scene, run.pending_path, now)
                return
            goal = run.goal['xy']
        else:
            return
    if goal is not None:
        path = nav_path(run.planning_scene(scene), goal)
        with lock:
            if run.active(passage) and run.stage == 'plan':
                run.pending_path, run.planned_at = path, time.monotonic()
        return
    options, review, rejected = candidates(scene, run.bounds, run.blocked, visited, inspected)
    picture = map_picture(scene, options)
    with lock:
        now = time.monotonic()
        if (run.active(passage) and run.stage == 'prepare' and run.still_since is not None
                and now - run.still_since >= .3 and now - scene.at < 1.5
                and 0 <= now - (passage.frame or {}).get('captured_at', 0.) < .35):
            run.rank(passage, scene, options, picture, review, rejected, now)


def lab_worker():
    while True:
        with lock:
            run = lab_run if lab_active() else None
        if run:
            try:
                advance_lab(run)
            except Exception as exc:
                logging.getLogger(__name__).exception('Survey failed')
                with lock:
                    if run.active(passage):
                        reason = str(exc) if isinstance(exc, ValueError) else '车端补图规划失败'
                        run.end(passage, time.monotonic(), reason)
        time.sleep(.06 if run else .2)


@app.post('/lab/mission')
def start_lab():
    global lab_run, arm_id, start_generation
    data = request.get_json(silent=True)
    if not isinstance(data, dict) or set(data) - {'revision', 'execute', 'bounds', 'blocked', 'start_status'}:
        return {'error': '补图参数无效'}, 400
    execute, revision = data.get('execute', False), data.get('revision')
    bounds, blocked = data.get('bounds'), data.get('blocked', [])
    if (type(execute) is not bool or not isinstance(revision, str) or not revision
            or not isinstance(blocked, list) or len(blocked) > 12):
        return {'error': '补图任务或地图无效'}, 400
    for box in blocked + ([] if bounds is None else [bounds]):
        if (not isinstance(box, list) or len(box) != 4
                or not all(type(v) in (int, float) and -10000 <= v <= 10000 for v in box)
                or box[0] >= box[2] or box[1] >= box[3]):
            return {'error': '补图范围或禁入框无效'}, 400
    with motion_lock:
        with lock:
            now = time.monotonic()
            mark = data.get('start_status')
            if not (isinstance(mark, list) and len(mark) == 3 and mark[0] == BOOT_MARKER
                    and mark[2] == start_generation and type(mark[1]) in (float, int) and now-2.5 <= mark[1] <= now):
                return {'error': '页面状态已更新'}, 409
            status = lab_status(now)
            if not EDGE_MODEL or status['busy'] or not status['available']:
                return {'error': '请先停止已有会话，并等待电脑补图服务上线'}, 409
            if execute:
                if not PASSAGE_COMMISSIONED:
                    return {'error': '实车停车验收未通过，仅允许静止联调'}, 409
                health = health_view(now)
                if (not health['ready'] or not stationary(health) or perception_fault(now)
                        or passage.limit('forward', now, 0.)[1]):
                    return {'error': '等待停稳、相机和雷达就绪'}, 409
        try:
            lease = actuator_request('POST', '/arm', {})['arm_id'] if execute else None
            with lock:
                now = time.monotonic()
                passage.start('3090 自主补图', execute, now)
                search.begin(None, '')
                lab_run = LabMission(passage, revision, bounds, blocked, now)
                arm_id = lease
                start_generation += 1
                health_wake.set()
                return lab_status(now)
        except (ValueError, RuntimeError, KeyError, HTTPException, OSError) as exc:
            if execute:
                actuator_request('POST', '/stop', {})
            return {'error': str(exc)}, 409


@app.get('/lab')
def lab_page():
    return render_template('lab_mapper.html') if EDGE_MODEL else ('', 404)


@app.route('/lab/<operation>', methods=['GET', 'POST'])
def lab_api(operation):
    if not EDGE_MODEL:
        return {'error': '仅车端提供实验室采集'}, 404
    if request.method == 'GET':
        try:
            if operation == 'scan':
                return lab_sensor_data('/scan')
            if operation == 'cloud':
                return lab_sensor_data('/mapping_cloud')
            if operation == 'map':
                return room_bridge('map')
            if operation == 'model':
                return room_bridge('model')
            return {}, 404
        except (OSError, HTTPException, ValueError, RuntimeError, TypeError) as exc:
            return {'error': str(exc)}, 409

    if VIEW_ONLY:
        return {'error': '当前控制台为只读模式'}, 409
    data = request.get_json(silent=True) or {}
    try:
        if operation in ('start', 'stop'):
            with motion_lock:
                with lock:
                    if session.armed or passage.id or teleop.token or shutting_down:
                        return {'error': '请先停止当前任务'}, 409
                return room_bridge('mapping' if operation == 'start' else 'idle', {}, 15)
        if operation == 'model':
            return room_bridge('model', data, 15)
        if operation == 'export':
            result = room_bridge('export', data, 20)
            return Response(
                result['xml'], mimetype='application/xml',
                headers={'Content-Disposition': 'attachment; filename="lab_environment.xml"',
                         'X-Lab-Wall-Count': str(result.get('wall_count', 0)),
                         'X-Lab-Cloud-Count': str(result.get('cloud_count', 0))},
            )
        return {}, 404
    except (OSError, HTTPException, ValueError, RuntimeError, TypeError, KeyError) as exc:
        return {'error': str(exc)}, 409


@app.get('/video')
def video():
    def frames():
        previous = None
        while True:
            with lock:
                frame = state['frame']
            if frame is not None and frame is not previous:
                yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + frame + b'\r\n'
                previous = frame
            time.sleep(0.04)
    return Response(frames(), mimetype='multipart/x-mixed-replace; boundary=frame')


@app.get('/preview.jpg')
def preview():
    with lock:
        frame = state['frame']
    return Response(frame, mimetype='image/jpeg') if frame is not None else ('', 503)


@app.get('/camera/color.mjpg')
def camera_color_stream():
    if not EDGE_MODEL:
        return {'error': '需要车端相机'}, 503
    connection = HTTPConnection('127.0.0.1', 18767, timeout=2)
    try:
        connection.request('GET', '/color.mjpg')
        upstream = connection.getresponse()
        if upstream.status != 200:
            raise OSError('相机未就绪')
    except (OSError, HTTPException):
        connection.close()
        return {'error': '相机视频流不可用'}, 503

    def chunks():
        try:
            while data := upstream.read1(65536):
                yield data
        except (OSError, HTTPException):
            return
        finally:
            upstream.close()
            connection.close()

    return Response(chunks(), content_type='multipart/x-mixed-replace; boundary=color')


@app.post('/objects/detect')
def detect_floor_objects():
    """Read one original camera JPEG without occupying the motion control loop."""
    global floor_detector
    if not EDGE_MODEL:
        return {'error': '需要连接车端相机'}, 503
    if not floor_detector_lock.acquire(blocking=False):
        return {'error': '上一张画面正在识别'}, 429
    try:
        from PIL import Image

        if floor_detector is None:
            from edge_detector import FloorObjectDetector
            floor_detector = FloorObjectDetector(RESOURCE_ROOT / 'models/yolo26n-crumpled-paper/best.onnx')
        with lock:
            frame = passage.frame
            if not frame or time.monotonic() - frame['captured_at'] > FRAME_TIMEOUT or not frame.get('jpeg'):
                return {'error': '正在等待新的相机画面'}, 503
            jpeg, observation_id = frame['jpeg'], frame['observation_id']
        with Image.open(BytesIO(base64.b64decode(jpeg))) as photo:
            started = time.monotonic()
            objects = floor_detector.detect(photo)
            return jsonify(model='yolo26n-crumpled-paper', observation_id=observation_id, jpeg=jpeg,
                           width=photo.width, height=photo.height, detections=objects,
                           inference_ms=round((time.monotonic() - started) * 1000, 1))
    except Exception:
        app.logger.exception('Object snapshot inference failed')
        return {'error': '物品识别失败，请检查车端模型与相机'}, 503
    finally:
        floor_detector_lock.release()


if __name__ == '__main__':
    # Control transitions may be logged while holding the state lock.
    # Keep journal writes off the planner thread.
    records = SimpleQueue()
    listener = QueueListener(records, logging.StreamHandler())
    for name in ('follow.events', __name__):
        logger = logging.getLogger(name)
        logger.addHandler(QueueHandler(records))
        logger.propagate = False
    listener.start()
    threading.Thread(target=refresh_clearance, daemon=True).start()
    threading.Thread(target=capture, daemon=True).start()
    threading.Thread(target=worker, daemon=True).start()
    threading.Thread(target=refresh_health, daemon=True).start()
    if not VIEW_ONLY:
        threading.Thread(target=command_sender, daemon=True).start()
        if EDGE_MODEL and hasattr(socket, 'SO_PEERCRED'):
            threading.Thread(target=listen_brake_trial, daemon=True).start()
    threading.Thread(target=control_loop, daemon=True).start()
    if EDGE_MODEL and not VIEW_ONLY:
        threading.Thread(target=lab_worker, daemon=True).start()
    app.run(host='127.0.0.1', port=VIEWER_PORT, threaded=True)
