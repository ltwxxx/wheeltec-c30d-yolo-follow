"""Vehicle-owned SLAM survey. Only a waypoint ID crosses the GPU trust boundary."""

import base64
from collections import deque
from dataclasses import dataclass, replace
from io import BytesIO
import json
import math
import secrets
import subprocess

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage

from lab_exploration import (PREFERRED_SPACING_M, bounds_mask, decode_grid, propose,
                             scan_overlay, survey_wall_margin)
from multimodal import MAX_SCAN_AGE
from room_grid import RoomGrid, required_spacing


MAX_STOPS = 3
MAX_ROUTE_M = 12.
MAX_SESSION_S = 600.
# Only a stationary, unarmed survey may wait for a cold 8B model load.
# Neither the link timeout nor the sensor freshness limit changes.
RANK_TIMEOUT_S = 85.


@dataclass
class Scene:
    snapshot: dict
    grid: RoomGrid
    masked: RoomGrid
    pose: list
    hits: np.ndarray
    stamp: int
    at: float

    @property
    def extra(self):
        return survey_wall_margin(self.grid.res)

    def clear(self, start, end):
        return self.masked.safe_segment(start, end, extra_m=self.extra)


def scene_from(snapshot, scan, blocked, requested_at):
    if snapshot.get('mode') != 'mapping' or not snapshot.get('revision'):
        raise ValueError('等待 SLAM 建图')
    age = scan.get('scan_age')
    if (type(age) not in (float, int) or not 0 <= age <= MAX_SCAN_AGE
            or type(scan.get('stamp')) is not int or scan['stamp'] <= 0):
        raise ValueError('补图扫描过期')
    grid = decode_grid(snapshot)
    pose, hits, _ = scan_overlay(grid, scan)
    occupied = hits.copy()
    for box in blocked:
        occupied |= bounds_mask(grid, box)
    masked = RoomGrid(np.where(occupied, 100, grid.cells), grid.res, grid.origin)
    return Scene(snapshot, grid, masked, pose, hits, scan['stamp'], requested_at - age)


def checked_path(scene, path, goal):
    if not isinstance(path, list) or not 1 <= len(path) <= 2048:
        return False
    previous = scene.pose[:2]
    distance = 0.
    for point in path:
        if (not isinstance(point, (tuple, list)) or len(point) != 2
                or not all(type(x) in (int, float) and math.isfinite(x) for x in point)):
            return False
        delta = math.dist(previous, point)
        distance += delta
        if delta > .16 or distance > MAX_ROUTE_M or not scene.clear(previous, point):
            return False
        previous = point
    return math.dist(previous, goal) <= .055


def candidates(scene, bounds, blocked, visited):
    result = propose(scene.grid, scene.pose, scene.hits, bounds, blocked, survey=True)
    eligible = []
    for c in result['candidates']:
        if any(math.dist(c['xy'], old) < .45 for old in visited):
            continue
        points = [scene.grid.world(cell) for cell in c['path']]
        if checked_path(scene, points, c['xy']):
            eligible.append(c)
    return eligible, result['review'], len(result['candidates']) - len(eligible)


def map_picture(scene, options):
    pixels = np.where(scene.masked.cells == 0, 249, np.where(scene.masked.cells < 0, 179, 39))
    img = Image.fromarray(pixels[::-1].astype('uint8')).convert('RGB')
    scale = 640 / max(img.size)
    img = img.resize(tuple(round(a * scale) for a in img.size), Image.Resampling.NEAREST)
    pen = ImageDraw.Draw(img)

    def pixel(cell):
        return (int((cell[0]+.5)*scale), int(img.height-(cell[1]+.5)*scale))

    for c, color in zip(options, ['#007c68', '#4f51c7', '#98427b']):
        points = [pixel(v) for v in c['path']]
        if len(points) > 1:
            pen.line(points, fill=color, width=3)
        x, y = points[-1]
        pen.ellipse((x-10, y-10, x+10, y+10), fill=color)
        pen.text((x-3, y-6), c['id'], fill='white')
    x, y = pixel(scene.grid.cell(scene.pose))
    pen.ellipse((x-6, y-6, x+6, y+6), fill='red')
    data = BytesIO()
    img.save(data, format='PNG')
    return base64.b64encode(data.getvalue()).decode()


def navigation_mask(scene, goal):
    """Prefer the same wide corridors used for ranking, including on the Nav2 leg."""
    grid = scene.masked
    allowed = grid.clear > required_spacing(grid.res) + scene.extra
    start, end = grid.cell(scene.pose)[::-1], grid.cell(goal)[::-1]
    for y, x in (start, end):
        if not (0 <= y < allowed.shape[0] and 0 <= x < allowed.shape[1] and allowed[y, x]):
            return None
    wide = allowed & (grid.clear > PREFERRED_SPACING_M)
    # Endpoints are already checked against the full mandatory margin.
    wide[start] = wide[end] = True
    components, _ = ndimage.label(wide)
    return wide if components[start] == components[end] else allowed


def nav_path(scene, goal):
    grid = scene.masked
    allowed = navigation_mask(scene, goal)
    if allowed is None:
        return []
    mask = np.where(allowed, 0, 100).astype('uint8')
    # Humble NavFn uses round((world - origin) / resolution). Align its nodes
    # to the centres of our occupancy cells without modifying the SLAM map.
    origin = [*grid.world((0, 0)), 0.]
    job = dict(start=scene.pose, goal=goal, shape=list(mask.shape[::-1]), origin=origin,
               resolution=grid.res, cells=base64.b64encode(mask.tobytes()).decode())
    cmd = ['docker', 'exec', '-i', '-e', 'ROS_DOMAIN_ID=68', '-e', 'ROS_LOCALHOST_ONLY=1',
           '-e', 'OPENBLAS_NUM_THREADS=1', 'codex-camera-live', 'bash', '-c',
           'source /opt/ros/humble/setup.bash && exec python3 -B /tmp/lab_nav.py']
    result = subprocess.run(cmd, input=json.dumps(job, allow_nan=False), text=True,
                            timeout=32, capture_output=True, check=True)
    return json.loads(result.stdout.strip().splitlines()[-1])['path']


def stationary(health):
    odo = health.get('odometry') or {}
    sent = health.get('sent') or {}
    return (0 <= odo.get('age_s', 1) < .2 and bool(odo.get('pose'))
            and abs(odo.get('forward_mps', 1)) <= .007 and abs(odo.get('turn_rad_s', 1)) <= .02
            and sent.get('forward_mps') == sent.get('turn_rad_s') == 0.)


class LabMission:
    """Lightweight transitions under the viewer lock. Heavy work is on the survey thread."""

    def __init__(self, passage, revision, bounds, blocked, now):
        self.session = passage.id
        self.execute = passage.execute
        self.revision, self.bounds, self.blocked = revision, bounds, blocked
        self.started = self.since = now
        self.stage, self.reason = 'prepare', '等待车轮停稳和地图坐标连续更新'
        self.scene = self.job = self.goal = self.choice = None
        self.stable_since = self.still_since = None
        self.visited, self.path = [], []
        self.review, self.rejected, self.replans = False, 0, 0
        self.planned_m = 0.
        self.path_index = 0
        self.last_step = now
        self.step_start = None
        self.step_at = None
        self.saw_motion = False
        self.zero_sample = None
        self.progress = None
        self.pending_path = None
        self.planning_hits = deque(maxlen=4)
        self.planned_at = None
        self.infer_ms = None
        self.seq = 0

    def active(self, passage):
        return self.session == passage.id and self.stage not in ('done', 'stopped')

    @property
    def rank_timeout(self):
        return 45. if self.execute else RANK_TIMEOUT_S

    def status(self, passage, now):
        return dict(active=self.active(passage), stage=self.stage, reason=self.reason, execute=self.execute,
                    choice=self.choice, review=self.review, rejected=self.rejected, stops=len(self.visited),
                    distance_m=round(self.planned_m, 2), infer_ms=self.infer_ms,
                    elapsed_s=round((now if self.active(passage) else self.since) - self.started, 1),
                    revision=self.revision)

    def transition(self, stage, reason, now):
        self.stage, self.reason, self.since = stage, reason, now

    def end(self, passage, now, reason, done=False):
        if self.session != passage.id:
            return
        self.transition('done' if done else 'stopped', reason, now)
        self.job = self.pending_path = None
        passage.stop(now, reason)

    def update(self, scene, now):
        if scene.snapshot['revision'] != self.revision:
            raise ValueError('地图坐标已变更，请重新选择范围')
        previous = self.scene
        if previous:
            if scene.stamp <= previous.stamp:
                if scene.stamp < previous.stamp:
                    raise ValueError('激光扫描时序异常')
                return
            shift = math.dist(scene.pose[:2], previous.pose[:2])
            yaw = abs(math.remainder(scene.pose[2] - previous.pose[2], math.tau))
            if shift > .08 or yaw > .15:
                raise ValueError('地图位姿跳变，已撤销补图路线')
            if scene.at - previous.at > MAX_SCAN_AGE:
                self.stable_since = None
        self.scene = scene
        if self.stage in ('rank', 'plan') and self.same_origin(scene):
            self.planning_hits.append(scene.hits)
        if self.stable_since is None:
            self.stable_since = now

    def rank(self, passage, scene, options, picture, review, rejected, now):
        self.review, self.rejected = review, rejected
        self.choice, self.infer_ms, self.planned_m = None, None, 0.
        if not options:
            self.end(passage, now, '没有满足净距和禁入区要求的新观察位', done=True)
            return
        self.options = {c['id']: c for c in options}
        self.origin = tuple(scene.pose)
        self.image = scene.snapshot['image']
        self.planning_hits.clear()
        self.planning_hits.append(scene.hits)
        self.job = dict(kind='lab', static_survey=not self.execute, session_id=self.session,
                        observation_id=secrets.token_hex(12),
                        jpeg=passage.frame['jpeg'], chart=picture, review=review,
                        candidates=[{k: c[k] for k in ('id', 'visible', 'distance', 'min_gap_m')}
                                    for c in options])
        self.transition('rank', '3090 正在选择观察位', now)

    def accept(self, passage, data, now):
        if (self.stage != 'rank' or not self.job or data.get('observation_id') != self.job['observation_id']
                or data.get('session_id') != self.session or not self.active(passage)
                or data.get('worker') != passage.worker or now - passage.heartbeat > passage.link_timeout
                or type(data.get('seq')) is not int or data['seq'] <= self.seq or now - self.since > self.rank_timeout):
            raise ValueError('补图建议已失效')
        choice = data.get('choice')
        self.seq, self.job = data['seq'], None
        if (data.get('inference_ok') is not True or not isinstance(choice, str)
                or choice not in self.options or set(data) - {
                    'worker', 'session_id', 'observation_id', 'seq', 'choice', 'inference_ok', 'infer_ms', 'fetch_ms'}):
            reason = '模型未选择有效观察位' if data.get('inference_ok') is True else '模型推理超时或失败'
            self.end(passage, now, reason + '，保持停车')
            return
        self.choice = choice
        duration = data.get('infer_ms')
        if type(duration) in (int, float) and 0 <= duration < self.rank_timeout * 1000:
            self.infer_ms = round(duration)
        self.goal = self.options[choice]
        self.transition('plan', '等待新扫描，正在核对 Nav2 路线', now)

    def same_origin(self, scene):
        return (self.image == scene.snapshot['image'] and math.dist(self.origin[:2], scene.pose[:2]) <= .04
                and abs(math.remainder(self.origin[2] - scene.pose[2], math.tau)) <= .07)

    def planning_scene(self, scene):
        # Include recent returns that straddle a cell boundary while stopped.
        # They can only add obstacles. Installation still requires a new live scan.
        grid = scene.masked
        occupied = np.logical_or.reduce([scene.hits, *self.planning_hits])
        masked = RoomGrid(np.where(occupied, 100, grid.cells), grid.res, grid.origin)
        return replace(scene, masked=masked, hits=occupied)

    def install(self, passage, scene, path, now):
        if not self.active(passage) or self.stage != 'plan':
            return
        self.pending_path = None
        if not self.same_origin(scene) or not checked_path(scene, path, self.goal['xy']):
            self.end(passage, now, '地图或通道变化，Nav2 路线复核未通过')
            return
        self.path, self.path_index = path, 0
        self.planned_m = sum(math.dist(a, b) for a, b in zip([scene.pose[:2]] + path, path))
        if not self.execute:
            self.end(passage, now, '静止联调完成，未向底盘发送行驶指令', done=True)
            return
        self.stable_since = self.still_since = None
        self.last_step = now
        self.progress = None
        self.transition('drive', '等待连续定位和新雷达扫描', now)

    def guard(self, now):
        if not self.scene or not 0 <= now - self.scene.at <= MAX_SCAN_AGE:
            return '补图定位或扫描过期'
        if self.stage == 'drive':
            x, y, angle = self.scene.pose
            ahead = (x + .09 * math.cos(angle), y + .09 * math.sin(angle))
            if not self.scene.clear((x, y), (x, y)):
                return '补图车身净距不足'
            if self.step_start == 'forward' and not self.scene.clear((x, y), ahead):
                return '补图直行通道受阻'
        return ''

    def direction(self):
        pose = self.scene.pose
        goal = self.goal
        if math.dist(pose[:2], goal['xy']) < .08:
            target = goal['yaw']
            arrived = True
        else:
            arrived = False
            while self.path_index < len(self.path)-1 and math.dist(pose[:2], self.path[self.path_index]) < .085:
                self.path_index += 1
            aim = self.path[self.path_index]
            if math.dist(pose[:2], aim) > .25 or not self.scene.clear(pose, aim):
                return 'blocked'
            target = math.atan2(aim[1]-pose[1], aim[0]-pose[0])
        angle = math.remainder(target - pose[2], math.tau)
        if abs(angle) > .09:
            return 'left' if angle > 0 else 'right'
        return 'arrived' if arrived else 'forward'

    def step_feedback(self, passage, health, now):
        """A short command can finish before its first wheel sample arrives."""
        odo = health.get('odometry') or {}
        stamp = odo.get('at')
        fresh = (type(stamp) in (float, int) and self.step_at < stamp and 0 <= now - stamp <= .2
                 and 0 <= odo.get('age_s', 1.) <= .2)
        if fresh:
            if self.step_start == 'forward':
                speed, threshold = odo['forward_mps'], .008
            else:
                sign = 1 if self.step_start == 'left' else -1
                speed, threshold = sign * odo['turn_rad_s'], .02
            if speed <= -threshold:
                self.end(passage, now, '轮速反馈方向异常，已停车')
                return False
            self.saw_motion |= speed >= threshold
        if passage.action != 'stop':
            return True
        # Hold zero until there is affirmative motion and then fresh,
        # consecutive stopped feedback. Re-reading an old zero cannot count.
        if now - self.last_step > 3.5:
            self.end(passage, now, '未确认停稳' if self.saw_motion else '未收到本步运动反馈，已停车')
            return False
        sent = health.get('sent') or {}
        if (not fresh or stamp <= self.last_step or not self.saw_motion or health.get('active')
                or not self.last_step <= sent.get('at', 0.) <= now or not stationary(health)):
            self.zero_sample = None
            return False
        if self.zero_sample is None:
            self.zero_sample = stamp
        if stamp - self.zero_sample < .5 or now - self.last_step < 1. or self.scene.at <= self.zero_sample:
            return False
        self.step_start = None
        return True

    def tick(self, passage, health, now, fault):
        if not self.active(passage):
            return 0., 0.
        if now - passage.heartbeat > passage.link_timeout:
            self.end(passage, now, '电脑失联，请人工重新启动')
        elif (now - self.started >= MAX_SESSION_S
              or self.stage == 'rank' and now - self.since > self.rank_timeout
              or self.stage in ('prepare', 'plan') and now - self.since > 50.):
            self.end(passage, now, '补图等待超时，已停车')
        elif self.execute and (fault or not health.get('ready') or not health.get('available_forward_mps')):
            self.end(passage, now, fault or '底盘未就绪或电压受限')
        if not self.active(passage):
            return 0., 0.
        if stationary(health):
            if self.still_since is None:
                self.still_since = now
        else:
            self.still_since = None
        if self.stage == 'rank' and not self.execute and now - self.since > 15.:
            self.reason = '等待 3090 加载模型或完成推理，底盘保持静止'
        if self.stage != 'drive' or not self.execute:
            return 0., 0.
        why = self.guard(now)
        if why or not 0 <= now-(passage.frame or {}).get('captured_at', 0.) <= .35:
            self.end(passage, now, why or '相机过期')
            return 0., 0.
        if self.step_start and not self.step_feedback(passage, health, now):
            return 0., 0.
        if passage.action == 'stop':
            if (self.still_since is None or now - self.still_since < .25 or self.scene.at <= self.last_step
                    or self.stable_since is None or now - self.stable_since < 1.):
                return 0., 0.
            action = self.direction()
            if action == 'arrived':
                self.visited.append(self.goal['xy'])
                if len(self.visited) >= MAX_STOPS:
                    self.end(passage, now, '本轮观察位已完成', done=True)
                else:
                    self.transition('prepare', '已到达，停稳后复查新地图', now)
                return 0., 0.
            if action == 'blocked':
                if self.replans >= 2:
                    self.end(passage, now, '通道持续受阻，已停车')
                else:
                    self.replans += 1
                    self.transition('prepare', '通道变化，停车重新选路', now)
                return 0., 0.
            if not self.progress or math.dist(self.progress[1], self.scene.pose) > .012:
                self.progress = (now, self.scene.pose)
            elif now - self.progress[0] >= 4.:
                self.end(passage, now, '未确认车身移动，请检查底盘')
                return 0., 0.
            self.step_start = action
            self.step_at, self.saw_motion, self.zero_sample = now, False, None
            why = self.guard(now)
            if why:
                self.end(passage, now, why)
                return 0., 0.
            passage.action, passage.pose, passage.until = action, None, now + .62
            self.reason = '前往观察位 ' + self.choice
        velocity = passage.velocity(now, health, reserve_scan=True)
        if passage.action == 'stop':
            self.last_step, self.still_since = now, None
            self.reason = '等待本步轮速和停稳反馈'
            if passage.reason not in ('已达到单步里程计限值', '单步结束，等待新观测'):
                self.end(passage, now, passage.reason)
        return velocity
