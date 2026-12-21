"""Room patrol policy. A Nav2 path is advisory and the robot evaluates clearance every control tick."""

import base64
from io import BytesIO
import json
import math
import threading
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import numpy as np
from PIL import Image

from follow_settings import SETTINGS
from multimodal import AUTO_FORWARD_MPS, MAX_SCAN_AGE, automatic_limit, clearance_reason
from object_search import overlap
from room_grid import Coverage, RoomGrid


def bridge(path, data=None, timeout=2):
    payload = json.dumps(data).encode() if data is not None else None
    req = Request(
        'http://127.0.0.1:18770/' + path, data=payload, headers={'Content-Type': 'application/json'}
    )
    try:
        with urlopen(req, timeout=timeout) as reply:
            return json.load(reply)
    except HTTPError as exc:
        raise ValueError(json.load(exc).get('error', '地图服务返回错误')) from exc


def load_grid():
    data = bridge('map')
    with Image.open(BytesIO(base64.b64decode(data['image']))) as img:
        values = np.flipud(np.array(img.convert('L')))
    grid = RoomGrid(
        np.where(values == 254, 0, np.where(values == 0, 100, -1)), data['resolution'], data['origin']
    )
    return grid


def turn_error(desired, angle):
    return math.remainder(desired - angle, math.tau)


def terminal_clearance(frame, sensors, box, distance, speed, now):
    for side, sector in (frame.get('sectors') or {}).items():
        if sector.get('covered_bins') != 18 or sector.get('clearance_m') is None:
            return False
        if sector['clearance_m'] < (0.10 if side != 'front' else 0.12):
            return False
    if (
        set(frame.get('sectors') or {}) != {'front', 'rear', 'left', 'right'}
        or sensors is None
        or sensors.lidar is None
    ):
        return False
    if (
        now - sensors.lidar.at > 0.25
        or sensors.depth_mm is None
        or sensors.gap_ms is None
        or sensors.gap_ms > 60
    ):
        return False
    margin = (
        0.025
        + speed * (0.35 + max(0.0, now - frame['captured_at']))
        + speed**2 / (2 * SETTINGS.brake_deceleration_mps2)
    )
    # Require every projected return in the forward corridor to leave stopping room;
    # returns outside the matched target retain the ordinary obstacle clearance.
    offset = SETTINGS.camera_to_front_m
    width = SETTINGS.body_half_width_m + SETTINGS.corridor_margin_m
    for u, v, z in sensors.lidar.points:
        if abs((u - sensors.center_x) * z / sensors.focal_x) > width:
            continue
        on_target = (
            box[0] <= u * 1000 <= box[2]
            and box[1] <= v * 1000 <= box[3]
            and abs(z - offset - distance) < 0.10
        )
        if z - offset < (SETTINGS.stop_m + margin if on_target else 0.45 + margin):
            return False
    # Inspect the center-front depth image as well, for surfaces above the laser plane.
    depths = sensors.depth_mm
    h, w = depths.shape
    yy, xx = np.indices((h, w))
    u = (xx + 0.5) / w
    v = (yy + 0.5) / h
    z = depths / 1000.0
    corridor = (
        (z > 0.08) & (v > 0.20) & (v < 0.78) & (np.abs((u - sensors.center_x) * z / sensors.focal_x) < width)
    )
    target = (
        (u * 1000 >= box[0])
        & (u * 1000 <= box[2])
        & (v * 1000 >= box[1])
        & (v * 1000 <= box[3])
        & (np.abs(z - offset - distance) < 0.10)
    )
    return not np.any(
        corridor
        & ((target & (z - offset < SETTINGS.stop_m + margin)) | (~target & (z - offset < 0.45 + margin)))
    )


class NavClient:
    """Run blocking map/planner requests off the 20 Hz actuator path."""

    def __init__(self):
        self.session = self.pose = self.path_result = None
        self.pose_at = 0.0
        self.generation = 0
        self.planning = False
        self.lock = threading.Lock()

    def activate(self, session):
        with self.lock:
            self.generation += 1
            self.session, self.pose, self.path_result, self.planning = session, None, None, False
        if session:
            threading.Thread(target=self.poll, args=(session,), daemon=True).start()
        else:
            # A generation change discards late paths even if the bridge is unavailable.
            def cancel():
                try:
                    bridge('cancel', {}, 0.4)
                except (OSError, ValueError):
                    pass

            threading.Thread(target=cancel, daemon=True).start()

    def poll(self, session):
        while True:
            try:
                pose = bridge('state', timeout=0.35)['pose']
            except (OSError, ValueError, KeyError):
                pose = None
            with self.lock:
                if self.session != session:
                    return
                self.pose, self.pose_at = pose, time.monotonic()
            time.sleep(0.12)

    def request(self, xy):
        with self.lock:
            if self.planning:
                return
            self.planning = True
            gen = self.generation

        def plan():
            try:
                path = bridge('plan', {'xy': xy}, 5)['path']
            except (OSError, ValueError, KeyError):
                path = None
            with self.lock:
                if self.generation == gen:
                    self.path_result = (xy, path, time.monotonic())
                    self.planning = False

        threading.Thread(target=plan, daemon=True).start()


class Patrol:
    def __init__(self, grid, session, nav):
        self.cover = Coverage(grid)
        self.nav = nav
        self.session = session
        self.stage = 'scan'
        self.reason = '停车观察'
        self.heading = None
        self.scan_steps = 0
        self.goal = self.cell = self.path = None
        self.target_world = None
        self.wait_since = None
        self.used_at = -math.inf
        self.blocked_at = None
        self.last_plan = 0.0
        self.path_at = -math.inf
        self.pose_at_result = None
        self.final_until = 0.0
        self.final_box = self.final_dist = None
        self.source_pose = None
        self.ranging = False
        self.replan_failures = 0
        self.progress_pose = None
        self.progress_at = 0.0
        self.alternate = []
        self.resume_standoff = False
        self.last_inspect = None
        self.nav.activate(session)

    def note(self, reason):
        self.reason = reason
        return 0.0, 0.0

    def block(self, now, reason):
        self.blocked_at = now
        self.final_until = 0.0
        self.wait_since = self.path = self.progress_pose = None
        return self.note(reason)

    def observing(self, now):
        return (
            self.stage in ('scan', 'inspect', 'approach')
            and self.wait_since is not None
            and now - self.wait_since >= 0.25
        )

    def map_result(self, search, pose, sensors):
        if search.distance is None or sensors is None:
            return None
        u = (search.anchor[0] + search.anchor[2]) / 2000
        z = search.distance + SETTINGS.camera_to_front_m
        x = z + (SETTINGS.camera_to_front_m or 0) * -1 + 0.13149
        y = (sensors.center_x - u) * z / sensors.focal_x
        cs, sn = math.cos(pose[2]), math.sin(pose[2])
        return pose[0] + x * cs - y * sn, pose[1] + x * sn + y * cs

    def status(self):
        return dict(stage=self.stage, reason=self.reason, coverage=self.cover.report())

    def drive(self, v, w, frame, pose, now, measured):
        grid = self.cover.grid
        ahead = (pose[0] + math.cos(pose[2]) * 0.12, pose[1] + math.sin(pose[2]) * 0.12)
        if not grid.safe_segment(pose, ahead if v else pose):
            return self.note('边界或禁入区，停车')
        direction = 'forward' if v else 'left' if w > 0 else 'right'
        limit, veto = automatic_limit(direction, frame.get('sectors'), now - frame['scan_at'], measured)
        if veto:
            return self.block(now, veto)
        if v > limit:
            self.reason = '窄道减速'
            return limit, w
        self.reason = '沿规划路径前进' if v else '原地对准'
        return v, w

    def next_view(self, pose):
        self.cell = self.cover.next(pose)
        if self.cell is None:
            self.stage = 'done'
            return self.note('可达观察位已搜索完毕，未找到目标')
        self.set_goal(self.cover.grid.world(self.cell), 'travel')
        return self.note('计算下一个观察位的路线')

    def set_goal(self, goal, stage):
        self.goal, self.stage = goal, stage
        self.path = None
        self.last_plan = 0.0
        self.replan_failures = 0
        self.progress_pose = None
        self.wait_since = None

    def navigate(self, now, pose, frame, measured):
        if (
            self.progress_pose is None
            or math.dist(self.progress_pose[:2], pose[:2]) > 0.06
            or abs(turn_error(self.progress_pose[2], pose[2])) > 0.14
        ):
            self.progress_pose, self.progress_at = tuple(pose), now
        if math.dist(pose[:2], self.goal) < 0.12:
            if self.target_world:
                self.heading = math.atan2(self.target_world[1] - pose[1], self.target_world[0] - pose[0])
                self.stage = 'turn'
            else:
                self.stage = 'scan'
            self.scan_steps = 0
            self.resume_standoff = False
            self.wait_since = None
            return self.note('到达观察位，等待新画面')
        if (
            self.stage == 'standoff'
            and self.last_inspect is not None
            and math.dist(self.last_inspect, pose[:2]) >= 0.09
        ):
            self.resume_standoff = True
            self.heading = math.atan2(self.target_world[1] - pose[1], self.target_world[0] - pose[0])
            self.stage = 'turn'
            self.wait_since = None
            return self.note('靠近途中重新确认原目标')
        if self.nav.path_result is not None:
            xy, path, received = self.nav.path_result
            self.nav.path_result = None
            if xy == self.goal:
                self.path = path
                self.path_at = received
                if path is None:
                    return self.note('规划服务暂不可用')
                self.replan_failures = self.replan_failures + 1 if not path else 0
        if self.replan_failures >= 3 or now - self.progress_at > 15:
            if self.target_world:
                if self.alternate:
                    self.set_goal(self.alternate.pop(0), 'standoff')
                    return self.note('从另一侧规划观察位')
                self.stage = 'blocked'
                return self.note('目标观察位不可达')
            self.cover.blocked.add(self.cell)
            return self.next_view(pose)
        if now - self.last_plan >= 1.0:
            self.last_plan = now
            self.nav.request(self.goal)
        if not self.path or now - self.path_at > 1.5:
            return self.note('等待可通行路线')
        closest = min(range(len(self.path)), key=lambda i: math.dist(pose[:2], self.path[i]))
        if math.dist(pose[:2], self.path[closest]) > 0.20:
            return self.note('偏离规划路径，等待重规划')
        look = self.path[-1]
        for wp in self.path[closest:]:
            if math.dist(wp, pose[:2]) >= 0.16:
                look = wp
                break
        dx, dy = look[0] - pose[0], look[1] - pose[1]
        error = turn_error(math.atan2(dy, dx), pose[2])
        if abs(error) > 0.12:
            return self.drive(0.0, math.copysign(0.10, error), frame, pose, now, measured)
        return self.drive(AUTO_FORWARD_MPS, 0.0, frame, pose, now, measured)

    def velocity(self, now, search, frame, sensors, health, perception_fault=''):
        pose = self.nav.pose
        odom = health.get('odometry') or {}
        if (
            not pose
            or now - self.nav.pose_at > 0.45
            or not health.get('ready')
            or not health.get('available_forward_mps')
            or not 0 <= odom.get('age_s', 1) <= 0.2
            or not frame
            or not 0 <= now - frame['captured_at'] <= 0.35
            or perception_fault
        ):
            return self.block(now, perception_fault or '定位、传感器或底盘未就绪')
        if not 0 <= now - frame['scan_at'] <= MAX_SCAN_AGE:
            return self.block(now, '雷达观测过期')
        veto = clearance_reason('forward', frame.get('sectors'))
        if veto:
            return self.block(now, veto)
        if self.blocked_at is not None and now - self.blocked_at < 0.5:
            return self.note('等待雷达和通道连续就绪')
        if self.stage in ('done', 'blocked'):
            return 0.0, 0.0
        measured = odom.get('forward_mps')
        if self.stage in ('travel', 'standoff'):
            return self.navigate(now, pose, frame, measured)
        if self.stage == 'turn':
            error = turn_error(self.heading, pose[2])
            if abs(error) > 0.035:
                return self.drive(0.0, math.copysign(0.10, error), frame, pose, now, measured)
            self.stage = 'approach' if self.target_world else 'scan'
            search.anchor = search.previous_distance = None
            self.wait_since = None
        if now < self.final_until:
            if (
                search.phase != 'confirmed'
                or search.anchor is None
                or overlap(self.final_box, search.anchor) < 0.5
                or search.distance is None
                or abs(search.distance - self.final_dist) > 0.10
            ):
                self.final_until = 0.0
                self.wait_since = None
                return self.note('目标或测距改变，停车重新确认')
            ahead = (pose[0] + math.cos(pose[2]) * 0.06, pose[1] + math.sin(pose[2]) * 0.06)
            if (
                math.dist(pose[:2], self.source_pose[:2]) < 0.02
                and self.cover.grid.safe_segment(pose, ahead)
                and terminal_clearance(frame, sensors, self.final_box, self.final_dist, 0.035, now)
            ):
                return 0.035, 0.0
            self.final_until = 0.0
        if abs(odom.get('forward_mps', 1)) > 0.009 or abs(odom.get('turn_rad_s', 1)) > 0.018:
            self.wait_since = None
            return self.note('等待里程计确认静止')
        if self.wait_since is None:
            self.wait_since = now
        if not self.observing(now) or search.last_at <= max(self.used_at, self.wait_since):
            return self.note('停车等待新观测')
        self.used_at = search.last_at
        if search.phase == 'ambiguous':
            return self.note('有多个匹配，请点选')
        if search.phase == 'confirmed':
            item = search.issued.get(search.last_id)
            target = self.map_result(search, pose, item.sensors if item else None)
            if target is None:
                return self.note('已找到，距离未确认')
            if self.target_world and math.dist(self.target_world, target) > 0.22:
                self.stage = 'blocked'
                return self.note('目标位置改变，请重新确认')
            self.target_world = target
            angle = math.atan2(target[1] - pose[1], target[0] - pose[0])
            if abs(turn_error(angle, pose[2])) > 0.09:
                self.heading, self.stage = angle, 'turn'
                return self.note('对准目标')
            if search.distance > 0.91:
                self.last_inspect = tuple(pose[:2])
                if self.resume_standoff:
                    self.resume_standoff = False
                    self.set_goal(self.goal, 'standoff')
                    return self.note('原目标已重新确认')
                self.alternate = []
                for offset in (0, 0.52, -0.52, 1.05, -1.05, 1.57, -1.57):
                    a = angle + offset
                    point = (target[0] - 0.93 * math.cos(a), target[1] - 0.93 * math.sin(a))
                    if self.cover.grid.safe(self.cover.grid.cell(point)):
                        self.alternate.append(point)
                if not self.alternate:
                    self.stage = 'blocked'
                    return self.note('目标周围没有可用观察位')
                self.set_goal(self.alternate.pop(0), 'standoff')
                return self.note('规划距目标约 80 厘米的观察位')
            if search.distance <= SETTINGS.stop_m + 0.04:
                self.stage = 'done'
                return self.note(
                    '已到达目标停车范围'
                    if search.distance >= SETTINGS.stop_m - 0.05
                    else '当前距离过近，保持停车'
                )
            self.stage = 'approach'
            if terminal_clearance(frame, sensors, search.anchor, search.distance, 0.035, now):
                self.final_box, self.final_dist = search.anchor, search.distance
                self.source_pose = tuple(pose)
                self.final_until = now + 0.42
                self.wait_since = None
                self.reason = '末段短步靠近'
            else:
                return self.note('末段净空或制动余量不足')
        elif search.phase == 'missing' and self.target_world:
            return self.note('原目标丢失，停车重新确认')
        elif search.phase == 'missing' and self.stage == 'scan':
            self.cover.record(pose)
            self.scan_steps += 1
            if self.scan_steps >= 12:
                return self.next_view(pose)
            self.stage, self.heading = 'turn', pose[2] + math.radians(30)
            self.wait_since = None
        return 0.0, 0.0
