"""Operator-owned manual drive and measured wheel-odometry trail. Called under the console lock."""
from collections import deque
import math
import secrets

from follow_settings import TELEOP_FORWARD_MPS, TELEOP_REVERSE_MPS, TELEOP_TURN_RAD_S
from multimodal import clearance_reason


INPUT_TIMEOUT = .22
VIDEO_TIMEOUT = .35


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def usable_odom(odom, max_age):
    if not isinstance(odom, dict):
        return False
    pose, age = odom.get('pose'), odom.get('age_s')
    return (isinstance(pose, (list, tuple)) and len(pose) == 3 and all(finite(v) for v in pose)
            and finite(odom.get('at')) and finite(age) and 0 <= age <= max_age)


def drive_unavailable(frame, health, now, *, starting=False):
    if not health.get('ready'):
        return '等待底盘连接'
    battery = health.get('battery') or {}
    limit = health.get('available_forward_mps')
    if not (finite(limit) and limit > 0) and not (starting and battery.get('recoverable')):
        return battery.get('reason') or '等待电池数据'
    odom = health.get('odometry') or {}
    if not usable_odom(odom, .8 if starting else .25):
        return '等待新的里程计数据'
    if not frame or not finite(frame.get('captured_at')) or not 0 <= now - frame['captured_at'] <= VIDEO_TIMEOUT:
        return '车头画面已过期'
    if not finite(frame.get('scan_at')) or not 0 <= now - frame['scan_at'] <= .25 or not frame.get('sectors'):
        return '等待新的四向雷达数据'
    return ''


class OdomTrail:
    """Coordinates in metres relative to the first measured pose, x forward and y left."""
    def __init__(self):
        self.id = secrets.token_hex(8)
        self.origin = self.pose = self.last_at = None
        self.points = []
        self.segment = 0
        self.distance = 0.

    def observe(self, odom):
        if not usable_odom(odom, .25):
            return
        at = odom['at']
        if at == self.last_at:
            return
        x, y, yaw = odom['pose']
        if self.origin is None:
            self.origin = (x, y, yaw)
        ox, oy, angle = self.origin
        c, s = math.cos(angle), math.sin(angle)
        dx, dy = x - ox, y - oy
        x, y = dx * c + dy * s, dy * c - dx * s
        if self.pose is not None:
            gap = at - self.last_at
            if not 0 < gap < 1. or math.hypot(x-self.pose[0], y-self.pose[1]) > .12:
                self.segment += 1
        self.last_at, self.pose = at, [x, y, yaw-angle]
        if self.points and self.points[-1][2] == self.segment:
            px, py, _ = self.points[-1]
            travel = math.hypot(x-px, y-py)
            # Ignore stationary encoder jitter. The heading still updates on the display.
            if travel < .015:
                return
            self.distance += travel
        if len(self.points) >= 4096:
            self.points = self.points[::2] + [self.points[-1]]
            self.id = secrets.token_hex(8)
        self.points.append([round(x, 4), round(y, 4), self.segment])

    def snapshot(self, identifier, offset):
        if identifier != self.id or not 0 <= offset <= len(self.points):
            offset = 0
        return dict(id=self.id, offset=offset, points=self.points[offset:], pose=self.pose,
                    segment=self.segment, distance_m=round(self.distance, 3))


class Teleop:
    def __init__(self):
        self.token = None
        self.axes = (0, 0)
        self.sequence = 0
        self.last_input = self.view_at = self.tail_until = -math.inf
        self.blocked = False
        self.reason = '等待接管'
        self.frames = deque(maxlen=48)
        self.trail = OdomTrail()

    def offered_frame(self, frame):
        entry = (frame['observation_id'], frame['captured_at'])
        if not self.frames or self.frames[-1] != entry:
            self.frames.append(entry)

    def start(self, now):
        self.token = secrets.token_urlsafe(24)
        self.axes = (0, 0)
        self.sequence, self.last_input = 0, now
        self.blocked = False
        self.reason = '已接管，等待按键'
        return self.token

    def stop(self, now, reason):
        if self.token:
            self.tail_until = now + 1.2
        self.token, self.axes, self.reason = None, (0, 0), reason

    def expire(self, now):
        timeout = INPUT_TIMEOUT if any(self.axes) else 1.5
        if self.token and now - self.last_input >= timeout:
            self.stop(now, '遥控连接超时，已停车，请重新接管')

    def input(self, data, now):
        self.expire(now)
        if not self.token or data.get('token') != self.token:
            raise ValueError('遥控权已失效')
        seq = data.get('seq')
        if type(seq) is not int or seq <= self.sequence:
            raise ValueError('遥控指令已过期')
        axes = (data.get('forward'), data.get('turn'))
        if not all(type(v) is int and -1 <= v <= 1 for v in axes):
            raise ValueError('方向键无效')
        self.sequence, self.axes, self.last_input = seq, axes, now
        self.view_at = next((at for fid, at in reversed(self.frames) if fid == data.get('frame')), -math.inf)
        if not any(axes):
            self.blocked = False
            self.reason = '已松键，底盘停车'

    def velocity(self, frame, health, now):
        self.expire(now)
        if not self.token or not any(self.axes) or self.blocked:
            return 0., 0.
        reason = drive_unavailable(frame, health, now)
        if now - self.view_at > VIDEO_TIMEOUT:
            reason = '浏览器画面已过期'
        forward, turn = self.axes
        sectors = (frame or {}).get('sectors')
        if forward and not reason:
            reason = clearance_reason('forward' if forward > 0 else 'rear', sectors)
        if turn and not reason:
            reason = clearance_reason('left' if turn > 0 else 'right', sectors)
        if reason:
            self.blocked = True
            self.reason = reason + '，松键后重试'
            return 0., 0.
        speed = TELEOP_FORWARD_MPS if forward > 0 else TELEOP_REVERSE_MPS
        self.reason = '手动驾驶中'
        return forward * min(speed, health['available_forward_mps']), turn * TELEOP_TURN_RAD_S
