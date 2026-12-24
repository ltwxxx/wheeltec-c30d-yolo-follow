"""Manual drive, odometry trail and preview transport. Only drive state needs the console lock."""
from collections import deque
import json
import math
import secrets
import time


INPUT_TIMEOUT = .22
VIDEO_TIMEOUT = .35
COLOR_PERIOD_S = 1 / 30
PREVIEW_RETRY_S = .004


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def preview_frames(connection, period):
    """Read the latest image. A None period follows the camera's native cadence."""
    stamp = 0
    while True:
        started = time.monotonic()
        headers = {'X-After-Frame': str(stamp)}
        if period is None:
            headers['X-Preview-Detail'] = 'native'
        connection.request('GET', '/teleop-frame', headers=headers)
        response = connection.getresponse()
        body = response.read(512_000)
        if response.status == 404:  # An older bridge only supports the shared /frame capture.
            return
        frame = None
        interval = period if period is not None else PREVIEW_RETRY_S
        if response.status == 200:
            packet = json.loads(body)
            age = packet['request_age']
            if (not finite(age) or age < 0 or type(packet['stamp']) is not int
                    or not isinstance(packet['color'], str) or not packet['color']):
                raise ValueError('遥控画面时间或内容无效')
            if packet['stamp'] > stamp:
                stamp = packet['stamp']
                # Count the whole local request against the video budget, including JPEG encoding.
                frame = dict(observation_id=str(stamp), captured_at=started-age,
                             jpeg=packet['color'], preview=True)
                if period is None:
                    # Aim just after the next exposure. An early poll (204) retries without
                    # waiting a whole extra frame or spinning while the camera is stalled.
                    interval = max(PREVIEW_RETRY_S, COLOR_PERIOD_S + .0005 - age)
        elif response.status != 204:
            raise ValueError('遥控相机暂不可用')
        yield frame
        time.sleep(max(0., interval - (time.monotonic() - started)))


def usable_odom(odom, max_age):
    if not isinstance(odom, dict):
        return False
    pose, age = odom.get('pose'), odom.get('age_s')
    return (isinstance(pose, (list, tuple)) and len(pose) == 3 and all(finite(v) for v in pose)
            and finite(odom.get('at')) and finite(age) and 0 <= age <= max_age)


def drive_limits(health):
    limits = health.get('manual_limits')
    if (health.get('ready') and isinstance(limits, dict)
            and all(finite(v) and v >= 0 for v in (limits.get('linear_mps'), limits.get('turn_rad_s'),
                                                   limits.get('spin_rad_s', 0.)))):
        return limits
    return dict(linear_mps=0., turn_rad_s=0., spin_rad_s=0., reason='等待底盘上报遥控限速')


def drive_unavailable(frame, health, now, *, starting=False):
    if not health.get('ready'):
        return '等待底盘连接'
    battery = health.get('battery') or {}
    limits = drive_limits(health)
    if limits['linear_mps'] <= 0:
        if not limits.get('low_voltage_protection', True) or not battery.get('latched'):
            return limits.get('reason') or '等待电池数据'
        if not (starting and battery.get('recoverable')):
            return battery.get('reason') or '低电压保护'
    odom = health.get('odometry') or {}
    if not usable_odom(odom, .8 if starting else .25):
        return '等待新的里程计数据'
    if not frame or not finite(frame.get('captured_at')) or not 0 <= now - frame['captured_at'] <= VIDEO_TIMEOUT:
        return '车头画面已过期'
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
        self.preview = None
        self.trail = OdomTrail()

    def offered_frame(self, frame):
        identifier, at = frame['observation_id'], frame['captured_at']
        if not finite(at):
            return
        if frame.get('preview'):
            # Multiple tabs may receive the same exposure. Re-sending it must
            # never buy extra time for an old image or evict a driver's ACK.
            if any(fid == identifier for fid, _ in self.frames):
                return
            if self.preview is None or at > self.preview['captured_at']:
                self.preview = dict(observation_id=identifier, captured_at=at)
        entry = (identifier, at)
        if not self.frames or self.frames[-1] != entry:
            self.frames.append(entry)

    def drive_frame(self, shared, now):
        # Only the manual camera check can use the independent RGB feed.
        # A separate check below still requires the driver's displayed frame.
        if self.preview and 0 <= now - self.preview['captured_at'] <= VIDEO_TIMEOUT:
            return self.preview
        return shared

    def video_status(self, shared, now):
        def age_ms(at):
            return round(1000 * (now - at), 1) if finite(at) and at <= now else None

        selected = self.drive_frame(shared, now)
        source = 'preview' if selected is not None and selected is self.preview else 'shared'
        return dict(source=source, camera_ms=age_ms((selected or {}).get('captured_at')),
                    shared_ms=age_ms((shared or {}).get('captured_at')), displayed_ms=age_ms(self.view_at))

    def start(self, now):
        self.token = secrets.token_urlsafe(24)
        self.axes = (0, 0)
        self.sequence, self.last_input = 0, now
        self.view_at = -math.inf
        self.blocked = False
        self.reason = '已接管，等待按键'
        return self.token

    def stop(self, now, reason):
        if self.token:
            self.tail_until = now + 1.2
        self.token, self.axes, self.reason = None, (0, 0), reason
        self.view_at = -math.inf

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
        reason = drive_unavailable(self.drive_frame(frame, now), health, now)
        if not reason and not 0 <= now - self.view_at <= VIDEO_TIMEOUT:
            reason = '浏览器画面已过期'
        if reason:
            self.blocked = True
            self.reason = reason + '，松键后重试'
            return 0., 0.
        forward, turn = self.axes
        limits = drive_limits(health)
        self.reason = '手动驾驶中'
        turn_speed = limits['turn_rad_s'] if forward else limits.get('spin_rad_s', limits['turn_rad_s'])
        return forward * limits['linear_mps'], turn * turn_speed
