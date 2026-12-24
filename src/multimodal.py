"""Robot-owned observation history, GPU lease and bounded indoor motion."""
from collections import deque
import math
import secrets
from follow_settings import SETTINGS, TRIAL_BODY_CLEARANCE_M
from room_grid import AUTO_CLEARANCE_M


ACTIONS = ('stop', 'forward', 'left', 'right')
LINK_TIMEOUT = .24
TRIAL_SPEED_MPS = .04
TRIAL_SECONDS = .40
TRIAL_STARTUP_SECONDS = 1.5
AUTO_FORWARD_MPS = .04
MAX_SCAN_AGE = .25
STOP_DELAY_S = .35  # Covers the 280 ms actuator watchdog and its 50 ms tick.


def clearance_reason(action, sectors, *, trial=False):
    if action == 'stop':
        return ''
    threshold = TRIAL_BODY_CLEARANCE_M if trial else AUTO_CLEARANCE_M
    for side in ('front', 'left', 'right', 'rear'):
        sector = sectors.get(side) if isinstance(sectors, dict) else None
        distance = sector.get('clearance_m') if isinstance(sector, dict) else None
        if (not isinstance(sector, dict) or sector.get('covered_bins') != 18 or sector.get('total_bins', 18) != 18
                or type(distance) not in (int, float) or not math.isfinite(distance)):
            return '雷达覆盖不足：' + side
        if distance <= threshold:
            return '车身附近有障碍：' + side
    return ''


def automatic_limit(action, sectors, scan_age, measured, *, reserve_scan=False):
    """Return a linear speed ceiling and a veto for one low-speed autonomous tick."""
    reason = clearance_reason(action, sectors)
    if reason or action == 'stop':
        return 0., reason
    if type(scan_age) not in (float, int) or not 0 <= scan_age <= MAX_SCAN_AGE:
        return 0., '雷达观测过期'
    if type(measured) not in (float, int) or not math.isfinite(measured):
        return 0., '底盘速度无效'
    # Sectors only report their nearest hit, not its bearing. Reserve the
    # full translation in every sector, including while coasting into a turn.
    nearest = min(sectors[s]['clearance_m'] for s in ('front', 'left', 'right', 'rear'))
    room = nearest - AUTO_CLEARANCE_M - .0005  # sensor rounds to nearest mm
    delay = scan_age + STOP_DELAY_S
    decel = SETTINGS.brake_deceleration_mps2
    if room <= abs(measured) * delay + measured**2 / (2 * decel):
        return 0., '障碍前停车余量不足'
    # Check the measured speed against the real scan above. A survey may span
    # several ticks per scan, so budget the entire valid interval for new speed.
    if reserve_scan:
        delay = MAX_SCAN_AGE + STOP_DELAY_S
    # Solve v * delay + v² / (2a) < room. Round down to whole mm/s.
    ceiling = decel * (math.sqrt(delay**2 + 2 * room / decel) - delay)
    limit = min(AUTO_FORWARD_MPS, math.floor(ceiling * 1000) / 1000)
    if action == 'forward' and not limit:
        return 0., '障碍前停车余量不足'
    return limit, ''


def trial_clearance_reason(frame, now, speed):
    sectors = frame.get('sectors')
    reason = clearance_reason('forward', sectors, trial=True)
    if reason:
        return reason
    travel = sectors['front'].get('trial_forward_travel_m')
    if travel is None or not math.isfinite(travel):
        return '直行通道测距缺失'
    if not math.isfinite(speed):
        return '底盘速度无效'
    speed = max(TRIAL_SPEED_MPS, abs(speed))
    # Reserve a full pulse, scan age, watchdog and estimated braking travel.
    needed = speed * (TRIAL_STARTUP_SECONDS + TRIAL_SECONDS + STOP_DELAY_S + max(0., now - frame['scan_at']))
    needed += speed**2 / (2 * SETTINGS.brake_deceleration_mps2)
    return '直行通道停车余量不足' if travel <= needed else ''


class Passage:
    """Called under the console state lock. All deadlines use the robot's clock."""
    def __init__(self):
        self.id = None
        self.task = ''
        self.execute = False
        self.worker = None
        self.heartbeat = -math.inf
        self.frame = None
        self.scan_id = None
        self.scan_at = 0.
        self.sectors = None
        self.issued = deque(maxlen=16)
        self.seq = 0
        self.after = 0.
        self.until = 0.
        self.action = self.suggestion = 'stop'
        self.reason = '待机'
        self.latency = {}
        self.pose = None
        self.reply_ms = None
        self.trial_motion_seen = False
        self.trial_stop_at = self.trial_still_since = None

    @property
    def link_timeout(self):
        return LINK_TIMEOUT if self.execute else 2.

    def finish_step(self, now, reason):
        self.after = now
        self.action = 'stop'
        self.reason = reason

    def stop(self, now, reason):
        self.id = None
        self.execute = False
        self.issued.clear()
        self.finish_step(now, reason)

    def beat(self, worker, now):
        if self.id and (self.worker != worker or now - self.heartbeat > self.link_timeout):
            self.stop(now, '电脑连接中断，请重新启动')
        self.worker, self.heartbeat = worker, now

    def start(self, task, execute, now):
        if self.id or now - self.heartbeat > (LINK_TIMEOUT if execute else 2.):
            raise ValueError('请等待电脑上线并停止已有会话')
        self.id = secrets.token_hex(12)
        self.task, self.execute, self.seq = task, execute, 0
        self.latency = {}
        self.trial_motion_seen = False
        self.trial_stop_at = self.trial_still_since = None
        self.suggestion = 'stop'
        self.issued.clear()
        self.finish_step(now, '等待新观测')

    def update_scan(self, packet, requested_at):
        """A repeated HTTP read must never make a scan younger. No camera fallback."""
        stamp, age = packet.get('stamp'), packet.get('scan_age')
        if (type(stamp) is not int or stamp <= 0 or (self.scan_id is not None and stamp < self.scan_id)
                or type(age) not in (float, int) or not math.isfinite(age) or age < 0):
            self.sectors = None
            return
        at = requested_at - age
        if stamp == self.scan_id:
            self.scan_at = min(self.scan_at, at)
            return
        self.scan_id, self.scan_at = stamp, at
        self.sectors = packet.get('sectors')

    def motion_frame(self):
        # Keep the original camera-paired scan for target ranging and brake trials.
        if self.frame:
            return dict(self.frame, scan_at=self.scan_at, sectors=self.sectors)

    def limit(self, action, now, measured, *, reserve_scan=False):
        return automatic_limit(action, self.sectors, now - self.scan_at, measured, reserve_scan=reserve_scan)

    def observe(self, now):
        f = self.motion_frame()
        if not f or now - f['captured_at'] > .4:
            raise ValueError('相机画面过期')
        if self.id and f['captured_at'] > self.after:
            item = (f['observation_id'], f['captured_at'])
            if not self.issued or item != self.issued[-1]:
                self.issued.append(item)
        allowed = [a for a in ACTIONS if not self.limit(a, now, 0.)[1]]
        return dict(f, session_id=self.id, task=self.task, image_age_ms=(now-f['captured_at'])*1000,
                    scan_id=str(self.scan_id) if self.scan_id else None, allowed_actions=allowed,
                    lidar_reason=self.limit('forward', now, 0.)[1])

    def decide(self, data, now):
        if not self.id or data.get('session_id') != self.id or data.get('worker') != self.worker:
            raise ValueError('会话已失效')
        if now - self.heartbeat > self.link_timeout:
            self.stop(now, '电脑心跳超时')
            raise ValueError(self.reason)
        seq = data.get('seq')
        if type(seq) is not int or seq <= self.seq:
            self.finish_step(now, '动作序号已过期')
            raise ValueError('动作序号已过期')
        self.seq = seq
        identifier = data.get('observation_id')
        at = dict(self.issued).get(identifier, 0.) if isinstance(identifier, str) else 0.
        action = data.get('action')
        if action not in ACTIONS or not at or now-at > 2 or at <= self.after:
            self.finish_step(now, '拒绝无效、重复或过期的观测')
            raise ValueError(self.reason)
        self.latency = {'total_ms': round((now-at)*1000, 1)}
        for field in ('fetch_ms', 'infer_ms'):
            value = data.get(field)
            if type(value) in (int, float) and 0 <= value <= 60000:
                self.latency[field] = round(value, 1)
        self.suggestion = action
        _, veto = self.limit('forward' if action == 'stop' else action, now, 0.)
        if data.get('inference_ok') is False:
            self.finish_step(now, '电脑推理失败，停车等待')
        elif veto:
            self.finish_step(now, veto if self.execute else '只观察 · ' + veto)
        elif action == 'stop' or not self.execute:
            self.finish_step(now, '模型未提出行驶动作' if self.execute else '只观察')
        elif self.action == 'stop':
            self.action = action
            # Leave room inside one second for the actuator's 280 ms watchdog and 50 ms tick.
            self.until = now + .62
            self.pose = None
            self.reason = '短步执行中'

    def velocity(self, now, health, *, trial_speed=None, reserve_scan=False):
        if self.id and now-self.heartbeat > self.link_timeout:
            self.stop(now, '电脑连接中断，请重新启动')
        if not self.id or not self.execute or self.action == 'stop':
            return 0., 0.
        f = (self.frame if trial_speed is not None else self.motion_frame()) or {}
        odom = health.get('odometry') or {}
        pose = odom.get('pose')
        reason = ''
        if now >= self.until:
            reason = '短测时间已到' if trial_speed is not None else '单步结束，等待新观测'
        elif (not health.get('ready') or not health.get('available_forward_mps')
              or not 0 <= odom.get('age_s', 1) <= .2 or not pose):
            reason = '底盘反馈过期或电量受限'
        elif not 0 <= now-f.get('scan_at', 0.) <= MAX_SCAN_AGE:
            reason = '雷达观测过期'
        elif not 0 <= now-f.get('captured_at', 0.) <= .35:
            reason = '相机画面过期'
        else:
            if trial_speed is None:
                limit, reason = self.limit(self.action, now, odom.get('forward_mps'), reserve_scan=reserve_scan)
            else:
                measured = odom.get('forward_mps', math.nan)
                reason = trial_clearance_reason(f, now, max(abs(measured), trial_speed))
                if measured < -.008 or measured > .14:
                    reason = '底盘轮速方向或幅值异常'
                if not reason and not self.trial_motion_seen and measured >= .008:
                    self.trial_motion_seen = True
                    self.until = min(now + TRIAL_SECONDS, self.until + TRIAL_SECONDS)
            if self.pose is None:
                self.pose = pose
            dx, dy, yaw = (v-u for v,u in zip(pose, self.pose))
            if math.hypot(dx, dy) >= .032 or abs(math.remainder(yaw, math.tau)) >= math.radians(6):
                reason = '已达到单步里程计限值'
        if reason:
            self.finish_step(now, reason)
            return 0., 0.
        if self.action == 'forward':
            if trial_speed is None:
                self.reason = '窄道减速' if limit < AUTO_FORWARD_MPS else '短步执行中'
                return limit, 0.
            return trial_speed, 0.
        return 0., .10 if self.action == 'left' else -.10

    def settled_trial_result(self, now, health):
        """Continue zero output while delayed encoder feedback and physical runout arrive."""
        if self.trial_stop_at is None:
            self.trial_stop_at = now
            self.reason += '，已请求停车'
        if now - self.trial_stop_at > 3.5:
            return self.reason + '；停稳反馈未确认'
        odo = health.get('odometry') or {}
        pose, sample_at = odo.get('pose'), odo.get('at')
        sent = health.get('sent') or {}
        if not pose or sample_at is None or odo.get('age_s', 1) > .2 or not health.get('ready'):
            self.trial_still_since = None
            return None
        v, w = odo['forward_mps'], odo['turn_rad_s']
        self.trial_motion_seen |= v >= .008
        if (health.get('active') or sent.get('forward_mps') != 0 or sent.get('turn_rad_s') != 0
                or abs(v) >= .008 or abs(w) >= .02):
            self.trial_still_since = None
            return None
        if self.trial_still_since is None:
            self.trial_still_since = sample_at
        if now - self.trial_stop_at < 1. or sample_at - self.trial_still_since < .5:
            return None
        x, y, yaw = self.pose
        travel = (pose[0]-x) * math.cos(yaw) + (pose[1]-y) * math.sin(yaw)
        outcome = f'里程计前进 {travel*100:.1f} 厘米，已停稳' if self.trial_motion_seen and travel >= .002 else '已停稳，未确认前进位移'
        return self.reason + '；' + outcome

    def status(self, now):
        age = now - self.scan_at if self.scan_id else None
        return dict(session_id=self.id, task=self.task, execute=self.execute, online=now-self.heartbeat<=self.link_timeout,
                    auto_clearance_m=AUTO_CLEARANCE_M, obstacle_source='lidar',
                    scan_age_s=age, lidar_reason=self.limit('forward', now, 0.)[1],
                    reply_ms=self.reply_ms,
                    action=self.action, suggestion=self.suggestion, reason=self.reason, latency=self.latency,
                    sectors=self.sectors if age is not None and 0 <= age <= MAX_SCAN_AGE else None)
