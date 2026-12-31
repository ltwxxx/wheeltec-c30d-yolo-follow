"""Direct-drive limits and page ownership shared by desktop and vehicle gateways."""
from hashlib import blake2s
import secrets
import time


DRIVE_READS = ('state', 'camera.jpg', 'health')
DRIVE_ACTIONS = {
    'arm': 'direct/arm', 'manual': 'direct/manual', 'heartbeat': 'heartbeat',
    'stop': 'stop', 'release': 'stop', 'estop': 'estop', 'reset': 'reset',
}
# Match the normal 12345 profile even if a separate LAN client changes its limits.
MAX_SPEED = 1.0
MAX_TURN = 2.5
MAX_SPIN = 4.0


def frame_headers(jpeg, headers):
    # Identify the source JPEG, not a resized rendition. A retry at a different
    # quality must never renew the video watchdog for a frozen camera.
    result = {'X-Wheeltec-Frame': blake2s(jpeg, digest_size=12).hexdigest()}
    age = headers.get('X-BTF-Camera-Age-Ms')
    if age is not None:
        result['X-BTF-Camera-Age-Ms'] = age if age.isascii() and age.isdecimal() else 'invalid'
    return result


def command_timeout(action):
    if action == 'arm':
        return 32
    if action in ('stop', 'release', 'estop', 'reset'):
        return 12
    return 2


def error(message, status=409):
    return status, {'ok': False, 'error': message}


def vector(body):
    forward, turn = body.get('forward_mps'), body.get('turn_rad_s')
    if not all(type(x) in (float, int) for x in (forward, turn)):
        return None
    if not (abs(forward) <= MAX_SPEED and abs(turn) <= (MAX_TURN if forward else MAX_SPIN)):
        return None
    return {'forward_mps': forward, 'turn_rad_s': turn}


class DriveSession:
    def __init__(self, send):
        self.send = send
        self.owner = None
        self.expires = 0
        self.arming = False
        self.generation = 0
        self.cancel_action = 'stop'

    def revoke(self):
        self.owner = None
        self.generation += 1

    async def execute(self, action, body):
        if action not in DRIVE_ACTIONS:
            return error('操作不存在', 404)
        if not isinstance(body, dict):
            return error('无效的操作', 400)

        if action in ('manual', 'heartbeat', 'release'):
            if not self.owner or body.get('owner') != self.owner or time.monotonic() >= self.expires:
                return error('此页面没有直驱控制权')
        if action == 'arm':
            if self.arming or (self.owner and time.monotonic() < self.expires):
                return error('已有页面正在接管')
            self.arming = True
            self.cancel_action = 'stop'
        elif action in ('stop', 'release', 'estop'):
            if action == 'estop':
                self.cancel_action = 'estop'
            if self.arming and self.cancel_action == 'estop':
                action = 'estop'
            self.revoke()
        payload = vector(body) if action == 'manual' else {}
        if payload is None:
            return error('速度超出直驱范围', 400)
        generation = self.generation
        try:
            status, data = await self.send(action, payload)
            if status != 200 or data.get('ok') is not True:
                return error(str(data.get('error') or '直驱请求未通过'), status if status >= 400 else 502)
            result = {'ok': True}
            if action in ('arm', 'manual', 'heartbeat'):
                motion = data.get('motion') or {}
                if generation != self.generation:
                    if action == 'arm':
                        # A stop during the slow hardware preflight supersedes its result.
                        await self.send(self.cancel_action, {})
                    return error('接管已取消')
                if motion.get('mode') != 'armed' or motion.get('backend') != 'direct' or not motion.get('lease_held'):
                    self.revoke()
                    return error('直驱控制权已释放')
                if action == 'arm':
                    self.owner = secrets.token_urlsafe(24)
                    result['owner'] = self.owner
                self.expires = time.monotonic() + 2
            return 200, result
        except ValueError:
            return error('直驱响应无效', 502)
        finally:
            if action == 'arm':
                self.arming = False
