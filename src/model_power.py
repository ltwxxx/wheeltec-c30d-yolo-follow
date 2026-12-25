"""Manage only Wheeltec's local Qwen services. Never send a vehicle command."""

import json
from pathlib import Path
import shutil
import subprocess
import time
from urllib.request import ProxyHandler, build_opener


ENGINE = 'wheeltec-vlm-engine.service'
REVIEW = 'wheeltec-explore-vlm.service'
WORKER = 'wheeltec-gpu-passage.service'
PORTS = {ENGINE: 11437, REVIEW: 11438}
PAUSED = Path.home() / '.config/wheeltec-follow/vlm.paused'
HTTP = build_opener(ProxyHandler({}))


class PowerError(RuntimeError):
    pass


def systemctl(*args):
    try:
        return subprocess.run(['systemctl', '--user', *args], check=True, capture_output=True,
                              text=True, timeout=100 if args[0] == 'stop' else 12).stdout
    except (OSError, subprocess.SubprocessError) as exc:
        raise PowerError('无法管理 Ubuntu-F 模型服务，请检查用户服务状态') from exc


def units():
    output = systemctl('show', '--property=Id,LoadState,ActiveState,MainPID', ENGINE, REVIEW, WORKER)
    rows = [dict(line.split('=', 1) for line in row.splitlines()) for row in output.strip().split('\n\n')]
    states = {row.get('Id'): row for row in rows}
    if states.get(REVIEW, {}).get('LoadState') == 'not-found':
        states.pop(REVIEW)  # The 8B exploration engine is optional.
    if not {ENGINE, WORKER} <= states.keys() or any(
            name not in (*PORTS, WORKER) or row.get('LoadState') != 'loaded'
            for name, row in states.items()):
        raise PowerError('本机多模态服务安装不完整')
    return states


def healthy(name):
    # The health endpoint also answers while 8B sleeps. Never submit a warmup
    # prompt or list models on a status poll.
    try:
        with HTTP.open(f'http://127.0.0.1:{PORTS[name]}/health', timeout=.6) as response:
            return json.load(response).get('status') == 'ok'
    except (OSError, ValueError, AttributeError):
        return False


def memory():
    try:
        result = subprocess.run([shutil.which('nvidia-smi') or '/usr/lib/wsl/lib/nvidia-smi',
                                 '--id=0', '--query-gpu=memory.free,memory.total',
                                 '--format=csv,noheader,nounits'], capture_output=True,
                                check=True, text=True, timeout=2)
        free, total = map(int, result.stdout.strip().split(','))
        return dict(free_mib=free, total_mib=total)
    except (OSError, subprocess.SubprocessError, ValueError):
        return None


def stopped(states):
    return all(row.get('MainPID') == '0' and row.get('ActiveState') in ('inactive', 'failed')
               for row in states.values())


def ready(states):
    return all(row.get('ActiveState') == 'active' and int(row.get('MainPID', 0)) > 0
               and (name == WORKER or healthy(name)) for name, row in states.items())


def status():
    states = units()
    state = 'partial'
    if PAUSED.exists():
        if stopped(states):
            state = 'off'
    elif ready(states):
        state = 'on'
    return dict(state=state, review=REVIEW in states, memory=memory())


def pause(engines):
    PAUSED.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    PAUSED.touch(mode=0o600)
    systemctl('stop', WORKER)
    systemctl('stop', *engines)
    if not stopped(units()):
        raise PowerError('模型进程尚未全部退出，请重试暂停')


def resume(engines, progress):
    PAUSED.unlink(missing_ok=True)
    for name in engines:
        model = '4B' if name == ENGINE else '8B'
        progress(model)
        systemctl('start', name)
        # Cold GGUF reads can take several minutes on the F: drive. Do not
        # subtract the first engine's load time from the second one's budget.
        deadline = time.monotonic() + 360
        while not healthy(name):
            if time.monotonic() >= deadline or units()[name]['ActiveState'] in ('inactive', 'failed'):
                raise PowerError(f'{model} 未能加载，请检查显存和模型服务后重试')
            time.sleep(1)
    # Heartbeats must not advertise a usable model until startup succeeds.
    progress(None)
    systemctl('start', WORKER)
    if not ready(units()):
        raise PowerError('模型或通行服务未就绪，请重试')


def check_idle(read_status):
    try:
        robot = read_status('/status')
    except OSError:
        # A disconnected vehicle cannot use this worker. Keep local VRAM
        # management available even when the SSH tunnel is down.
        robot = None
    if robot and ((robot.get('passage') or {}).get('session_id') or robot.get('search')
                  or robot.get('patrol') or (robot.get('lab_mission') or {}).get('active')):
        raise ValueError('请先停止通行、找物或自动补图任务')


def set_enabled(enabled, progress):
    states = units()
    engines = [name for name in PORTS if name in states]
    if enabled and not PAUSED.exists() and ready(states):
        return
    if not enabled and PAUSED.exists() and stopped(states):
        return
    if not enabled:
        pause(engines)
        return
    was_off = stopped(states)
    try:
        resume(engines, progress)
    except (PowerError, OSError):
        if was_off:
            pause(engines)
        raise
