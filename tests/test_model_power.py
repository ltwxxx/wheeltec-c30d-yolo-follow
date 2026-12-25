"""Exercise local service lifecycle without systemd, a GPU or a vehicle."""

import subprocess
import threading
from types import SimpleNamespace

import pytest

import exploration_service as service
import model_power as power


HOST = 'http://127.0.0.1:8771/models/'
HEADERS = {'Origin': service.VIEWER}


@pytest.fixture
def manager(monkeypatch, tmp_path):
    states = {name: 'active' for name in (*power.PORTS, power.WORKER)}
    actions = []

    def control(operation, *args):
        if operation == 'show':
            assert args[1:] == (power.ENGINE, power.REVIEW, power.WORKER)
            return '\n\n'.join(
                f'MainPID={int(state == "active")}\nId={name}\n'
                f'LoadState={"not-found" if state == "missing" else "loaded"}\nActiveState={state}'
                for name, state in states.items())
        assert operation in ('start', 'stop')
        actions.append((operation, *args))
        for unit in args:
            assert unit in states and states[unit] != 'missing'
            states[unit] = 'active' if operation == 'start' else 'inactive'

    monkeypatch.setattr(power, 'systemctl', control)
    monkeypatch.setattr(power, 'PAUSED', tmp_path / 'config/vlm.paused')
    monkeypatch.setattr(power, 'healthy', lambda name: states[name] == 'active')
    monkeypatch.setattr(power, 'memory', lambda: {'free_mib': 16500, 'total_mib': 24576})
    monkeypatch.setattr(service, 'read_robot', lambda path: {})
    monkeypatch.setattr(service, 'power_error', '')
    return service.app.test_client(), states, actions


def switch(client, enabled):
    result = client.post(HOST + 'power', headers=HEADERS, json={'enabled': enabled})
    if result.status_code == 202:
        assert service.MUTEX.acquire(timeout=2)
        service.MUTEX.release()
        result = client.post(HOST + 'status', headers=HEADERS, json={})
    return result


def test_status_and_switch_order_persistence_and_idempotence(manager):
    client, states, actions = manager
    info = client.post(HOST + 'status', headers=HEADERS, json={}).json
    assert info['state'] == 'on' and info['memory']['total_mib'] == 24576
    assert switch(client, True).json == info and not actions
    assert switch(client, False).json['state'] == 'off'
    assert power.PAUSED.is_file()
    assert switch(client, False).json['state'] == 'off'
    assert actions == [('stop', power.WORKER), ('stop', power.ENGINE, power.REVIEW)]
    assert client.post(HOST + 'status', headers=HEADERS, json={}).json['state'] == 'off'
    assert switch(client, True).json == info and not power.PAUSED.exists()
    assert actions[2:] == [('start', power.ENGINE), ('start', power.REVIEW), ('start', power.WORKER)]


@pytest.mark.parametrize('robot', [
    {'passage': {'session_id': 'observing'}}, {'search': {'phase': 'ambiguous'}},
    {'patrol': {'reason': 'search'}}, {'lab_mission': {'active': True}},
])
def test_never_switch_under_an_active_model_session(manager, monkeypatch, robot):
    client, _, actions = manager
    monkeypatch.setattr(service, 'read_robot', lambda path: robot)
    assert switch(client, False).status_code == 409
    assert not actions and not power.PAUSED.exists()


def test_offline_stop_optional_review_and_independent_tasks(manager, monkeypatch):
    client, states, actions = manager
    states[power.REVIEW] = 'missing'

    def offline(path):
        assert path == '/status'
        raise ConnectionRefusedError

    monkeypatch.setattr(service, 'read_robot', offline)
    result = switch(client, False).json
    assert result['state'] == 'off' and not result['review']
    monkeypatch.setattr(service, 'read_robot', lambda path: {'teleop': {'active': True},
                        'follow': {'session_id': 'local'}, 'lab_mission': {'active': False, 'busy': True}})
    assert switch(client, True).json['state'] == 'on'
    assert all(power.REVIEW not in step for step in actions)


def test_failed_resume_releases_partial_load_before_advertising(manager, monkeypatch):
    client, states, actions = manager
    assert switch(client, False).status_code == 200

    def fail_review(name):
        if name == power.REVIEW:
            states[name] = 'failed'
            return False
        return True

    monkeypatch.setattr(power, 'healthy', fail_review)
    assert '8B' in switch(client, True).json['error']
    assert ('start', power.WORKER) not in actions
    assert power.PAUSED.exists() and power.status()['state'] == 'off'
    states[power.REVIEW] = 'active'
    assert power.status()['state'] == 'partial'
    assert switch(client, False).json['state'] == 'off'


def test_browser_disconnect_during_cold_start_and_concurrent_requests(manager, monkeypatch):
    client, _, _ = manager
    started = threading.Event()
    finish = threading.Event()

    def load(enabled, progress):
        progress('8B')
        started.set()
        assert finish.wait(3)

    monkeypatch.setattr(power, 'set_enabled', load)
    try:
        result = client.post(HOST + 'power', headers=HEADERS, json={'enabled': True})
        assert result.status_code == 202 and started.wait(1)
        other = service.app.test_client()
        info = other.post(HOST + 'status', headers=HEADERS, json={}).json
        assert info['state'] == 'starting' and info['loading'] == '8B'
        assert switch(other, False).status_code == 409
        assert other.post(HOST.replace('models/', 'plan'), headers=HEADERS, json={}).status_code == 429
    finally:
        finish.set()
        assert service.MUTEX.acquire(timeout=2)
        service.MUTEX.release()


def test_slow_engines_each_get_their_own_startup_budget(manager, monkeypatch):
    _, states, _ = manager
    power.pause(list(power.PORTS))
    elapsed = 0
    stages = []

    def sleep(seconds):
        nonlocal elapsed
        elapsed += seconds

    monkeypatch.setattr(power, 'time', SimpleNamespace(monotonic=lambda: elapsed, sleep=sleep))
    monkeypatch.setattr(power, 'healthy', lambda name: elapsed >= (100 if name == power.ENGINE else 400))
    power.resume(list(power.PORTS), stages.append)
    assert stages == ['4B', '8B', None] and states[power.WORKER] == 'active'


def test_contention_and_sessions_do_not_allow_arbitrary_service_control(manager):
    client, _, actions = manager
    for path in ('status', 'power'):
        url = HOST + path
        assert client.post(url, json={}).status_code == 403
        assert client.post(url, headers={'Origin': 'https://other.example'}, json={}).status_code == 403
        assert client.post(url, headers={**HEADERS, 'Host': 'other.example'}, json={}).status_code == 403
        assert client.get(url, headers=HEADERS).status_code == 405
        assert client.options(url, headers=HEADERS).headers['Access-Control-Allow-Origin'] == service.VIEWER
    for data in ({}, {'enabled': 0}, {'enabled': 'false'}, {'enabled': False, 'unit': 'other'}, []):
        assert client.post(HOST + 'power', headers=HEADERS, json=data).status_code == 400
    assert client.post(HOST + 'power', headers=HEADERS, data='{"enabled":false}').status_code == 400
    with service.MUTEX:
        assert switch(client, False).status_code == 409
    assert not actions


def test_stale_or_missing_telemetry_never_reports_a_successful_pause(manager, monkeypatch):
    client, states, _ = manager
    monkeypatch.setattr(power, 'healthy', lambda name: False)
    assert power.status()['state'] == 'partial'
    states[power.WORKER] = 'missing'
    assert switch(client, False).status_code == 503
    assert not power.PAUSED.exists()


def test_memory_query_is_optional_and_does_not_use_shell(monkeypatch):
    def unavailable(command, **options):
        assert '--id=0' in command and not options.get('shell') and options['timeout'] <= 2
        raise subprocess.TimeoutExpired(command, 2)

    monkeypatch.setattr(subprocess, 'run', unavailable)
    assert power.memory() is None
