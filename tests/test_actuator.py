"""ROS stub exercises real actuator logic without accessing a robot."""
from dataclasses import replace
import sys
import types
import pytest


@pytest.fixture
def actuator(monkeypatch):
    class Twist:
        def __init__(self):
            self.linear = types.SimpleNamespace(x=0.)
            self.angular = types.SimpleNamespace(z=0.)
    class Publisher:
        def __init__(self):
            self.messages = []
        def get_subscription_count(self):
            return 1
        def publish(self, message):
            self.messages.append((message.linear.x, message.angular.z))
    class Node:
        def __init__(self, name):
            pass
        def create_publisher(self, *args):
            return Publisher()
        def create_subscription(self, *args):
            pass
        def create_timer(self, *args):
            pass
        def declare_parameter(self, name, default):
            return types.SimpleNamespace(value=default)
        def get_parameter(self, name):
            return types.SimpleNamespace(value={'command_topic': '/cmd_vel',
                                                'battery_voltage_topic': '/PowerVoltage',
                                                'odometry_topic': '/odom',
                                                'http_port': 18768}[name])
    for package, names in {'rclpy': {}, 'rclpy.node': {'Node': Node},
                           'geometry_msgs': {}, 'geometry_msgs.msg': {'Twist': Twist},
                           'nav_msgs': {}, 'nav_msgs.msg': {'Odometry': object},
                           'std_msgs': {}, 'std_msgs.msg': {'Float32': object}}.items():
        module = types.ModuleType(package)
        module.__dict__.update(names)
        monkeypatch.setitem(sys.modules, package, module)
    import follow_bridges.follow_actuator as module
    clock = [10.]
    monkeypatch.setattr(module.time, 'monotonic', lambda: clock[0])
    bridge = module.Actuator()
    bridge.on_battery_voltage(types.SimpleNamespace(data=11.4))
    bridge.odometry = (10., 0., 0.)
    return bridge, clock


def test_watchdog_zero_within_350ms_and_stop_publishes_synchronously(actuator):
    bridge, clock = actuator
    bridge.arm()
    bridge.accept({'active': True, 'plan_at': clock[0], 'arm_id': bridge.arm_id, 'forward_mps': .25, 'turn_rad_s': .2})
    bridge.tick()
    assert bridge.publisher.messages[-1] == (.07, .2)
    clock[0] = 10.301
    bridge.tick()
    assert bridge.publisher.messages[-1] == (0., 0.)
    assert not bridge.active
    bridge.accept({'active': True, 'plan_at': clock[0], 'arm_id': bridge.arm_id, 'forward_mps': .1, 'turn_rad_s': .1})
    bridge.stop()
    assert bridge.publisher.messages[-1] == (0., 0.)
    bridge.tick()
    assert bridge.publisher.messages[-1] == (0., 0.)


def test_voltage_latch_stops_rotation_as_well_as_translation(actuator):
    bridge, clock = actuator
    bridge.arm()
    bridge.accept({'active': True, 'plan_at': clock[0], 'arm_id': bridge.arm_id, 'forward_mps': .1, 'turn_rad_s': .2})
    for i in range(1, 51):
        clock[0] = 10. + i*.1
        bridge.odometry = (clock[0], 0., 0.)
        bridge.on_battery_voltage(types.SimpleNamespace(data=10.3))
        if not bridge.battery.latched:
            bridge.accept({'active': True, 'plan_at': clock[0], 'arm_id': bridge.arm_id, 'forward_mps': .1, 'turn_rad_s': .2})
        bridge.tick()
    assert bridge.battery.latched
    with pytest.raises(RuntimeError):
        bridge.accept({'active': True, 'plan_at': clock[0], 'arm_id': bridge.arm_id, 'forward_mps': 0., 'turn_rad_s': .2})
    bridge.tick()
    assert bridge.publisher.messages[-1] == (0., 0.)


def test_recovered_voltage_clears_stop_without_restoring_any_automatic_commands(actuator):
    bridge, clock = actuator
    old = bridge.arm()
    request = dict(active=True, arm_id=old, plan_at=clock[0], forward_mps=.04, turn_rad_s=.1)
    bridge.accept(request)

    def samples(voltage, count, *, moving=False, stale=False):
        for _ in range(count):
            clock[0] += .1
            bridge.odometry = (clock[0] - (1. if stale else 0.), .02 if moving else 0., 0.)
            bridge.on_battery_voltage(types.SimpleNamespace(data=voltage))
            bridge.tick()

    samples(10.3, 50)
    assert bridge.battery.latched and not bridge.active and bridge.arm_id is None
    samples(11.2, 42)
    assert bridge.battery.latched
    samples(10.7, 15)
    samples(11.2, 45)
    assert bridge.battery.latched
    samples(11.2, 20, moving=True)
    samples(11.2, 10, stale=True)
    assert bridge.battery.latched
    samples(float('nan'), 1)
    assert bridge.battery.latched
    samples(11.2, 2)
    assert not bridge.battery.latched and not bridge.active and bridge.arm_id is None
    assert bridge.publisher.messages[-1] == (0., 0.)
    with pytest.raises(RuntimeError, match='指令已失效'):
        bridge.accept(dict(request, plan_at=clock[0]))
    new = bridge.arm()
    assert new != old
    bridge.accept(dict(request, arm_id=new, plan_at=clock[0]))
    bridge.tick()
    assert bridge.publisher.messages[-1] == (.04, .1)


def test_stale_battery_or_odometry_cannot_report_ready_or_allow_motion(actuator):
    bridge, clock = actuator
    assert bridge.health()['ok']
    clock[0] = 16.
    assert not bridge.health()['ok']
    with pytest.raises(RuntimeError):
        bridge.accept({'active': True, 'plan_at': clock[0], 'arm_id': bridge.arm_id, 'forward_mps': .1, 'turn_rad_s': 0.})


def test_only_manual_lease_can_reverse_and_its_watchdog_remains_active(actuator):
    bridge, clock = actuator
    command = dict(active=True, arm_id=bridge.arm(), plan_at=clock[0], forward_mps=-.25, turn_rad_s=1.)
    with pytest.raises(ValueError):
        bridge.accept(command)
    command['arm_id'] = bridge.arm(manual=True)
    for forward, turn in ((-.26, 0.), (.26, 0.), (.25, 1.01), (-.25, -1.01), (0., 1.81), (0., -1.81)):
        with pytest.raises(ValueError):
            bridge.accept(dict(command, forward_mps=forward, turn_rad_s=turn))
    bridge.accept(command)
    bridge.tick()
    assert bridge.publisher.messages[-1] == (-.25, 1.)
    clock[0] += .3
    bridge.tick()
    assert bridge.publisher.messages[-1] == (0., 0.)
    bridge.stop()
    with pytest.raises(RuntimeError):
        bridge.accept(dict(command, plan_at=clock[0]))
    with pytest.raises(ValueError):
        bridge.accept(dict(command, arm_id=bridge.arm(), plan_at=clock[0]))


@pytest.mark.parametrize('direction', [-1, 1])
def test_fast_pivot_requires_manual_takeover_and_fresh_stationary_odometry(actuator, direction):
    bridge, clock = actuator
    normal = bridge.arm()
    pivot = dict(active=True, plan_at=clock[0], forward_mps=0., turn_rad_s=direction*1.8)
    for rate in (1., 1.8):
        with pytest.raises(ValueError):
            bridge.accept(dict(pivot, arm_id=normal, mode='teleop', turn_rad_s=direction*rate))
    manual = bridge.arm(manual=True)
    bridge.odometry = (clock[0], .2, 0.)
    bridge.accept(dict(pivot, arm_id=manual))
    bridge.tick()
    assert bridge.publisher.messages[-1] == (0., direction*1.)
    bridge.odometry = (clock[0]-.3, 0., 0.)
    bridge.tick()
    assert bridge.publisher.messages[-1] == (0., direction*1.)
    bridge.odometry = (clock[0], 0., 0.)
    bridge.tick()
    assert bridge.publisher.messages[-1] == (0., direction*1.8)
    bridge.stop()
    assert bridge.publisher.messages[-1] == (0., 0.)
    new_lease = bridge.arm()
    with pytest.raises(RuntimeError):
        bridge.accept(dict(pivot, arm_id=manual))
    bridge.accept(dict(pivot, arm_id=new_lease, turn_rad_s=direction*.25))
    bridge.tick()
    assert bridge.publisher.messages[-1] == (0., direction*.25)


@pytest.mark.parametrize('protected,commissioned,voltage,limit,auto_limit,reason', [
    (False, False, 11.4, .25, .07, ''),
    (False, False, 10.65, .25, .07, ''),
    (False, True, 10.65, .25, .10, ''),
    (True, False, 11.4, .25, .07, ''),
    (True, False, 10.65, .10, .07, '电池电压偏低'),
])
def test_manual_limits_match_signed_output_and_configured_steering(
        actuator, monkeypatch, protected, commissioned, voltage, limit, auto_limit, reason):
    import follow_bridges.follow_actuator as module
    bridge, clock = actuator
    monkeypatch.setattr(module, 'SETTINGS', replace(module.SETTINGS, braking_verified=commissioned,
                                                    teleop_low_voltage_protection=protected, teleop_max_turn_rad_s=.21,
                                                    teleop_max_spin_rad_s=.4))
    clock[0] += 1.2
    bridge.odometry = (clock[0], 0., 0.)
    bridge.on_battery_voltage(types.SimpleNamespace(data=voltage))
    lease = bridge.arm(manual=True)
    assert bridge.health()['available_forward_mps'] == auto_limit
    assert bridge.health()['manual_limits'] == dict(linear_mps=limit, turn_rad_s=.21, spin_rad_s=.4, reason=reason,
                                                    low_voltage_protection=protected)
    for direction in (1, -1):
        clock[0] += .01
        command = dict(active=True, arm_id=lease, plan_at=clock[0], forward_mps=direction*.25)
        with pytest.raises(ValueError):
            bridge.accept(dict(command, turn_rad_s=direction*.22))
        bridge.accept(dict(command, turn_rad_s=direction*.21))
        bridge.tick()
        assert bridge.publisher.messages[-1] == (direction*limit, direction*.21)
    bridge.battery.latched = True
    bridge.tick()
    limits = bridge.health()['manual_limits']
    assert bridge.health()['available_forward_mps'] == 0.
    if protected:
        assert limits['linear_mps'] == limits['turn_rad_s'] == limits['spin_rad_s'] == 0. and limits['reason']
        assert bridge.publisher.messages[-1] == (0., 0.)
    else:
        assert limits['linear_mps'] == .25 and limits['reason'] == ''
        assert bridge.publisher.messages[-1] == (-.25, -.21)
    clock[0] += 6.
    bridge.odometry = (clock[0], 0., 0.)
    bridge.tick()
    assert bridge.health()['manual_limits']['linear_mps'] == 0.
    assert bridge.publisher.messages[-1] == (0., 0.)
    with pytest.raises(RuntimeError, match='电压数据'):
        bridge.arm(manual=True)


def test_low_voltage_manual_takeover_does_not_release_the_automatic_stop(actuator):
    bridge, clock = actuator
    for _ in range(50):
        clock[0] += .1
        bridge.on_battery_voltage(types.SimpleNamespace(data=10.3))
    assert bridge.battery.latched
    with pytest.raises(RuntimeError, match='低电压'):
        bridge.arm()
    lease = bridge.arm(manual=True)
    assert bridge.battery.latched
    bridge.odometry = (clock[0], 0., 0.)
    command = dict(active=True, arm_id=lease, plan_at=clock[0], forward_mps=.25, turn_rad_s=.25)
    bridge.accept(command)
    bridge.tick()
    assert bridge.publisher.messages[-1] == (.25, .25)
    bridge.stop()
    assert bridge.battery.latched and bridge.publisher.messages[-1] == (0., 0.)
    with pytest.raises(RuntimeError, match='低电压'):
        bridge.arm()
    for _ in range(65):
        clock[0] += .1
        bridge.on_battery_voltage(types.SimpleNamespace(data=11.4))
    bridge.arm(manual=True)
    assert bridge.battery.latched and bridge.health()['available_forward_mps'] == 0.
    bridge.stop()
    normal = bridge.arm()
    bridge.odometry = (clock[0], 0., 0.)
    with pytest.raises(RuntimeError, match='指令已失效'):
        bridge.accept(dict(command, plan_at=clock[0]))
    bridge.accept(dict(command, plan_at=clock[0], arm_id=normal, mode='teleop'))
    bridge.tick()
    assert bridge.publisher.messages[-1] == (.07, .25)


def test_arm_and_stop_accept_empty_http_bodies(actuator):
    import http.client
    import json
    import threading
    import urllib.error
    import urllib.request
    import follow_bridges.follow_actuator as module

    class HttpActuator:
        def __init__(self):
            self.calls = []
            self.ready = False

        def arm(self):
            self.calls.append('arm')
            return 'arm-1'

        def stop(self):
            self.calls.append('stop')

        def health(self):
            return {'ok': self.ready}

    bridge = HttpActuator()
    server = module.ThreadingHTTPServer(('127.0.0.1', 0), module.handler(bridge))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        for endpoint in ('arm', 'stop'):
            request = urllib.request.Request(
                f'http://127.0.0.1:{server.server_port}/{endpoint}', data=b'', method='POST')
            with urllib.request.urlopen(request, timeout=2) as response:
                assert response.status == 200
                expected = {'ok': True, 'arm_id': 'arm-1'} if endpoint == 'arm' else {'ok': True}
                assert json.load(response) == expected
        assert bridge.calls == ['arm', 'stop']

        connection = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=2)
        try:
            connection.request('POST', '/arm', body=b'{}', headers={'Content-Type': 'application/json'})
            response = connection.getresponse()
            assert response.status == 200
            assert json.loads(response.read()) == {'ok': True, 'arm_id': 'arm-1'}
            connection.request('GET', '/health')
            response = connection.getresponse()
            assert response.status == 503
            assert json.loads(response.read()) == {'ok': False}
        finally:
            connection.close()
        assert bridge.calls == ['arm', 'stop', 'arm']

        health_url = f'http://127.0.0.1:{server.server_port}/health'
        with pytest.raises(urllib.error.HTTPError) as error:
            urllib.request.urlopen(health_url, timeout=2)
        assert error.value.code == 503
        bridge.ready = True
        with urllib.request.urlopen(health_url, timeout=2) as response:
            assert response.status == 200
            assert json.load(response) == {'ok': True}
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def test_late_reordered_and_cancelled_commands_cannot_restart_motion(actuator):
    bridge, clock = actuator
    command = dict(active=True, forward_mps=.07, turn_rad_s=0., plan_at=10., arm_id=bridge.arm())
    bridge.accept(command)
    clock[0] += .1
    bridge.accept(dict(active=False, plan_at=clock[0], arm_id=command['arm_id']))
    with pytest.raises(RuntimeError):
        bridge.accept(command)
    clock[0] += .5
    with pytest.raises(RuntimeError):
        bridge.accept(dict(command, plan_at=10.2))
    bridge.stop()
    bridge.arm()
    with pytest.raises(RuntimeError):
        bridge.accept(dict(command, plan_at=clock[0]))
    assert not bridge.active
    assert bridge.sent['forward_mps'] == 0.


def test_odometry_loss_stops_motion_even_with_fresh_battery(actuator):
    bridge, clock = actuator
    arm_id = bridge.arm()
    bridge.odometry = (9.05, 0., 0.)
    bridge.accept(dict(active=True, arm_id=arm_id, plan_at=10., forward_mps=.07, turn_rad_s=.1))
    clock[0] = 10.10
    bridge.tick()
    assert not bridge.active and bridge.publisher.messages[-1] == (0., 0.)
    with pytest.raises(RuntimeError, match="里程计"):
        bridge.accept(dict(active=True, arm_id=arm_id, plan_at=10.10, forward_mps=.07, turn_rad_s=.1))
