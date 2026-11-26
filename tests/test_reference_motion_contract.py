import importlib.util
from pathlib import Path
import sys
import time
import types

import pytest


MODULE_PATH = (Path(__file__).resolve().parents[1] / 'reference' / 'ros2_ws' / 'src'
               / 'follow_motion' / 'follow_motion' / 'motion_node.py')


class Float32:
    def __init__(self, data=0.0):
        self.data = data


class Twist:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0)
        self.angular = types.SimpleNamespace(z=0.0)


class FakeTime:
    def __init__(self, seconds):
        self.nanoseconds = int(seconds * 1e9)

    def __sub__(self, other):
        return FakeTime((self.nanoseconds - other.nanoseconds) / 1e9)


class FakeClock:
    def now(self):
        return FakeTime(10.0)


class FakeLogger:
    def __init__(self):
        self.warnings = []

    def info(self, message):
        pass

    def warn(self, message):
        self.warnings.append(message)


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeNode:
    def __init__(self, name):
        self.name = name
        self.parameters = {}
        self.subscriptions = []
        self.publisher = None
        self.logger = FakeLogger()
        self.clock = FakeClock()

    def declare_parameter(self, name, default):
        self.parameters[name] = default

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self.parameters[name])

    def add_on_set_parameters_callback(self, callback):
        self.callback = callback

    def create_subscription(self, message_type, topic, callback, qos):
        self.subscriptions.append((message_type, topic, callback, qos))

    def create_publisher(self, message_type, topic, qos):
        self.publisher = FakePublisher()
        return self.publisher

    def create_timer(self, period, callback):
        pass

    def get_logger(self):
        return self.logger

    def get_clock(self):
        return self.clock


@pytest.fixture
def motion_module(monkeypatch):
    modules = {
        'rclpy': {},
        'rclpy.node': {'Node': FakeNode},
        'rclpy.qos': {'qos_profile_sensor_data': object()},
        'follow_msgs': {},
        'follow_msgs.msg': {'TrackArray': object},
        'geometry_msgs': {},
        'geometry_msgs.msg': {'Twist': Twist},
        'sensor_msgs': {},
        'sensor_msgs.msg': {'LaserScan': object},
        'std_msgs': {},
        'std_msgs.msg': {'Float32': Float32},
    }
    for name, attributes in modules.items():
        module = types.ModuleType(name)
        module.__dict__.update(attributes)
        monkeypatch.setitem(sys.modules, name, module)
    spec = importlib.util.spec_from_file_location('reference_follow_motion', MODULE_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def valid_target(node):
    node._tracks = types.SimpleNamespace(
        primary_track_id=1,
        tracks=[types.SimpleNamespace(track_id=1, distance_m=2.0, center_x_ratio=0.5)])
    node._tracks_ts = FakeTime(10.0)
    node._scan_front_m = 2.0
    node._scan_ts = FakeTime(10.0)


def test_motion_node_uses_vehicle_voltage_topic_and_message(motion_module):
    node = motion_module.MotionNode()
    voltage_subscriptions = [item for item in node.subscriptions if item[1] == '/PowerVoltage']
    assert len(voltage_subscriptions) == 1
    assert voltage_subscriptions[0][0] is Float32
    assert all(item[1] != 'battery' for item in node.subscriptions)

    node._on_battery(Float32(12.4))
    status = node.battery.status(time.monotonic())
    assert status['voltage'] == 12.4
    assert status['limit_mps'] == 0.25


def test_motion_node_stops_without_usable_battery_data(motion_module):
    node = motion_module.MotionNode()
    valid_target(node)
    node._decide()

    command = node.publisher.messages[-1]
    assert command.linear.x == 0.0
    assert command.angular.z == 0.0
    assert node.logger.warnings[-1] == 'STOP: 等待电池电压数据'


def test_motion_node_honors_latched_low_voltage_stop(motion_module):
    node = motion_module.MotionNode()
    valid_target(node)
    node.battery.status = lambda now: {
        'limit_mps': 0.0,
        'reason': '低电压保护，请充电后重新启动',
    }
    node._decide()

    command = node.publisher.messages[-1]
    assert command.linear.x == 0.0
    assert command.angular.z == 0.0
    assert node.logger.warnings[-1] == 'STOP: 低电压保护，请充电后重新启动'


def test_motion_node_applies_low_voltage_speed_limit(motion_module):
    node = motion_module.MotionNode()
    valid_target(node)
    node.battery.status = lambda now: {
        'limit_mps': 0.10,
        'reason': '电池电压偏低',
    }
    node._decide()

    assert node.publisher.messages[-1].linear.x == pytest.approx(0.10)
