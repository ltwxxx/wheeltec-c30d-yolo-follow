"""Exercise ROS timer/watchdog on an isolated topic; never publishes to /cmd_vel."""
import json
from pathlib import Path
import sys
import time
import hashlib
from types import SimpleNamespace
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist

source = Path(sys.argv[1] if len(sys.argv) > 1 else '/tmp/follow_actuator.py')
root = source.parents[1] if source.parent.name == 'follow_bridges' else source.parent
sys.path.insert(0, str(root.resolve()))
from follow_bridges.follow_actuator import Actuator, COMMAND_TIMEOUT_S

implementation = root / 'follow_bridges' / 'follow_actuator.py'

topic = '/codex_validation/cmd_vel'
timer_calls = []


class ObservedActuator(Actuator):
    def tick(self):
        timer_calls.append(time.monotonic())
        super().tick()


rclpy.init(args=['--ros-args', '-r', '/cmd_vel:=' + topic, '-r', '__node:=codex_watchdog_validation'])
bridge = ObservedActuator()
observer = Node('codex_watchdog_observer', use_global_arguments=False)
messages = []
observer.create_subscription(Twist, topic,
                             lambda message: messages.append((time.monotonic(), message.linear.x, message.angular.z)), 10)
executor = SingleThreadedExecutor()
executor.add_node(bridge)
executor.add_node(observer)


def send_stationary_odometry():
    bridge.odometry = (time.monotonic(), 0., 0.)


observer.create_timer(.05, send_stationary_odometry)


def spin_for(seconds):
    until = time.monotonic() + seconds
    while time.monotonic() < until:
        executor.spin_once(timeout_sec=.005)


try:
    assert bridge.publisher.topic_name == topic, 'Refusing: publisher was not remapped away from the chassis'
    spin_for(1.)
    assert bridge.publisher.get_subscription_count() == 1, 'Unexpected topic subscribers'
    elapsed = []
    timer_calls.clear()
    modes = ('automatic', 'manual_forward', 'manual_reverse') * 4 + ('pivot_left', 'pivot_right')
    observed_commands = {}
    manual_speeds, automatic_speeds, low_voltage_trials = [], [], 0
    for trial, mode in enumerate(modes):
        manual = mode != 'automatic'
        low_voltage = manual and trial % 6 >= 3 and not bridge.health()['manual_limits']['low_voltage_protection']
        bridge.battery.samples.clear()
        bridge.battery.low_since = bridge.battery.recovery_since = None
        bridge.battery.latched = low_voltage
        bridge.on_battery_voltage(SimpleNamespace(data=10.3 if low_voltage else 11.4))
        bridge.odometry = (time.monotonic(), 0., 0.)
        messages.clear()
        arm_id = bridge.arm(manual=manual)
        health = bridge.health()
        limits = health['manual_limits']
        direction = -1 if mode in ('manual_reverse', 'pivot_right') else 1
        forward = direction * limits['linear_mps'] if manual else health['available_forward_mps']
        turn = direction * limits['turn_rad_s'] if manual else health['max_turn_rad_s']
        if mode in ('pivot_left', 'pivot_right'):
            forward, turn = 0., direction * limits['spin_rad_s']
        requested = forward if manual else health['max_forward_mps']
        if low_voltage:
            assert health['battery']['latched'] and health['available_forward_mps'] == 0. and forward != 0.
            low_voltage_trials += 1
        started = time.monotonic()
        bridge.accept({'active': True, 'plan_at': started, 'arm_id': arm_id, 'forward_mps': requested, 'turn_rad_s': turn})
        spin_for(.42)
        moving = [sample for sample in messages if sample[1:] == (forward, turn)]
        assert moving, 'Test topic did not observe the signed drive command'
        observed_commands[mode] = moving[0][1:]
        (manual_speeds if manual else automatic_speeds).append(moving[0][1])
        zeros = [at for at, v, w in messages if at > moving[-1][0] and v == 0 and w == 0]
        assert zeros and not bridge.active
        assert bridge.stop_reason == '指令看门狗超时'
        elapsed.append((zeros[0] - started) * 1000)
        spin_for(.013 * (trial % 3))
    jitter = max(abs((b - a) * 1000 - 50.) for a, b in zip(timer_calls, timer_calls[1:]))
    result = {'scope': 'ROS loop timing on isolated /codex_validation/cmd_vel; no chassis motion',
              'watchdog_s': COMMAND_TIMEOUT_S, 'trials': len(elapsed), 'manual_reverse_trials': modes.count('manual_reverse'),
              'manual_speeds_mps': sorted(set(manual_speeds)), 'automatic_speeds_mps': sorted(set(automatic_speeds)),
              'low_voltage_manual_trials': low_voltage_trials, 'observed_commands': observed_commands,
              'zero_observed_ms': elapsed,
              'actuator_sha256': hashlib.sha256(implementation.read_bytes()).hexdigest(),
              'timer_intervals': len(timer_calls) - 1, 'timer_period_ms': 50.,
              'max_timer_jitter_ms': jitter, 'passed_100ms_jitter': jitter < 100,
              'max_timeout_overshoot_ms': max(elapsed) - COMMAND_TIMEOUT_S * 1000,
              'passed_100ms_overshoot': max(elapsed) - COMMAND_TIMEOUT_S * 1000 < 100,
              'max_zero_observed_ms': max(elapsed), 'passed_350ms': max(elapsed) <= 350}
    Path('/tmp/wheeltec-watchdog-validation.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))
    assert result['passed_350ms'] and result['passed_100ms_overshoot'] and result['passed_100ms_jitter']
finally:
    bridge.stop()
    spin_for(.1)
    executor.shutdown()
    observer.destroy_node()
    bridge.destroy_node()
    rclpy.shutdown()
