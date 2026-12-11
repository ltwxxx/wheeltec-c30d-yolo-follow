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
    for trial in range(10):
        bridge.battery.samples.clear()
        bridge.battery.low_since = bridge.battery.recovery_since = None
        bridge.battery.latched = False
        bridge.on_battery_voltage(SimpleNamespace(data=11.4))
        bridge.odometry = (time.monotonic(), 0., 0.)
        messages.clear()
        reverse = trial % 2 == 1
        arm_id = bridge.arm(manual=True) if reverse else bridge.arm()
        limits = bridge.health()['manual_limits']
        forward, turn = (-limits['linear_mps'], -limits['turn_rad_s']) if reverse else (.07, .1)
        started = time.monotonic()
        bridge.accept({'active': True, 'plan_at': started, 'arm_id': arm_id, 'forward_mps': forward, 'turn_rad_s': turn})
        spin_for(.42)
        moving = [sample for sample in messages if sample[1:] == (forward, turn)]
        assert moving, 'Test topic did not observe the signed drive command'
        zeros = [at for at, v, w in messages if at > moving[-1][0] and v == 0 and w == 0]
        assert zeros and not bridge.active
        assert bridge.stop_reason == '指令看门狗超时'
        elapsed.append((zeros[0] - started) * 1000)
        spin_for(.013 * (trial % 3))
    jitter = max(abs((b - a) * 1000 - 50.) for a, b in zip(timer_calls, timer_calls[1:]))
    result = {'scope': 'ROS loop timing on isolated /codex_validation/cmd_vel; no chassis motion',
              'watchdog_s': COMMAND_TIMEOUT_S, 'trials': len(elapsed), 'manual_reverse_trials': len(elapsed)//2,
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
