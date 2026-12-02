"""Measure passage fault stops on an isolated ROS domain and remapped topic."""
import json
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

sys.path.insert(0, str(Path(sys.argv[1]).resolve()))
from follow_actuator import Actuator
from multimodal import Passage

topic = '/wheeltec_validation/passage_velocity'
assert os.getenv('ROS_LOCALHOST_ONLY') == '1' and os.getenv('ROS_DOMAIN_ID') == '83'
rclpy.init(args=['--ros-args', '-r', '/cmd_vel:='+topic])
bridge = Actuator()
observer = Node('passage_observer')
samples = []
observer.create_subscription(Twist, topic, lambda m: samples.append((time.monotonic(), m.linear.x)), 10)
executor = SingleThreadedExecutor()
executor.add_node(bridge)
executor.add_node(observer)


def spin(seconds):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=.002)


def trial(fault):
    p = Passage()
    now = time.monotonic()
    bridge.stop()
    bridge.on_battery_voltage(SimpleNamespace(data=12.))
    p.beat('sim', now)
    p.start('隔离测试', True, now)
    p.frame = dict(sectors={k: dict(covered_bins=18, clearance_m=1.) for k in ('front','left','rear','right')},
                   captured_at=now+.001, scan_at=now, observation_id='test')
    p.observe(now+.002)
    command = dict(session_id=p.id, worker='sim', seq=1, action='forward', observation_id='test')
    p.decide(command, now+.003)
    lease = bridge.arm()
    trigger = None
    samples.clear()
    while time.monotonic()-now < 1.8:
        t = time.monotonic()
        if trigger is None and any(v>0 for _,v in samples):
            trigger = t
            if fault == 'manual_stop':
                p.stop(t, '人工停止')
                bridge.stop()
            elif fault == 'duplicate':
                try:
                    p.decide(command,t)
                except ValueError:
                    pass
            elif fault == 'obstacle':
                p.frame['sectors']['front']['clearance_m'] = .03
        if fault != 'link_loss' or trigger is None:
            p.beat('sim',t)
        p.frame.update(captured_at=t,scan_at=t-1 if fault=='scan_expired' and trigger else t)
        bridge.odometry = (t,0.,0.)
        v,w = p.velocity(t, dict(ready=True, available_forward_mps=.07,
                                 odometry=dict(age_s=0.,pose=(0.,0.,0.))))
        bridge.accept(dict(arm_id=lease,active=bool(v or w),forward_mps=v,turn_rad_s=w,plan_at=t))
        spin(.045)
        zeros = [at for at,speed in samples if trigger is not None and at>=trigger and speed==0]
        if zeros:
            elapsed=(zeros[0]-trigger)*1000
            assert elapsed <= (1000 if fault=='model_stall' else 350), (fault,elapsed)
            return round(elapsed,2)
    raise AssertionError(fault)


try:
    spin(1.)
    assert bridge.publisher.topic_name==topic and bridge.publisher.get_subscription_count()==1
    results={fault:[trial(fault) for _ in range(3)] for fault in
             ('link_loss','model_stall','duplicate','scan_expired','manual_stop','obstacle')}
    print(json.dumps(dict(version='2.1.0',domain=83,topic=topic,fault_to_zero_ms=results)))
finally:
    bridge.stop()
    executor.shutdown()
    bridge.destroy_node()
    observer.destroy_node()
    rclpy.shutdown()
