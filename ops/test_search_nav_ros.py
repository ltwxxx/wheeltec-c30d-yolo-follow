"""Exercise the installed Nav2 planner with a synthetic room. Run inside the robot ROS container."""

import argparse
import base64
import json
import math
import os
import sys
import tempfile
import threading
import time
from pathlib import Path

if os.environ.get('ROS_DOMAIN_ID') != '86' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
    raise SystemExit('Use isolated ROS_DOMAIN_ID=86 and ROS_LOCALHOST_ONLY=1')
sys.path.insert(0, '/tmp')
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import LaserScan
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
import room_navigation as nav
from room_grid import RoomGrid


def wait(predicate, seconds, label):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if predicate():
            return
        time.sleep(0.15)
    raise RuntimeError('Timeout: ' + label)


class Scene(Node):
    def __init__(self):
        super().__init__('wheeltec_search_test_scene')
        self.tf = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        self.static.sendTransform(self.transform('base_footprint', 'laser', 0, 0))
        self.laser = self.create_publisher(LaserScan, '/scan', 5)
        self.grid = None
        self.start = [1., 2., 0.]
        self.create_timer(0.08, self.tick)

    def transform(self, parent, child, x, y):
        t = TransformStamped()
        t.header.frame_id = parent
        t.header.stamp = self.get_clock().now().to_msg()
        t.child_frame_id = child
        t.transform.translation.x = float(x)
        t.transform.translation.y = float(y)
        t.transform.rotation.w = 1.0
        return t

    def tick(self):
        self.tf.sendTransform(self.transform('odom_combined', 'base_footprint', 0, 0))
        if self.grid is None:
            return
        scan = LaserScan()
        scan.header.frame_id = 'laser'
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.angle_min = -math.pi
        scan.angle_increment = math.tau / 180
        scan.angle_max = scan.angle_min + 179 * scan.angle_increment
        scan.range_min = 0.05
        scan.range_max = 8.0
        scan.ranges = self.ranges
        self.laser.publish(scan)

    def set_grid(self, g):
        self.ranges = []
        for i in range(180):
            a = self.start[2] - math.pi + i * math.tau / 180
            dist = 0.05
            while dist < 8:
                x, y = g.cell((self.start[0] + dist * math.cos(a), self.start[1] + dist * math.sin(a)))
                if not (0 <= x < g.cells.shape[1] and 0 <= y < g.cells.shape[0]) or g.cells[y, x] != 0:
                    break
                dist += 0.04
            self.ranges.append(dist)
        self.grid = g


def replay_snapshot(path):
    """Independently check the chosen endpoint against the static SLAM snapshot."""
    import cv2

    review = json.loads(path.read_bytes())
    if review.get('preview_only') is not True or not review.get('virtual'):
        raise ValueError('Expected a virtual-origin preview')
    choice = review['verdict']['choice']
    candidate = next(c for c in review['candidates'] if c['id'] == choice)
    snapshot = review['snapshot']
    png = np.frombuffer(base64.b64decode(snapshot['image'], validate=True), np.uint8)
    grid = np.flipud(cv2.imdecode(png, cv2.IMREAD_GRAYSCALE))
    if grid.shape != (snapshot['height'], snapshot['width']):
        raise ValueError('Unexpected map dimensions')
    cells = np.where(grid == 254, 0, np.where(grid == 0, 100, -1)).astype(np.int8)
    room = RoomGrid(cells, snapshot['resolution'], snapshot['origin'])
    return room, review['pose'], candidate['xy']


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--preview', type=Path)
    args = parser.parse_args()
    rclpy.init()
    nav.ROOT = Path(tempfile.mkdtemp(prefix='wheeltec-isolated-nav-'))
    room = nav.RoomNode()
    scene = Scene()
    from rclpy.executors import MultiThreadedExecutor

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(scene)
    executor.add_node(room)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        assert not scene.count_publishers('/cmd_vel')
        for sealed in ((False,) if args.preview else (False, True)):
            if args.preview:
                g, scene.start, goal = replay_snapshot(args.preview)
            else:
                cells = np.zeros((90, 110), np.int8)
                cells[[0, -1], :] = 100
                cells[:, [0, -1]] = 100
                cells[(0 if sealed else 22) : (90 if sealed else 56), 45:51] = 100
                g = RoomGrid(cells, 0.05, [0.0, 0.0, 0.0])
                goal = [4.1, 2.0]
            scene.set_grid(g)
            with room.lock:
                room.mode, room.grid, room.revision = 'mapping', g, 'fixture'
                room.save({'room': [[0, 0], [1, 0], [1, 1], [0, 1]], 'forbidden': [], 'revision': 'fixture'})
            wait(
                lambda: room.grid is not None
                and room.initial.get_subscription_count() > 0
                and room.planner.server_is_ready(),
                35,
                'localization and planner',
            )
            # Lifecycle initialization can lag topic discovery.
            for _ in range(9):
                room.dispatch('/initial', {'pose': scene.start})
                try:
                    wait(lambda: room.ready_pose() is not None, 3, 'initial pose')
                    break
                except RuntimeError:
                    pass
            wait(lambda: room.ready_pose() is not None, 4, 'map to base transform')
            time.sleep(2)
            path = room.plan(goal)['path']
            if args.preview:
                assert path and math.dist(path[-1], goal) < .1, (goal, path[-1:])
                assert all(g.safe(g.cell(xy)) for xy in path)
                print('start', scene.start, 'goal', goal, 'end', path[-1], 'length_m',
                      round(sum(math.dist(a, b) for a, b in zip(path, path[1:])), 3), flush=True)
            elif sealed:
                assert not path, path
            else:
                assert len(path) > 10 and any(y < 1.05 or y > 2.8 for x, y in path), path
                assert all(g.safe(g.cell(xy)) for xy in path)
            print(
                'preview' if args.preview else ('closed' if sealed else 'detour'),
                'path_points',
                len(path),
                'cmd_vel_publishers',
                scene.count_publishers('/cmd_vel'),
                flush=True,
            )
            assert not scene.count_publishers('/cmd_vel')
            with room.lock:
                room.stop_stack()
    finally:
        with room.lock:
            room.stop_stack()
        executor.shutdown()
        room.destroy_node()
        scene.destroy_node()
        rclpy.shutdown()
        print('Diagnostic directory:', nav.ROOT, flush=True)


if __name__ == '__main__':
    main()
