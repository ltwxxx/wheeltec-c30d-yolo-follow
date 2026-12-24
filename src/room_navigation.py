"""ROS-side map and Nav2 path service. The only action client requests paths; this node has no velocity publisher."""

import base64
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener, TransformException
from lab_mjcf import export_mjcf, model_from_grid
from room_grid import RoomGrid

ROOT = Path('/home/wheeltec/ros2_shared_dir/wheeltec-search')
BASE = 'base_footprint'
ODOM = 'odom_combined'


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_msg(x, y, angle):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(angle / 2), math.cos(angle / 2)
    return p


def image_data(grid):
    image = np.flipud(np.where(grid.cells < 0, 205, np.where(grid.cells == 0, 254, 0))).astype(np.uint8)
    return base64.b64encode(cv2.imencode('.png', image)[1]).decode()


class RoomNode(Node):
    def __init__(self):
        super().__init__('wheeltec_room_navigation')
        ROOT.mkdir(exist_ok=True, parents=True)
        self.lock = threading.RLock()
        self.children = []
        self.mode = 'idle'
        self.grid = self.covariance = None
        self.initialized = False
        self.revision = None
        self.stack_id = None
        self.epoch = 0
        self.map_topic = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        qos = QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE
        )
        self.qos = qos
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, qos)
        self.initial = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.path_goal = None

    def on_amcl(self, msg):
        with self.lock:
            if self.mode == 'localize':
                self.covariance = max(msg.pose.covariance[0], msg.pose.covariance[7], msg.pose.covariance[35])

    def on_grid(self, msg, epoch):
        info = msg.info
        if info.width * info.height > 4_000_000 or not info.width or not info.height:
            return
        cells = np.array(msg.data, np.int8).reshape(info.height, info.width)
        origin = info.origin
        grid = RoomGrid(
            cells, info.resolution, [origin.position.x, origin.position.y, yaw(origin.orientation)]
        )
        with self.lock:
            if self.epoch == epoch:
                self.grid = grid
                self.revision = self.stack_id + '-' + str((info.width, info.height, grid.origin, grid.res))

    def stop_stack(self):
        self.epoch += 1
        self.cancel()
        if self.map_topic:
            self.destroy_subscription(self.map_topic)
            self.map_topic = None
        for child in reversed(self.children):
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=2)
        self.children.clear()
        self.mode, self.grid, self.covariance, self.initialized = 'idle', None, None, False
        self.revision = None

    def launch(self, args):
        with (ROOT / 'navigation.log').open('ab') as log:
            self.children.append(
                subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            )

    def current(self):
        pointer = ROOT / 'current'
        if pointer.exists():
            name = pointer.read_text().strip()
            if len(name) == 32 and all(c in '0123456789abcdef' for c in name):
                return ROOT / name
        return None

    def stack(self, mode):
        saved = self.current()
        if mode == 'localize' and saved is None:
            raise ValueError('请先保存房间地图')
        self.stop_stack()
        self.mode = mode
        self.stack_id = uuid.uuid4().hex
        epoch = self.epoch
        self.map_topic = self.create_subscription(
            OccupancyGrid, '/map', lambda msg: self.on_grid(msg, epoch), self.qos
        )
        if mode == 'mapping':
            self.launch(
                [
                    'ros2',
                    'run',
                    'slam_toolbox',
                    'async_slam_toolbox_node',
                    '--ros-args',
                    '--params-file',
                    '/opt/ros/humble/share/slam_toolbox/config/mapper_params_online_async.yaml',
                    '-p',
                    'odom_frame:=' + ODOM,
                    '-p',
                    'base_frame:=' + BASE,
                    # At 10 Hz a scan may still be waiting for its matching
                    # odometry TF when the next scan arrives. Keep original stamps.
                    '-p',
                    'scan_queue_size:=3',
                    '-p',
                    'use_sim_time:=false',
                ]
            )
            return
        # AMCL matches the original room scan. The planner loads a separately masked navigation map.
        params = yaml.safe_load(
            Path('/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml').read_text()
        )
        amcl = params['amcl']['ros__parameters']
        amcl.update(odom_frame_id=ODOM, base_frame_id=BASE, use_sim_time=False)
        costmap = params['global_costmap']['global_costmap']['ros__parameters']
        costmap.update(robot_base_frame=BASE, use_sim_time=False, robot_radius=0.20)
        costmap['static_layer']['map_topic'] = '/search_allowed_map'
        params['planner_server']['ros__parameters']['GridBased'].update(allow_unknown=False, tolerance=0.05)
        for section in params.values():
            if isinstance(section, dict) and 'ros__parameters' in section:
                section['ros__parameters']['use_sim_time'] = False
        cfg = ROOT / 'nav-params.yaml'
        cfg.write_text(yaml.safe_dump(params))
        names = ['map_server', 'search_mask_server', 'amcl', 'planner_server']
        self.launch(
            [
                'ros2',
                'run',
                'nav2_map_server',
                'map_server',
                '--ros-args',
                '-p',
                'yaml_filename:=' + str(saved / 'room.yaml'),
            ]
        )
        self.launch(
            [
                'ros2',
                'run',
                'nav2_map_server',
                'map_server',
                '--ros-args',
                '-r',
                '__node:=search_mask_server',
                '-p',
                'topic_name:=/search_allowed_map',
                '-p',
                'yaml_filename:=' + str(saved / 'allowed.yaml'),
            ]
        )
        for pkg, exe in [('nav2_amcl', 'amcl'), ('nav2_planner', 'planner_server')]:
            self.launch(['ros2', 'run', pkg, exe, '--ros-args', '--params-file', str(cfg)])
        self.launch(
            [
                'ros2',
                'run',
                'nav2_lifecycle_manager',
                'lifecycle_manager',
                '--ros-args',
                '-r',
                '__node:=search_lifecycle',
                '-p',
                'autostart:=true',
                '-p',
                'node_names:=[' + ', '.join(names) + ']',
            ]
        )

    def save(self, data):
        if self.mode != 'mapping' or self.grid is None or data.get('revision') != self.revision:
            raise ValueError('请刷新建图预览并重新圈定范围')
        grid = self.grid
        restricted = grid.restrict(data.get('room'), data.get('forbidden', []))
        if not restricted.regions():
            raise ValueError('区域内没有可用观察位置')
        folder = ROOT / uuid.uuid4().hex
        folder.mkdir()
        for name, g in [('room', grid), ('allowed', restricted)]:
            pixels = np.flipud(np.where(g.cells < 0, 205, np.where(g.cells == 0, 254, 0))).astype(np.uint8)
            if not cv2.imwrite(str(folder / (name + '.pgm')), pixels):
                raise OSError('地图写入失败')
            (folder / (name + '.yaml')).write_text(
                yaml.safe_dump(
                    dict(
                        image=name + '.pgm',
                        mode='trinary',
                        resolution=g.res,
                        origin=g.origin,
                        negate=0,
                        occupied_thresh=0.65,
                        free_thresh=0.196,
                    )
                )
            )
        (folder / 'zones.json').write_text(
            json.dumps(dict(room=data['room'], forbidden=data.get('forbidden', [])))
        )
        pointer = ROOT / 'next'
        pointer.write_text(folder.name)
        pointer.replace(ROOT / 'current')
        self.stack('localize')

    def pose(self):
        try:
            for child, parent in [(BASE, ODOM), ('laser', BASE), (ODOM, 'map')]:
                if not self.buffer.can_transform(parent, child, Time()):
                    return None
            tf = self.buffer.lookup_transform('map', BASE, Time())
            age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
            if not -1.1 <= age <= 0.6:
                return None
            p = tf.transform.translation
            return [p.x, p.y, yaw(tf.transform.rotation)]
        except TransformException:
            return None

    def ready_pose(self):
        if (
            self.mode != 'localize'
            or not self.initialized
            or self.covariance is None
            or self.covariance > 0.15
        ):
            return None
        return self.pose()

    def cancel(self):
        self.epoch_plan = getattr(self, 'epoch_plan', 0) + 1
        if self.path_goal:
            self.path_goal.cancel_goal_async()
        self.path_goal = None

    def plan(self, xy):
        with self.lock:
            if self.ready_pose() is None or not self.planner.server_is_ready():
                raise ValueError('定位或规划服务未就绪')
            self.cancel()
            generation = self.epoch_plan
            req = ComputePathToPose.Goal()
            req.goal = pose_msg(*xy, 0)
            req.planner_id = 'GridBased'
            future = self.planner.send_goal_async(req)

        def wait(future):
            done = threading.Event()
            future.add_done_callback(lambda _: done.set())
            if not done.wait(2):
                raise TimeoutError('规划超时')
            return future.result()

        goal = wait(future)
        with self.lock:
            if not goal.accepted:
                raise ValueError('规划器拒绝目标')
            if generation != self.epoch_plan:
                goal.cancel_goal_async()
                raise ValueError('规划已取消')
            self.path_goal = goal
        result = wait(goal.get_result_async())
        with self.lock:
            if generation != self.epoch_plan:
                raise ValueError('规划已取消')
            self.path_goal = None
        if result.status != 4:
            return {'path': []}
        return {'path': [[p.pose.position.x, p.pose.position.y] for p in result.result.path.poses]}

    def dispatch(self, path, data):
        if path == '/plan':
            xy = data.get('xy')
            if (
                not isinstance(xy, list)
                or len(xy) != 2
                or not all(type(v) in (int, float) and math.isfinite(v) for v in xy)
            ):
                raise ValueError('目标位置无效')
            return self.plan(xy)
        if path in ('/model', '/export'):
            with self.lock:
                grid = self.grid
            if grid is None:
                raise ValueError('等待 SLAM 地图；请先开始建图或载入已存地图')
            options = data or {}
            if not isinstance(options, dict):
                raise ValueError('场景参数无效')
            height = options.get('wall_height', 2.5)
            thickness = options.get('wall_thickness', 0.08)
            if path == '/model':
                return model_from_grid(grid.cells, grid.res, grid.origin, height, thickness)
            return export_mjcf(grid.cells, grid.res, grid.origin, height, thickness, options.get('cloud'))
        with self.lock:
            if path == '/state':
                return dict(
                    mode=self.mode,
                    pose=self.ready_pose(),
                    saved=self.current() is not None,
                    revision=self.revision,
                )
            if path == '/map':
                if self.grid is None:
                    raise ValueError('等待地图')
                grid = self.grid
                if self.mode == 'localize':
                    zones = json.loads((self.current() / 'zones.json').read_text())
                    grid = grid.restrict(zones['room'], zones['forbidden'])
                h, w = grid.cells.shape
                return dict(
                    image=image_data(grid),
                    width=w,
                    height=h,
                    origin=grid.origin,
                    resolution=grid.res,
                    revision=self.revision,
                    mode=self.mode,
                )
            if path in ('/mapping', '/localize'):
                self.stack('mapping' if path == '/mapping' else 'localize')
            elif path == '/save':
                self.save(data)
            elif path == '/initial':
                if (
                    self.mode != 'localize'
                    or self.grid is None
                    or self.initial.get_subscription_count() == 0
                    or not self.planner.server_is_ready()
                ):
                    raise ValueError('等待 AMCL 就绪')
                x, y, angle = data['pose']
                if not all(math.isfinite(v) for v in (x, y, angle)) or not self.grid.safe(
                    self.grid.cell((x, y))
                ):
                    raise ValueError('请在地图空地选择起点')
                msg = PoseWithCovarianceStamped()
                p = pose_msg(x, y, angle)
                msg.header = p.header
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.pose.pose = p.pose
                msg.pose.covariance[0] = msg.pose.covariance[7] = 0.04
                msg.pose.covariance[35] = 0.08
                self.covariance = None
                self.initial.publish(msg)
                self.initialized = True
            elif path == '/cancel':
                self.cancel()
            elif path == '/idle':
                self.stop_stack()
            else:
                raise ValueError('未知地图操作')
            return {'ok': True}


def main():
    rclpy.init()
    node = RoomNode()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            self.reply(None)

        def do_POST(self):
            length = int(self.headers.get('Content-Length', 0))
            body_limit = 512 * 1024 if self.path == '/export' else 32768
            if not 0 < length <= body_limit:
                return self.send_error(400)
            try:
                data = json.loads(self.rfile.read(length))
            except ValueError:
                return self.send_error(400)
            self.reply(data)

        def reply(self, data):
            try:
                if data is None and self.path not in ('/state', '/map', '/model'):
                    raise ValueError('无效方法')
                if data is not None and self.path in ('/state', '/map'):
                    raise ValueError('无效方法')
                result = node.dispatch(self.path, data)
                code = 200
            except (OSError, RuntimeError, ValueError, KeyError, TypeError) as e:
                result, code = {'error': str(e)}, 409
            body = json.dumps(result, allow_nan=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except OSError:
                pass

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(('127.0.0.1', 18770), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        rclpy.spin(node)
    finally:
        server.shutdown()
        with node.lock:
            node.stop_stack()
        node.destroy_node()


if __name__ == '__main__':
    main()
