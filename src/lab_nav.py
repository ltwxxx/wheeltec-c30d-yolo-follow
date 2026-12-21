"""One snapshot, one isolated Nav2 ComputePathToPose request, no controller."""

import base64
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


def compute(job):
    if os.environ.get('ROS_DOMAIN_ID') != '68' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('补图规划必须在本机隔离域运行')
    import rclpy
    import yaml
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from lifecycle_msgs.srv import ChangeState
    from nav_msgs.msg import OccupancyGrid
    from nav2_msgs.action import ComputePathToPose
    from nav2_msgs.srv import GetCostmap
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from tf2_ros import StaticTransformBroadcaster

    width, height = job['shape']
    cells = base64.b64decode(job['cells'], validate=True)
    if not 0 < width * height == len(cells) <= 400_000 or set(cells) - {0, 100}:
        raise ValueError('无效的规划栅格')
    params = yaml.safe_load(Path('/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml').read_text())
    planning = params['planner_server']['ros__parameters']
    planning['use_sim_time'] = False
    planning['GridBased'].update(allow_unknown=False, tolerance=0.0, use_astar=True)
    cost = params['global_costmap']['global_costmap']['ros__parameters']
    # The input is a centre-space mask already inflated for the entire vehicle.
    cost.update(use_sim_time=False, robot_radius=.01, footprint_padding=0., plugins=['static_layer'],
                resolution=job['resolution'], update_frequency=5., global_frame='map',
                robot_base_frame='survey_base')
    cost['static_layer'].update(map_topic='/survey_grid', map_subscribe_transient_local=True)
    rclpy.init()
    node = rclpy.create_node('survey_snapshot')
    deadline = time.monotonic() + 18.

    def wait(future):
        rclpy.spin_until_future_complete(node, future, timeout_sec=max(.01, deadline - time.monotonic()))
        if not future.done():
            raise TimeoutError('Nav2 规划超时')
        return future.result()

    def pose(x, y, angle=0.):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(angle / 2), math.cos(angle / 2)
        return p

    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.header.stamp = node.get_clock().now().to_msg()
    grid.info.resolution = job['resolution']
    grid.info.width, grid.info.height = width, height
    grid.info.origin = pose(*job['origin']).pose
    grid.data = list(cells)
    pub = node.create_publisher(OccupancyGrid, '/survey_grid',
                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    pub.publish(grid)
    start = pose(*job['start'])
    tf = TransformStamped()
    tf.header, tf.child_frame_id = grid.header, 'survey_base'
    tf.transform.translation.x, tf.transform.translation.y = start.pose.position.x, start.pose.position.y
    tf.transform.rotation = start.pose.orientation
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(tf)
    with tempfile.TemporaryDirectory(prefix='lab-nav-') as directory:
        cfg = Path(directory) / 'nav.yaml'
        cfg.write_text(yaml.safe_dump({name: params[name] for name in ('planner_server', 'global_costmap')}))
        server = subprocess.Popen(['/opt/ros/humble/lib/nav2_planner/planner_server',
                                   '--ros-args', '--params-file', str(cfg), '--log-level', 'warn'],
                                  stdout=sys.stderr, stdin=subprocess.DEVNULL)
        try:
            change = node.create_client(ChangeState, '/planner_server/change_state')
            if not change.wait_for_service(timeout_sec=6):
                raise TimeoutError('Nav2 未就绪')
            for transition in (1, 3):  # configure, activate
                req = ChangeState.Request()
                req.transition.id = transition
                if not wait(change.call_async(req)).success:
                    raise RuntimeError('Nav2 激活失败')
            costmap = node.create_client(GetCostmap, '/global_costmap/get_costmap')
            if not costmap.wait_for_service(timeout_sec=2):
                raise RuntimeError('Nav2 地图未就绪')
            while True:
                m = wait(costmap.call_async(GetCostmap.Request())).map
                if (m.metadata.size_x, m.metadata.size_y) == (width, height):
                    if all((a == 0) == (b == 0) for a, b in zip(m.data, cells)):
                        break
                if time.monotonic() >= deadline:
                    raise ValueError('Nav2 地图与快照不一致')
                time.sleep(.1)
            planner = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
            if not planner.wait_for_server(timeout_sec=2):
                raise RuntimeError('Nav2 规划器不可用')
            req = ComputePathToPose.Goal()
            req.use_start, req.start = True, start
            req.goal, req.planner_id = pose(*job['goal']), 'GridBased'
            goal = wait(planner.send_goal_async(req))
            if not goal.accepted:
                return []
            result = wait(goal.get_result_async())
            if result.status != 4:
                return []
            return [[p.pose.position.x, p.pose.position.y] for p in result.result.path.poses]
        finally:
            if server.poll() is None:
                server.send_signal(signal.SIGINT)
                try:
                    server.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    server.kill()
                    server.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    import fcntl
    with open(__file__, 'rb') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        print(json.dumps({'path': compute(json.load(sys.stdin))}, allow_nan=False))
