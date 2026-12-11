"""差速小车运动学仿真，话题、坐标系和雷达参数都取自 sim_vehicle.json。"""

import math
import random
import threading
import time

import rclpy
from rclpy.logging import get_logger
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from tf2_msgs.msg import TFMessage

from .vehicle_params import default_config_path, load_vehicle_params, value

TAU = 2.0 * math.pi


class KinematicsNode(Node):
    def __init__(self):
        super().__init__('follow_sim')

        self.declare_parameter('vehicle_config', '')
        params = load_vehicle_params(self.get_parameter('vehicle_config').value
                                     or default_config_path())
        contract = params['contract']
        self.frames = {name: contract[name] for name in
                       ('odom_frame_id', 'base_frame_id', 'scan_frame_id')}
        self.static_transforms = params['static_transforms']
        self.beams = int(value(params, 'sensors', 'scan_beams'))
        self.scan_angle_min = value(params, 'sensors', 'scan_angle_min_rad')
        self.scan_range_min = value(params, 'sensors', 'scan_range_min_m')
        self.scan_range_max = value(params, 'sensors', 'scan_range_max_m')

        self.declare_parameter('cmd_vel_topic', contract['cmd_vel_topic'])
        self.declare_parameter('odometry_topic', contract['odometry_topic'])
        self.declare_parameter('scan_topic', contract['scan_topic'])
        self.declare_parameter('battery_voltage_topic', contract['battery_voltage_topic'])
        # 必须在自己创建发布器之前检查，否则会把仿真自己误判为真车。
        if self.count_publishers(self.get_parameter('battery_voltage_topic').value) > 0:
            raise RuntimeError('检测到真底盘在发 %s，仿真拒绝启动（避免与真实数据抢话题）'
                               % self.get_parameter('battery_voltage_topic').value)
        self.declare_parameter('person_x', 2.5)
        self.declare_parameter('person_y', 0.0)
        self.declare_parameter('person_radius', 0.35)
        self.declare_parameter('cmd_timeout_s', 0.5)
        self.declare_parameter('noise_m', 0.01)
        self._person = [self.get_parameter('person_x').value,
                        self.get_parameter('person_y').value,
                        self.get_parameter('person_radius').value]
        self.add_on_set_parameters_callback(self._on_param)

        # 真车契约：只订 cmd_vel，只发 odom / scan / PowerVoltage
        self.create_subscription(Twist, self.get_parameter('cmd_vel_topic').value, self._on_cmd, 10)
        self.pub_odom = self.create_publisher(Odometry, self.get_parameter('odometry_topic').value, 10)
        self.pub_scan = self.create_publisher(LaserScan, self.get_parameter('scan_topic').value, 10)
        self.pub_volt = self.create_publisher(Float32, self.get_parameter('battery_voltage_topic').value, 10)
        self.pub_tf = self.create_publisher(TFMessage, '/tf', 10)
        self.pub_tf_static = self.create_publisher(TFMessage, '/tf_static', 10)

        self._lock = threading.Lock()
        self._v = 0.0
        self._w = 0.0
        self._cmd_at = 0.0
        self._x = self._y = self._yaw = 0.0
        self._volt = value(params, 'sensors', 'battery_voltage_v')

        self.create_timer(0.05, self._integrate)   # 20Hz 位姿
        self.create_timer(0.10, self._publish_scan)  # 10Hz 雷达，和真车同频
        self.create_timer(1.0, self._publish_voltage)
        self.create_timer(1.0, self._publish_static_tf)
        self._publish_static_tf()
        self.get_logger().info('FOLLOW_SIM_READY (虚拟车，不是真车；雷达 %d 束)' % self.beams)

    def _on_param(self, params):
        for p in params:
            if p.name in ('person_x', 'person_y', 'person_radius'):
                idx = {'person_x': 0, 'person_y': 1, 'person_radius': 2}[p.name]
                self._person[idx] = p.value
                self.get_logger().info('人挪到 %.2f, %.2f (r=%.2f)' % tuple(self._person))
        # 回调必须返回 SetParametersResult，返回 None 或参数列表会让 set 失败
        return SetParametersResult(successful=True)

    def _on_cmd(self, msg):
        with self._lock:
            # 限速交给真代码里的安全层做，仿真只负责"照命令动"，
            # 否则仿真会替安全层兜底，实车上的漏洞就被掩盖了 —— 这是仿真最容易骗人的地方。
            self._v = msg.linear.x
            self._w = msg.angular.z
            self._cmd_at = time.monotonic()

    def _integrate(self):
        with self._lock:
            if time.monotonic() - self._cmd_at > self.get_parameter('cmd_timeout_s').value:
                self._v = self._w = 0.0          # 命令过期就停：和真车看门狗同语义
            v, w = self._v, self._w
            dt = 0.05
            self._x += v * math.cos(self._yaw) * dt
            self._y += v * math.sin(self._yaw) * dt
            self._yaw = (self._yaw + w * dt + math.pi) % TAU - math.pi
            x, y, yaw = self._x, self._y, self._yaw

        m = Odometry()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frames['odom_frame_id']
        m.child_frame_id = self.frames['base_frame_id']
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.pose.orientation.w = math.cos(yaw / 2.0)
        m.twist.twist.linear.x, m.twist.twist.angular.z = v, w
        self.pub_odom.publish(m)

        t = TransformStamped()
        t.header.stamp = m.header.stamp
        t.header.frame_id = self.frames['odom_frame_id']
        t.child_frame_id = self.frames['base_frame_id']
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = m.pose.pose.orientation.z, m.pose.pose.orientation.w
        # TransformBroadcaster 底层就是往 /tf 发这一条 TFMessage；
        # 直接发消息可以少掉整个 tf2_ros Python 绑定（本镜像里它只有 C++ 头文件，没有 .py）。
        tf_msg = TFMessage()
        tf_msg.transforms = [t]
        self.pub_tf.publish(tf_msg)

    def _publish_static_tf(self):
        """原厂静态 TF 的仿真替身：来源和可信度写在 sim_vehicle.json 里。"""
        stamp = self.get_clock().now().to_msg()
        msg = TFMessage()
        for item in self.static_transforms:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = item['parent']
            t.child_frame_id = item['child']
            t.transform.translation.x = float(item['x_m'])
            t.transform.rotation.w = 1.0
            msg.transforms.append(t)
        self.pub_tf_static.publish(msg)

    def _publish_voltage(self):
        # 边跑边掉电，且负载越大掉越快 —— 为的是能测真车那段电压锁逻辑
        with self._lock:
            v = abs(self._v)
        self._volt = max(9.0, self._volt - 0.004 - 0.02 * v)
        msg = Float32()
        msg.data = self._volt
        self.pub_volt.publish(msg)

    def _publish_scan(self):
        with self._lock:
            x, y, yaw = self._x, self._y, self._yaw
        px, py, pr = self._person
        noise = self.get_parameter('noise_m').value
        dx, dy = px - x, py - y
        rng = random.Random()

        inc = TAU / self.beams
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = self.frames['scan_frame_id']
        scan.angle_min = self.scan_angle_min
        scan.angle_max = self.scan_angle_min + (self.beams - 1) * inc
        scan.angle_increment = inc
        scan.scan_time = 0.1
        scan.range_min = self.scan_range_min
        scan.range_max = self.scan_range_max
        ranges = []
        for i in range(self.beams):
            phi = yaw + scan.angle_min + i * inc
            ux, uy = math.cos(phi), math.sin(phi)
            along = dx * ux + dy * uy
            if along <= 0.0 or along > scan.range_max:
                ranges.append(float('inf'))      # 背后/超距：给 inf，让真代码自己过滤
                continue
            perp = math.hypot(dx - along * ux, dy - along * uy)
            if perp >= pr:
                ranges.append(float('inf'))      # 没打中人：真空，不是"很远的一个数"
                continue
            hit = along - math.sqrt(pr * pr - perp * perp)
            ranges.append(max(scan.range_min, hit + rng.gauss(0.0, noise)))
        scan.ranges = ranges
        scan.intensities = []
        self.pub_scan.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = KinematicsNode()
    except (RuntimeError, ValueError, OSError) as exc:
        get_logger('follow_sim').error(str(exc))
        rclpy.try_shutdown()
        return 2
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
