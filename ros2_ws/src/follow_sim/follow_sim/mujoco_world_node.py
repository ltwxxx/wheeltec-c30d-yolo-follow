"""MuJoCo 世界节点：把 sim/car.xml 变成一个会说 ROS 话题的机器人。

话题、坐标系、雷达束数和量程都取自 follow_sim 的 sim_vehicle.json，
几何参数也按同一份配置写进 MJCF，所以仿真和真车共用一份契约。

Run（容器内、仓库根目录）:
  export MUJOCO_GL=osmesa
  ros2 run follow_sim mujoco_world

和真车不同的是这里的每个数都是物理世界算出来的：
  /scan  射线真的打在 MuJoCo 场景上（树干、石头、灌木、人都挡得住）；
  /camera/color/image_raw  车头摄像头真的渲染出来的画面；
  /odom  位姿来自物理世界，twist 是车体实测速度，不是最新一条 /cmd_vel；
  /PowerVoltage  配置里的常量电压，不代表真实电池的负载特性。

挪人：ros2 param set /mujoco_world person_x 3.0 或往 /sim/person 发一个 Point。
"""

import math
import signal
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult

from geometry_msgs.msg import Point, TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import Float32
from tf2_msgs.msg import TFMessage

from .vehicle_params import apply_vehicle_xml, default_config_path, load_vehicle_params, value

try:
    import mujoco
except ImportError as exc:      # 真车没装 MuJoCo，这个开发用节点不该拖垮别的包
    raise SystemExit('mujoco_world 需要 MuJoCo：pip3 install mujoco（%s）' % exc)

MOTORS = ('motor_fl', 'motor_fr', 'motor_rl', 'motor_rr')


def clamp_person(data, per_q, per_v, height):
    """人只能贴地站着：贴地、站直、不留速度（和仿真课里的钳制一样）。"""
    data.qpos[per_q + 2] = height
    data.qpos[per_q + 3:per_q + 7] = (1.0, 0.0, 0.0, 0.0)
    data.qvel[per_v:per_v + 6] = 0.0


def clamp_car(data, car_q, car_v, height):
    """把车压回平面：保留位置和朝向，扶正、贴地。"""
    w, x, y, z = data.qpos[car_q + 3:car_q + 7]
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    data.qpos[car_q + 2] = height
    data.qpos[car_q + 3] = math.cos(yaw / 2)
    data.qpos[car_q + 4:car_q + 6] = (0.0, 0.0)
    data.qpos[car_q + 6] = math.sin(yaw / 2)
    data.qvel[car_v + 2] = 0.0
    data.qvel[car_v + 3:car_v + 5] = 0.0


class MujocoWorld(Node):

    def __init__(self):
        super().__init__('mujoco_world')

        self.declare_parameter('vehicle_config', '')
        config_path = self.get_parameter('vehicle_config').value
        params = load_vehicle_params(config_path or default_config_path())
        contract = params['contract']
        self.frames = {name: contract[name] for name in
                       ('odom_frame_id', 'base_frame_id', 'scan_frame_id', 'image_frame_id')}
        self.static_transforms = params['static_transforms']
        self.voltage = value(params, 'sensors', 'battery_voltage_v')
        self.beams = int(value(params, 'sensors', 'scan_beams'))
        self.scan_angle_min = value(params, 'sensors', 'scan_angle_min_rad')
        self.scan_range_min = value(params, 'sensors', 'scan_range_min_m')
        self.scan_range_max = value(params, 'sensors', 'scan_range_max_m')
        self.wheel_radius = value(params, 'chassis', 'wheel_radius_m')
        self.half_track = value(params, 'chassis', 'half_track_m')

        self.declare_parameter('world_file', 'sim/car.xml')
        self.declare_parameter('cmd_vel_topic', contract['cmd_vel_topic'])
        self.declare_parameter('odometry_topic', contract['odometry_topic'])
        self.declare_parameter('scan_topic', contract['scan_topic'])
        self.declare_parameter('battery_voltage_topic', contract['battery_voltage_topic'])
        self.declare_parameter('image_topic', contract['image_topic'])
        self.declare_parameter('camera_info_topic', contract['camera_info_topic'])
        self.declare_parameter('person_topic', '/sim/person')
        self.declare_parameter('person_x', 2.0)
        self.declare_parameter('person_y', 0.0)
        self.declare_parameter('rate_hz', 30.0)
        self.declare_parameter('scan_every', 3)      # 每 3 帧一次 → 10 Hz，和真车同频
        self.declare_parameter('image_hz', 10.0)     # 渲染单独一条线程，不拖物理
        self.declare_parameter('cmd_timeout_s', 0.5)
        self.declare_parameter('planar_constraint', False)   # 教学用：强行把车压回平面
        self.declare_parameter('camera_width', 320)
        self.declare_parameter('camera_height', 240)

        # 必须在自己创建发布器之前检查，否则会把仿真自己误判为真车。
        if self.count_publishers(self.get_parameter('battery_voltage_topic').value) > 0:
            raise RuntimeError('检测到真底盘在发 %s，仿真拒绝启动（避免与真实数据抢话题）'
                               % self.get_parameter('battery_voltage_topic').value)

        world_file = self.get_parameter('world_file').value
        with open(world_file, encoding='utf-8') as stream:
            xml = apply_vehicle_xml(stream.read(), params)
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)

        self.cmd_timeout = self.get_parameter('cmd_timeout_s').value
        self.scan_every = int(self.get_parameter('scan_every').value)
        self.planar = bool(self.get_parameter('planar_constraint').value)
        self.image_period = 1.0 / self.get_parameter('image_hz').value
        rate = self.get_parameter('rate_hz').value
        self.substeps = max(1, round((1.0 / rate) / self.model.opt.timestep))

        self.lidar_site = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, 'lidar')
        self.chassis = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'chassis')
        self.person = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, 'person')
        self.eye = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, 'eye')
        if min(self.lidar_site, self.chassis, self.person, self.eye) < 0:
            raise RuntimeError('世界文件缺 lidar site / chassis / person / eye 相机')
        motors = [mujoco.mj_id2name(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
                  for i in range(self.model.nu)]
        if motors != list(MOTORS):
            raise RuntimeError('马达顺序应为 %s，实际是 %s' % (MOTORS, motors))
        self._car_bodies = {self.chassis} | {
            b for b in range(self.model.nbody)
            if self.model.body(b).name.startswith('wheel')}
        self._hits = 0
        self._hit_logged = 0.0

        car_joint = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, 'root')
        self.car_q = self.model.jnt_qposadr[car_joint]
        self.car_v = self.model.jnt_dofadr[car_joint]
        per_joint = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, 'person_root')
        self.per_q = self.model.jnt_qposadr[per_joint]
        self.per_v = self.model.jnt_dofadr[per_joint]
        self.car_height = float(self.model.body_pos[self.chassis][2])
        self.person_height = float(self.model.body_pos[self.person][2])

        self._place_person(float(self.get_parameter('person_x').value),
                           float(self.get_parameter('person_y').value))
        mujoco.mj_forward(self.model, self.data)

        # 渲染吃的是 data 的快照：软件渲染（容器里没有 GPU）一帧要上百毫秒，
        # 放进物理循环里会把它拖成半速，所以单开一条线程慢慢画。
        self._snapshot = mujoco.MjData(self.model)
        self._view = mujoco.MjData(self.model)
        mujoco.mj_copyData(self._snapshot, self.model, self.data)

        self._lock = threading.Lock()
        self._v = 0.0
        self._w = 0.0
        self._cmd_at = 0.0
        self._tick_count = 0
        self._shutdown = threading.Event()

        self.pub_odom = self.create_publisher(Odometry, self.get_parameter('odometry_topic').value, 10)
        self.pub_scan = self.create_publisher(LaserScan, self.get_parameter('scan_topic').value, 10)
        self.pub_volt = self.create_publisher(Float32, self.get_parameter('battery_voltage_topic').value, 10)
        self.pub_image = self.create_publisher(Image, self.get_parameter('image_topic').value, 10)
        self.pub_info = self.create_publisher(CameraInfo, self.get_parameter('camera_info_topic').value, 10)
        self.pub_tf = self.create_publisher(TFMessage, '/tf', 10)
        self.pub_tf_static = self.create_publisher(TFMessage, '/tf_static', 10)
        self.create_subscription(Twist, self.get_parameter('cmd_vel_topic').value, self._on_cmd, 10)
        self.create_subscription(Point, self.get_parameter('person_topic').value, self._on_person, 10)
        self.add_on_set_parameters_callback(self._on_param)

        self.create_timer(1.0 / rate, self._tick)
        self.create_timer(1.0, self._publish_voltage)
        self.create_timer(1.0, self._publish_static_tf)
        self._publish_static_tf()
        self._render_thread = threading.Thread(target=self._render_loop, daemon=True)
        self._render_thread.start()
        self.get_logger().info(
            'MUJOCO_WORLD_READY world=%s 雷达 %d 束 %.2f~%.1f m / 摄像头 %dx%d / %s'
            % (world_file, self.beams, self.scan_range_min, self.scan_range_max,
               self.get_parameter('camera_width').value,
               self.get_parameter('camera_height').value,
               params['fidelity']))

    def _place_person(self, x, y):
        self.data.qpos[self.per_q:self.per_q + 3] = (x, y, self.person_height)
        self.data.qpos[self.per_q + 3:self.per_q + 7] = (1.0, 0.0, 0.0, 0.0)
        self.data.qvel[self.per_v:self.per_v + 6] = 0.0

    def _on_person(self, msg):
        with self._lock:
            self._place_person(msg.x, msg.y)
        self.get_logger().info('人挪到 %.2f, %.2f' % (msg.x, msg.y))

    def _on_param(self, params):
        for p in params:
            if p.name in ('person_x', 'person_y'):
                with self._lock:
                    x = p.value if p.name == 'person_x' else self.data.qpos[self.per_q]
                    y = p.value if p.name == 'person_y' else self.data.qpos[self.per_q + 1]
                    self._place_person(float(x), float(y))
                self.get_logger().info('人挪到 %.2f, %.2f' % (x, y))
        return SetParametersResult(successful=True)

    def _on_cmd(self, msg):
        with self._lock:
            self._v = msg.linear.x
            self._w = msg.angular.z
            self._cmd_at = time.monotonic()

    def _tick(self):
        now = time.monotonic()
        with self._lock:
            if now - self._cmd_at > self.cmd_timeout:
                self._v = self._w = 0.0     # 命令过期就停：和真车看门狗同语义
            v, w = self._v, self._w

            # 车体速度 → 四个轮子的目标转速：vl = (v - w·半轮距)/轮半径
            vl = (v - w * self.half_track) / self.wheel_radius
            vr = (v + w * self.half_track) / self.wheel_radius
            self.data.ctrl[:] = np.clip([vl, vr, vl, vr],
                                        self.model.actuator_ctrlrange[:, 0],
                                        self.model.actuator_ctrlrange[:, 1])

            for _ in range(self.substeps):
                mujoco.mj_step(self.model, self.data)
                self._count_hits()
            clamp_person(self.data, self.per_q, self.per_v, self.person_height)
            if self.planar:
                clamp_car(self.data, self.car_q, self.car_v, self.car_height)
            mujoco.mj_forward(self.model, self.data)
            # 给渲染线程留一份快照，物理接着往前走，不等它画完
            mujoco.mj_copyData(self._snapshot, self.model, self.data)

        self._publish_odom()
        self._tick_count += 1
        if self._tick_count % self.scan_every == 0:
            self._publish_scan()
        if self._hits and now - self._hit_logged > 1.0:
            self.get_logger().warn('碰撞接触步数 %d（车身/轮子碰到别的实体）' % self._hits)
            self._hit_logged = now

    def _count_hits(self):
        """数一数车身和轮子有没有碰到别的东西：绕障没撞上才有底气说“通过”。"""
        for i in range(self.data.ncon):
            c = self.data.contact[i]
            b1 = int(self.model.geom_bodyid[c.geom1])
            b2 = int(self.model.geom_bodyid[c.geom2])
            in1, in2 = b1 in self._car_bodies, b2 in self._car_bodies
            if in1 == in2:
                continue                 # 都不是车（比如人和地面），或者都是车
            other = b2 if in1 else b1
            if other != 0:               # 0 号是世界（地面），压地面不算撞
                self._hits += 1
                return

    def _pose(self):
        q = self.data.qpos[self.car_q:self.car_q + 7]
        yaw = math.atan2(2 * (q[3] * q[6] + q[4] * q[5]), 1 - 2 * (q[5] ** 2 + q[6] ** 2))
        return float(q[0]), float(q[1]), yaw

    def _publish_odom(self):
        x, y, yaw = self._pose()
        # 实测速度：车体在自身坐标系下的角速度/线速度（先转后移），
        # 不是最新一条 /cmd_vel —— 仿真的价值就在于它会滞后、会打滑。
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(self.model, self.data, mujoco.mjtObj.mjOBJ_BODY,
                                 self.chassis, velocity, 1)
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.frames['odom_frame_id']
        odom.child_frame_id = self.frames['base_frame_id']
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = math.sin(yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(yaw / 2.0)
        odom.twist.twist.linear.x = float(velocity[3])
        odom.twist.twist.angular.z = float(velocity[2])
        self.pub_odom.publish(odom)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.frames['odom_frame_id']
        t.child_frame_id = self.frames['base_frame_id']
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.rotation.z = odom.pose.pose.orientation.z
        t.transform.rotation.w = odom.pose.pose.orientation.w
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
        msg = Float32()
        msg.data = self.voltage
        self.pub_volt.publish(msg)

    def _publish_scan(self):
        pos = self.data.site_xpos[self.lidar_site]
        z_axis = self.data.site_xmat[self.lidar_site].reshape(3, 3)[:, 2]
        heading = math.atan2(z_axis[1], z_axis[0])
        inc = 2.0 * math.pi / self.beams
        ranges = []
        for i in range(self.beams):
            a = heading + self.scan_angle_min + i * inc
            vec = np.array([math.cos(a), math.sin(a), 0.0])
            d = mujoco.mj_ray(self.model, self.data, pos, vec, None, True,
                              self.chassis, None, None)
            ranges.append(d if self.scan_range_min <= d <= self.scan_range_max
                          else float('inf'))

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = self.frames['scan_frame_id']
        scan.angle_min = self.scan_angle_min
        scan.angle_max = self.scan_angle_min + (self.beams - 1) * inc
        scan.angle_increment = inc
        scan.scan_time = self.scan_every / self.get_parameter('rate_hz').value
        scan.range_min = self.scan_range_min
        scan.range_max = self.scan_range_max
        scan.ranges = ranges
        scan.intensities = []
        self.pub_scan.publish(scan)

    def _camera_info(self, stamp, width, height):
        fy = (height / 2.0) / math.tan(math.radians(self.model.cam_fovy[self.eye]) / 2.0)
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = self.frames['image_frame_id']
        info.width = width
        info.height = height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        info.k = [fy, 0.0, width / 2.0, 0.0, fy, height / 2.0, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fy, 0.0, width / 2.0, 0.0, 0.0, fy, height / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def _render_loop(self):
        """单独的渲染线程：拿到快照就画，画多快算多快，绝不让物理等它。"""
        width = self.get_parameter('camera_width').value
        height = self.get_parameter('camera_height').value
        renderer = mujoco.Renderer(self.model, height, width)
        # 激光束是窗口里的调试辅助线，真摄像头拍不到：渲染相机画面时关掉
        cam_opt = mujoco.MjvOption()
        cam_opt.flags[int(mujoco.mjtVisFlag.mjVIS_RANGEFINDER)] = 0
        try:
            while not self._shutdown.is_set():
                started = time.monotonic()
                with self._lock:
                    mujoco.mj_copyData(self._view, self.model, self._snapshot)
                renderer.update_scene(self._view, camera='eye', scene_option=cam_opt)
                img = renderer.render()        # (H, W, 3) uint8，rgb8

                stamp = self.get_clock().now().to_msg()
                msg = Image()
                msg.header.stamp = stamp
                msg.header.frame_id = self.frames['image_frame_id']
                msg.height = height
                msg.width = width
                msg.encoding = 'rgb8'
                msg.is_bigendian = 0
                msg.step = width * 3
                msg.data = img.tobytes()
                try:
                    self.pub_image.publish(msg)
                    self.pub_info.publish(self._camera_info(stamp, width, height))
                except Exception:
                    break                      # 上下文已关，收工
                self._shutdown.wait(max(0.0, self.image_period - (time.monotonic() - started)))
        finally:
            renderer.close()

    def stop(self):
        self._shutdown.set()
        self._render_thread.join(timeout=3.0)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = MujocoWorld()
    except (RuntimeError, ValueError, OSError) as exc:
        get_logger('mujoco_world').error(str(exc))
        rclpy.try_shutdown()
        return 2
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # launch 会把同一个 SIGINT 再转发一次，退出过程中再被打断会带着渲染线程崩掉
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
