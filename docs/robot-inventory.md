# WHEELTEC C30D 小车只读盘点报告

> 采集时间：2026-12-25 16:44–17:30 CST（原始盘点）；2026-12-25 19:36–19:46 与 2026-12-28 13:49 复核。
> 采集方式：通过既有 SSH 登录 `wheeltec`（非 root），全部命令为只读查询；未改旧代码、未启停旧服务、未发送任何运动指令、未配对蓝牙设备。
> 原始证据见 `inventory/`；本文只列对二次开发有用的结论。

## 1. 硬件与主机

| 项目 | 值 |
|---|---|
| 主控 | Raspberry Pi 5 Model B Rev 1.1（BCM2712，`raspberrypi,5-model-b`） |
| CPU / 内存 | 4 核 ARM Cortex-A76 @1.5–2.4 GHz / 4 GB RAM（采样时可用约 2.4 GB，swap 4 GB） |
| 系统 | Debian GNU/Linux 12 (bookworm)，内核 6.6.31+rpt-rpi-2712，aarch64 |
| 根分区 | `/dev/mmcblk0p2` 57 GB，已用约 44 GB（82%），剩余约 10 GB（采样时） |
| 负载 | 采样时 load average 约 6–8；旧视觉跟随台常驻约占 1.3 核 |
| 网络 | `wlan0` 连接 `PDCN-5G`（2.4/5 GHz 由路由决定），2026-12-25 为 `192.168.1.4/24`，**2026-12-28 重启后为 `192.168.1.246/24`**；`eth0` 未连接；`docker0` DOWN |
| 无线网卡 | Broadcom `brcmfmac` Wi-Fi（MAC `88:a2:9e:5b:ee:f1`）；MAC `88:a2:9e:5b:ee:f0`（eth0） |
| 蓝牙 | 板载 Broadcom BCM4345C0/BCM43455（UART HCI，`hci0`），HCI 5.0，地址 `88:A2:9E:5B:EE:F3`，BlueZ 5.66，`bluetooth.service` enabled/active；Roles: central+peripheral；Powered yes |
| USB | Orbbec Astra S 深度相机（`2bc5:0402`）、ListenGo Circular 6-Microphone 阵列（`2208:0001`，cdc_acm）、3 路 QinHeng CH343 USB 串口（`1a86:55d4`，3 个：controller / lidar / mic） |
| 串口节点 | `/dev/ttyACM0`（麦克风，`/dev/wheeltec_mic_virtual`）；`/dev/wheeltec_controller -> ttyCH343USB0`；`/dev/wheeltec_lidar -> ttyCH343USB1`；`/dev/wheeltec_mic -> ttyCH343USB1`（与 lidar 共用软链名，注意此历史遗留）；`/dev/ttyAMA10`/`serial0` 为 Pi 串口控制台 |
| 视频节点 | `/dev/video19..37` 为 Pi 内置 rpivid/pispbe（非 USB 相机）；真实 Astra 相机由 ROS 节点通过 libusb 直接读取（UVC 节点 `/dev/video0` 在采样时不存在） |
| I2C/SPI/GPIO | `/dev/i2c-11`、`/dev/i2c-12`、`/dev/spidev10.0`、`/dev/gpiochip0..4`、`/dev/gpiomem0..4` |
| 权限 | 用户 `wheeltec` 属于 `dialout, video, audio, plugdev, docker, i2c, spi, gpio` 等组；`sudo -n` 非无密码 |

## 2. ROS 2 与容器

| 项目 | 值 |
|---|---|
| ROS 发行版 | ROS 2 **Humble**，运行在 Docker 容器 `codex-camera-live` 内（镜像 `ros2:wheeltec_V1.1`，Ubuntu 22.04，Python 3.10，rclpy/colcon/cmake/gcc 齐全） |
| 容器启动 | Entrypoint `/ros_entrypoint.sh`，Cmd `sleep infinity`；容器创建后手动 `docker exec` 运行各 launch；`--network host`、`Privileged=true`、RestartPolicy=no |
| 挂载 | `/home/wheeltec/wheeltec_ros2`、`/home/wheeltec/ros2_shared_dir`、`/dev`、`/tmp/.X11-unix`、`/home/wheeltec/.Xauthority`；**不挂载整个 `/home/wheeltec`**（本次踩过的坑） |
| 工作空间 | `/home/wheeltec/wheeltec_ros2`（源 `src/` 约 43 个顶层包）；安装空间 `/home/wheeltec/wheeltec_ros2/install`，约 10 GB 磁盘占用中的主要部分；`ros2 pkg list` 约 439 个包 |
| 环境 | 无全局 `ROS_DOMAIN_ID`/`RMW_IMPLEMENTATION` 覆盖，默认 domain 0、Fast DDS；需 `source /opt/ros/humble/setup.bash` + `source install/setup.bash` |
| 源码目录（主要） | `turn_on_wheeltec_robot`、`wheeltec_robot_urdf`、`wheeltec_lidar_ros2`、`ros2_astra_camera-master`、`wheeltec_robot_slam`、`wheeltec_robot_nav2`、`navigation2-humble`、`wheeltec_robot_rtab`、`simple_follower_ros2`、`wheeltec_path_follow`、`wheeltec_robot_kcf`、`wheeltec_ultrasonic`、`wheeltec_multi` 等 |

## 3. 控制器与运动学

| 项目 | 值 |
|---|---|
| 底盘节点 | `/wheeltec_robot`（`turn_on_wheeltec_robot/wheeltec_robot_node`，参数 `car_mode: mini_mec`，`usart_port_name: /dev/wheeltec_controller`，`serial_baud_rate: 115200`） |
| 运动接口 | 订阅 `/cmd_vel`（`geometry_msgs/Twist`）：`linear.x`（前）、`linear.y`（横移，全向底盘）、`angular.z`（偏航）；发布 `/odom`、`/imu/data_raw`、`/PowerVoltage`、6 路 `/ultrasonic_data_A..F` 等 |
| 底盘里程计 | `/odom` 约 14–20 Hz，frame `odom_combined`，child `base_footprint`；**`pose.position.z` 实际写入的是累计偏航角 `Robot_Pos.Z`**（源码 `Publish_Odom`），不是高度 |
| EKF | `/ekf_filter_node` 订阅 `/odom`+IMU，发布 `/odom_combined` 约 10 Hz；采样时与 `/odom` 已明显发散（x 65.48 vs -8.06 m），**不能当定位真值**，二次开发只用相对量/瞬时速度 |
| 机械参数 | URDF `mini_mec_robot`：4 轮全向；轮心 x≈[-0.093,+0.079] m，y≈±0.0988 m；底盘网格包络约 0.266×0.184×0.103 m；含轮总宽约 0.262 m、长约 0.266 m；旋转安全半径取约 **0.30 m**（含裕量） |
| 雷达安装 | TF `base_footprint→laser`：x≈0.0316 m、y≈0.0001 m、z≈0.095 m、**yaw=0**（实际运行以 TF 为准；URDF 中 laser joint 曾写 π 但运行时静态 TF 为 0）。因此 `/scan` 的 0° = 车头方向 |
| 相机安装 | TF `base_footprint→camera_link`：x≈0.107 m、y≈0.0003 m、z≈0.076 m，yaw=0；相机彩色光学 frame `camera_color_optical_frame` |

## 4. ROS 话题与频率（2026-12-28 复核运行态）

| 话题 | 类型 | 观察值 |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | 唯一发布者 `codex_follow_actuator`，唯一订阅者 `wheeltec_robot`；采样时输出全 0（旧台空闲） |
| `/scan` | `sensor_msgs/LaserScan` | 540 线、±π rad、inc≈0.011636 rad、range 0.15–50 m；约 **8–10 Hz**（重启后 9.9–10 Hz）；约 530 个有限值；frame `laser`；采样最近 0.36–0.64 m（房间环境）；前向 ±20° 最近 0.6–1.0 m |
| `/odom` | `nav_msgs/Odometry` | 14–20 Hz，frame `odom_combined→base_footprint`，速度正常；重启后原点归零，之前运行期位置会漂移 |
| `/odom_combined` | `nav_msgs/Odometry` | 约 10 Hz；与 `/odom` 已发散，弃用为定位 |
| `/imu/data_raw` | `sensor_msgs/Imu` | 有数据；角度/加速度直接可得 |
| `/PowerVoltage` | `std_msgs/Float32` | 约 1.2–1.7 Hz；2026-12-25 22:xx 前 11.1 V，夜间降到 9.15 V 后执行器低电锁存；**2026-12-28 重启后 12.15–12.17 V、percent 80、latched=false** |
| `/camera/color/camera_info`、`/camera/depth/camera_info` | `CameraInfo` | 均 640×480、plumb_bob、约 29 Hz；frame `camera_color_optical_frame`（深度 camera_info 的 frame 名同样） |
| `/camera/color/image_raw`、`/camera/depth/image_raw` | `Image` | 存在，30 fps 相机节点 |
| `/ultrasonic_data_A..F` | `Range` | 话题存在但多次采样 8 s 内 **0 消息**，未纳入任何安全链 |
| `/map` | `OccupancyGrid` | 844×825，res 0.05 m，origin (-6.865,-36.775)；SLAM 任务运行时存在，本只读页仅显示元数据不消费 |
| `/tf`、`/tf_static` | `TFMessage` | 有 base_footprint→laser/camera/gyro/radar 静态变换；TF 查询确认 laser 在 ±20° 前向特征与点云方向一致 |

## 5. 现有执行器与旧控制台（关键安全边界）

### 5.1 旧执行器 `codex_follow_actuator`（容器 `/tmp/follow_actuator.py` -> 宿主 `/usr/local/share/wheeltec-follow/follow_bridges/follow_actuator.py`）

- 只监听 **`127.0.0.1:18768`**，无 TLS；接口：`GET /health`、`POST /arm`、`POST /command`、`POST /stop`。
- `GET /health` 返回 `ok/active/command_age_s/battery_voltage/available_forward_mps/battery{voltage,percent,latched,recoverable,limit_mps}/odometry/sent/...`。
- 运动输出**唯一发布者** `/cmd_vel`，每 50 ms tick，**命令有效期 0.28 s**；过期后 1.5 s 内持续发零，之后 `active=false`。
- `POST /arm` 返回 `arm_id`（短租约），`POST /command` 必须带 `arm_id` 与 `plan_at` 等字段且周期≤0.28 s；`POST /stop` 立即零。
- 速度限制：`normal` 模式 `MAX_FORWARD_MPS=0.25`，但制动未验证时 `available_forward_mps=0.07`；`MAX_TURN_RAD_S=0.25`；`teleop` 模式另有 1.0 rad/s 转向/1.8 rad/s 自旋上限（本次只读观察版**不调用 arm/command/stop**）。
- 电池保护：`battery_slow_v=10.8`、`battery_stop_v=10.5`，启动后锁存直到满足恢复条件，恢复后仍需重新 `/arm`。
- 当前 health（2026-12-28 13:50）：`ok=true, active=false, available_forward_mps=0.07, max_forward_mps=0.25, battery=12.17 V/latched=false`；`stop_reason="人工停止或控制器暂停"`。

### 5.2 旧视觉跟随台 `wheeltec-follow-edge` 与 `wheeltec-lan`

- `wheeltec-follow-edge.service`（user unit）运行 `~/.local/share/wheeltec-follow-edge/camera_viewer.py`：Flask，监听 127.0.0.1:18769，页面/API 包括 `/healthz`（`idle=true`、`session_id=null` 等）、`/teleop/*`、`/follow`、`/room/*`、`/lab/*` 等，需页面心跳；是 8769 网关的上游。
- `wheeltec-lan.service`（user unit）运行 `~/.wheeltec-lan/gateway.py`：Tornado HTTPS 监听 `192.168.1.4:8769`（2026-12-28 重启后绑定 `192.168.1.246:8769`），`/` 页面带访问码登录，转发到 18769/28770/28771 等；不要动它的文件/端口。
- 2026-12-28 复核：旧控制台 `/healthz` 返回 `idle=true, session_id=null`，旧执行器 `active=false`，**旧系统空闲**。

### 5.3 自动拉起

- `wheeltec-follow-boot.service`（system unit，enable）每 ~8 s 循环：确保容器运行；把宿主 `/usr/local/share/wheeltec-follow/*` 复制（若容器 `/tmp` 缺失）到 `codex-camera-live:/tmp`；随后依次拉起：
  - `ros2 launch turn_on_wheeltec_robot turn_on_wheeltec_robot.launch.py`
  - `ros2 launch turn_on_wheeltec_robot wheeltec_lidar.launch.py`
  - `ASTRA_CAMERA=... ros2 launch astra_camera astra.launch.xml ...`（640×480@30）
  - `python3 -u /tmp/follow_sensors.py`、`/tmp/follow_actuator.py`、`/tmp/room_navigation.py`
  - `boot_health.py`
- 2026-12-28 重启后这些旧进程均自动恢复；新只读单元没有 enable，不会随重启拉起。

## 6. 蓝牙能力与限制

- `hci0` UART Broadcom，HCI 5.0；BlueZ 5.66；`bluetoothctl show`：Powered yes, Discoverable no, Pairable yes, Roles central+peripheral；采样时无已配对/已连接设备。
- 宿主机 Python 3.11 可用 `python3-dbus` 1.3.2 和 PyGObject `gi` 3.42.2；**没有 `bleak`、`bluepy`、`python-bluetooth`**。
- 已验证可用的被动扫描方式：
  - `bluetoothctl --timeout 6 scan le`：10 s 内发现 14 个带名称/地址的广播设备；
  - BlueZ D-Bus `StartDiscovery` + 每 0.4 s `GetManagedObjects()`：6 s 观察到 29 个带 RSSI 设备；`StopDiscovery` 后 `Discovering: no`。
  - 关键结论：**可用 D-Bus 轮询方式拿到每个 Device1 的 RSSI 序列**；不需要安装任何包。
- 最初尝试 8 s 持续监听 `PropertiesChanged` 只收到 1 个设备 515 次更新（多数广播未被信号捕获），最终用轮询更完整。
- 扫描期间会占用 hci0（可能影响同时进行的蓝牙音频/A2DP；采样时 PipeWire 无活动），因此采用 6 s 扫描 / 6 s 休眠的占空比；**不配对、不连接**任何设备。
- 单天线 RSSI 只能粗距，不能瞬时测向；需要方位时只能慢速原地旋转并记录 RSSI 峰值（设计约束，见 `docs/design.md`）。

## 7. 已知坑与限制（开发时必须记得）

1. **容器不挂载 `/home/wheeltec`**：只挂载 `wheeltec_ros2` 与 `ros2_shared_dir`，所以容器内要跑的新脚本必须放在这两个已挂载目录（本次 `btf_observe/` 放在 `ros2_shared_dir`）。
2. **rclpy Humble `TopicEndpointInfo` 没有 `.namespace`**（只有 `.node_name`/`.node_namespace`）：本次图查询已改为 `item.node_name`，已在 12-28 验证 `cmd_vel.unique=true`。
3. `/odom` 的 `z` 字段是偏航角；`/odom_combined` 已发散；不要用任一绝对坐标做导航。
4. `/scan` 的 0° 与 TF 一致朝前（实际 TF yaw=0）；但 `base_footprint→laser` 有 0.0316 m 前移，不要直接拿 `base_link` 原点到障碍距离。
5. 超声话题无数据，**不能纳入安全链**。
6. 旧跟随台在旧代码中对 `/arm`/`/command` 的占用不是持续互斥的；安全接入必须以 `GET /health`（active=false+command_age_s）和旧台 `/healthz`（idle=true/session_id=null）**同时**为准，并在接管后每次发送前重新确认。
7. 电池曾在 2026-12-25 19:4x 从 11.1 V 降到 9.15 V 并触发执行器低电锁存；电量不足时执行器 `available_forward_mps=0`。**任何运动测试前先确认电压 ≥10.8 V 且 `battery.latched=false`**。
8. 旧 8769 网关绑定 `0.0.0.0:8769`（实际 IP），新观察 UI 只绑定 `127.0.0.1:8772`，通过 SSH 隧道访问更安全；不要把新 UI 直接暴露到 LAN。
9. 旧 8769/18769/18768 保持原样，任何重启/改配置前先确认旧控制台 idle 和 `active=false`。
