# ROS 2 包化运行

当前版本把传感器读取、`cmd_vel` 执行、指令看门狗和电压保护放进 `follow_bridges` ROS 2 包。Flask 页面、人物检测/跟踪/Re-ID、会话和运动规划仍保留现有 HTTP 接口，避免一次改变全部控制行为。

## 包结构

```text
ros2_ws/src/
├── follow_bridges/         传感器与执行器节点、安全逻辑、运行配置
├── follow_bringup/         组合 launch 与 ROS 参数
├── follow_sim/             差速运动学 SIL（sim_node）与 MuJoCo SIL（mujoco_world / mujoco_follow）
```

`src/follow_actuator.py`、`src/follow_sensors.py` 仅保留兼容入口。ROS 桥实现只维护在 `ros2_ws/src/follow_bridges/follow_bridges/`；发布器从活动包目录读取源码，并将文件映射到现有车端的 `follow_bridges/` 目录。

## 构建

在 Linux ROS 2 Humble 环境执行：

```console
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## 实车启动

在车辆 ROS 域内执行：

```console
ros2 launch follow_bringup follow_bringup.launch.py
```

默认启动只读传感器桥（`127.0.0.1:18767`）和带独立安全层的执行器桥（`127.0.0.1:18768`），话题和端口集中在 `follow_bringup/config/follow_bridge_params.yaml`。

```console
# 只启动传感器，不启动执行器
ros2 launch follow_bringup follow_bringup.launch.py start_actuator:=false

# 更换参数文件或命名空间
ros2 launch follow_bringup follow_bringup.launch.py \
  params_file:=/absolute/path/to/params.yaml namespace:=/robot1
```

继续按原流程启动 `camera_viewer.py`。人工停止、0.28 秒指令看门狗、停止后的零速度突发以及低电压锁存行为保持不变。

## SIL 启动

SIL 使用独立 ROS 域，默认 `ROS_DOMAIN_ID=42`，不能与真车域桥接：

```console
ops/run-ros2-sil.sh
```

脚本加载已构建 workspace，并启动一个 `follow_sim` 与一个 `actuator_bridge`，不启动相机或物理底盘驱动。默认设置 `ROS_LOCALHOST_ONLY=1`，仅允许本机 DDS 通信；确需跨主机 SIL 时可显式设置 `ROS_LOCALHOST_ONLY=0`，但仍不得桥接真车域。

另开终端，加载相同环境并设置相同域：

```console
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 node list
ros2 topic hz /odom
curl http://127.0.0.1:18768/health
```

等待 `/health` 返回 `ok: true` 后，可以 arm 并发送低速命令：

```console
curl -X POST http://127.0.0.1:18768/arm
curl -X POST http://127.0.0.1:18768/command \
  -H 'Content-Type: application/json' \
  -d '{"active":true,"forward_mps":0.05,"turn_rad_s":0.0}'
```

命令不刷新时，执行器在 0.28 秒后发布零速度；仿真自身也在 0.5 秒无新命令后停止积分。人工停止：

```console
curl -X POST http://127.0.0.1:18768/stop
```

## 参数与资源

- 话题名、HTTP 端口：ROS 参数，见 `follow_bringup/config/follow_bridge_params.yaml`。
- 跟随阈值、电池阈值和车辆几何：`follow_bridges/config/follow_settings.json`，安装到包的 `resources/config/`；仍通过 `WHEELTEC_FOLLOW_CONFIG` 覆盖，修改后需重启进程。
- 当前包化阶段不把跟随 JSON 全部暴露为可动态修改的 ROS 参数，避免绕过现有范围校验。
- 包资源可用 `WHEELTEC_FOLLOW_RESOURCE_ROOT` 覆盖；普通源码开发不需要设置。

## 验证边界

硬件无关测试覆盖执行器看门狗、同步停止、低电压锁存、陈旧数据拒绝、发布归档、独立运行资源，以及 TF 直接/反向/多跳变换。运动学仿真只验证接口和指定停车语义，不替代动力学、制动距离或现场安全验收。

## MuJoCo SIL 启动

`follow_sim` 里还有一对 MuJoCo 节点：物理世界是真的算出来的，话题契约仍与真车一致。它不属于发布包，也不会影响 `sim_node` 的运动学 SIL。

```text
mujoco_world   加载 sim/car.xml，跑物理，发 /odom /tf /tf_static /scan /PowerVoltage /camera/color/*
mujoco_follow  只吃 /scan + /camera/color/image_raw，发 /cmd_vel /follow_state
```

两个节点之间没有共享内存、没有互相 import，只通过话题说话；把 `mujoco_world` 换成真车，`mujoco_follow` 不需要改。

话题、坐标系、雷达束数和量程都来自 `ros2_ws/src/follow_sim/config/sim_vehicle.json`，两个节点和批量实验共用这一份；每个字段都带证据等级（`factory_model` / `observed_read_only` / `simulation_assumption` / `teaching_placeholder` / `unmeasured`），未实测的物理量保持空值，不填猜测值。

启动（容器内，仓库挂载在 `/work`）：

```console
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
export MUJOCO_GL=osmesa ROS_DOMAIN_ID=42 ROS_LOCALHOST_ONLY=1
ros2 launch follow_sim mujoco_sil.launch.py
ros2 launch follow_sim mujoco_sil.launch.py person_x:=3.4 person_y:=1.4
```

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | 进 world | 0.5 s 无新命令即停车 |
| `/sim/person` | `geometry_msgs/Point` | 进 world | 挪人 |
| `/odom`、`/tf` | `nav_msgs/Odometry`、`tf2_msgs/TFMessage` | 出 world | 位姿来自物理世界，`odom_combined → base_footprint`；twist 是车体实测速度，不是最新一条 `/cmd_vel` |
| `/tf_static` | `tf2_msgs/TFMessage` | 出 world | 静态 TF 替身：`base_footprint → base_link / laser / camera`，每 1 s 重发一次，来源写在配置里 |
| `/scan` | `sensor_msgs/LaserScan` | 出 world | 540 束、10 Hz、`frame_id=laser`、量程 0.15～50.0 m、打空为 `inf`，从车顶 `lidar` site 出发，跳过自身底盘 |
| `/PowerVoltage` | `std_msgs/Float32` | 出 world | 配置里的常量电压；启动前若已有发布者则拒绝启动 |
| `/camera/color/image_raw` | `sensor_msgs/Image` | 出 world | 320×240 `rgb8`，车头 `eye` 相机（fovy 65°） |
| `/camera/color/camera_info` | `sensor_msgs/CameraInfo` | 出 world | 与图像同一时间戳，焦距由 `eye` 相机 fovy 推出，无畸变 |
| `/follow_state` | `std_msgs/String` | 出 follow | 一行 JSON：状态、方位、像素数、前/左/右激光、左右轮速 |

挪人也可以在线做：`ros2 topic pub --once /sim/person geometry_msgs/Point "{x: 1.0, y: -0.5}"` 或 `ros2 param set /mujoco_world person_x 1.0`。

参数：`world_file`（默认自动找仓库根目录 `sim/car.xml`）、`vehicle_config`（空 = 用包内安装的 `config/sim_vehicle.json`）、`person_x/person_y`、`rate_hz`（物理 30）、`scan_every`（3 → 10 Hz）、`image_hz`（10）、`cmd_timeout_s`、`planar_constraint`（默认关；打开后强行把车压回平面，只用于教学演示）、`camera_width/height`；follow 侧 `laser_cutoff`、`data_timeout_s`、`fov_v_deg`。轮半径和半轮距不再单独给参数，统一取配置。跟随阈值仍是代码里的常量，与第 6、7 课一致。

三个实现细节：

- 渲染单开一条线程。容器里没有 GPU，osmesa 一帧要上百毫秒；放在物理循环里会把 30 Hz 拖成 17 Hz、仿真跑成慢动作。物理每帧只往快照里 `mj_copyData`，渲染线程按 `image_hz` 慢慢画。
- 世界节点会数“车身/轮子碰到别的实体”的接触步数并限频告警，地面接触不算。绕障跑完全程这个数字必须是 0。
- `/odom` 的 twist 取 `mj_objectVelocity` 的车体局部速度。轮速指令和实际车速不是一回事（原地转向时实测角速度明显小于指令值），把指令回填成反馈会掩盖打滑和滞后。


## 2026-11-26 MuJoCo SIL 验收

环境同下节容器（`ros2-learn:dev` + `pip install mujoco`（3.17.0）+ `libosmesa6`），`ROS_DOMAIN_ID=42`、`ROS_LOCALHOST_ONLY=1`、`MUJOCO_GL=osmesa`。未连接真车，未改动实车 systemd 与人工停止路径。

| 检查项 | 结果 |
| --- | --- |
| 构建 | `follow_sim` 单包 `colcon build --symlink-install` 通过，`mujoco_world` / `mujoco_follow` 入口与 `mujoco_sil.launch.py` 可从安装空间加载 |
| 话题频率 | `/odom` 28.4 Hz、`/scan` 8.8 Hz、`/camera/image_raw` 8.0 Hz（软件渲染上限所致，物理接近实时） |
| 雷达内容 | 360 束，`angle_min=-3.14`、`angle_max=3.12`、`frame_id=base_link`；停车时 114 条返回，最近 `0.50 m` 正对人 |
| 摄像头内容 | 320×240 `rgb8`，画面里只有人、石头、树和草地，没有激光辅助线 |
| 默认跟随 | 人 (2.0, 0.0)、车在原点：1.8 m → 稳定在 `0.50 m`，状态 `保持`，轮速归零 |
| 挪人 | `/sim/person` 与 `person_y` 参数均生效；人挪到车后时进入 `看不见 / 找人`（左 −2.0、右 +2.0 原地搜），约 6 s 后重新看见并追上 |
| 绕障 | 人 (3.4, 1.4)、石头 (1.5, 0.62) 挡路：出现 `绕障`，左轮 +3.8 / 右轮 −2.2 借右侧通过，最终稳定 `0.50 m`、`保持` |
| 碰撞计数 | 上述两段跟跑全程 `0`；反例（直接 `0.2 m/s` 冲向人）出现 `碰撞接触步数 331` 并持续告警 |
| 关停 | launch `SIGINT` 后两节点 `process has finished cleanly`，渲染线程 3 s 内退出 |

补充说明：

- 仿真时间略慢于墙钟（渲染线程抢 CPU 时 `/odom` 掉到 28 Hz 左右）。执行器看门狗、`/cmd_vel` 超时都按墙钟计时，因此看到的是真实的看门狗语义；但不要把这里的位移速度当成真车速度。
- 人是运动学物体（贴地、站直、清除速度），不模拟人的质量与行走；车是完整刚体动力学，会撞、会被石头顶偏。
- `mj_ray` 只跳过车身，不跳过轮子；射线起点在车顶 `lidar` site，才不会被自己的车轮挡住。
- 仍未验证：真车话题名与 TF 帧名、相机标定、底盘动力学与制动距离。MuJoCo SIL 只证明“控制逻辑与接口自洽”，不构成车辆安全验收。

## 2026-12-04 仿真契约统一

`follow_sim` 的 MuJoCo 节点、运动学节点和批量实验改为共用一份参数清单 `ros2_ws/src/follow_sim/config/sim_vehicle.json`，每个字段带证据等级，未测物理量保持空值。

- 话题与坐标系改成真车契约：`/cmd_vel`、`/odom`（`odom_combined → base_footprint`）、`/scan`（`frame_id=laser`、540 束、0.15～50.0 m）、`/PowerVoltage`、`/camera/color/image_raw`、`/camera/color/camera_info`；图像坐标系仍是占位 `camera`。
- 世界节点把配置里的几何写进 MJCF：车壳半宽、车头参考点、雷达安装点、轮距与轮半径；相机光学中心不动，因为 `camera_link_x_m` 是原厂 link 位置，不等于镜头光学中心。
- `/odom` 的 twist 改为车体实测速度（`mj_objectVelocity` 的局部速度），不再回填最新一条 `/cmd_vel`；`/PowerVoltage` 发布配置里的常量电压；新增 `/tf_static`（`base_footprint → base_link / laser / camera`，每 1 s 重发）和 CameraInfo。
- 取消默认的“把车压回平面”钳制，改为 `planar_constraint` 参数，默认关闭；车轮与车体按刚体动力学自由运动。
- 运动学节点同样改用配置的话题、坐标系、束数和量程，并修正 `angle_max`（原先写成整圈 2π，应为最后一束角度）。

本轮验证没有连接或部署真车：

- 主机 `python -B -m pytest -q -p no:cacheprovider`：`141 passed, 2 skipped`，两项跳过仍因缺少可选 MuJoCo 依赖。
- MuJoCo 环境 `tests/test_sim_experiments.py` + `tests/test_sim_vehicle_params.py`：`46 passed`，含保存模型的重放一致性。
- 容器（`ros2-learn:dev` + MuJoCo 3.17.0 + `libosmesa6`，`ROS_DOMAIN_ID=91`、`ROS_LOCALHOST_ONLY=1`）内 `follow_sim` 单包 `colcon build --symlink-install` 通过，`mujoco_sil.launch.py` 启动后各话题实测如下。

| 检查项 | 结果 |
| --- | --- |
| `/odom` | `odom_combined → base_footprint`，twist 为实测值；停止后 `linear.x=0` |
| `/scan` | 540 束、`angle_min=-3.141593`、`angle_max=3.129957`、`frame_id=laser`、量程 0.15～50.0 m |
| `/PowerVoltage` | 12.4 V 常量 |
| `/camera/color/camera_info` | `frame_id=camera`、320×240、`fx=188.362`（由 `eye` 相机 fovy 65° 推出）、`plumb_bob` 零畸变 |
| `/tf_static` | `base_footprint → base_link (0)`、`→ laser (0.03163)`、`→ camera (0.10709)` |
| 默认跟随 | 人 (2.0, 0.0)：间距 1.81 m → 0.50 m，状态由 `靠近` 转为 `保持`，轮速归零，全程无碰撞告警 |
| 关停 | launch `SIGINT` 后两节点正常退出 |

- `python ops/build_release.py` 成功，归档 SHA-256 仍为 `a721ca83d19928a5e1c3f3ab4f6488fb4211ac4c9b03aaddf469e1c524c02128`（`follow_sim` 不进发布包）。

仍待核对：真车是否存在 `base_link`、原厂静态 TF 链、相机光学外参与坐标系名，以及底盘质量、转动惯量、轮胎摩擦、电机响应、指令延迟和各档制动距离。这些在配置里标为 `simulation_assumption` 或 `unmeasured`，仿真结论不构成车辆安全验收。

## 2026-12-04 合入主干 2.2.4

`follow_bridges` 的执行器与传感器实现已合入主干 2.2.4 契约：执行器使用 `arm_id` 租约和单调 `plan_at`，要求里程计新鲜并上报位姿；传感器上报四向净距和直行短测的可前进距离；未完成制动标定时继续使用 `0.07 m/s` 前进上限。`src/follow_actuator.py`、`src/follow_sensors.py` 仍是兼容入口，车端部署和开机脚本会同时安装 `follow_bridges/` 包目录。

本轮验证没有连接或部署真车：

- 主机测试为 `113 passed, 2 skipped`，两项跳过仍因缺少可选 MuJoCo 依赖。
- ROS 2 Humble 容器内 `follow_bridges`、`follow_bringup`、`follow_sim` 三包 `colcon build --symlink-install` 成功。
- `ROS_DOMAIN_ID=42`、`ROS_LOCALHOST_ONLY=1` 的执行器 SIL 返回版本 `2.2.4`；`/arm` 发出租约，`0.07 m/s` 指令开始运动，停止刷新后以“指令看门狗超时”发布零速度。
- `wheeltec-2.2.4.tar.gz` 构建成功，归档 SHA-256 为 `a721ca83d19928a5e1c3f3ab4f6488fb4211ac4c9b03aaddf469e1c524c02128`。
- 该 SIL 只验证接口与控制逻辑自洽，不构成底盘动力学、制动距离或车辆安全认证。

## 2026-11-27 电池契约对齐

参考 `follow_motion` 已改为订阅 `std_msgs/Float32` 的 `/PowerVoltage` 并读取 `msg.data`，同时复用 `follow_bridges.battery_state.BatteryState` 的中位数滤波与低压锁存逻辑。无电压或低压锁存时发布零速度；低压但未锁存时沿用 `0.10 m/s` fallback。锁存后不会自动恢复，正式 Action 阶段仍需显式 arm 或重启路径。

`reference/ros2_ws/` 仍不参与活动 workspace 构建。本轮只对齐参考契约，没有修改实车 systemd、人工停止路径或主动安全参数；新增契约回归后主机套件为 `54 passed, 2 skipped`，两项跳过仍因缺少可选 MuJoCo 依赖。

## 2026-11-26 安装与 SIL 验收

验收环境为 Docker Desktop 中的 Linux ARM64 ROS 2 Humble，镜像 `ros2-learn:follow-acceptance`（基于本机 `ros2-learn:dev`），Python 3.10、OpenCV 4.5.4、NumPy 1.21.5。仓库挂载到 `/work`，主验收使用 `ROS_DOMAIN_ID=42`，独立健康状态迁移探针使用 `ROS_DOMAIN_ID=43`，均设置 `ROS_LOCALHOST_ONLY=1`。本次没有连接真车，也没有修改实车 systemd 单元或人工停止路径。

在容器内完成以下检查：

```console
source /opt/ros/humble/setup.bash
cd /work/ros2_ws
colcon build --symlink-install
```

| 检查项 | 结果 |
| --- | --- |
| ROS 2 导入与工作区构建 | Humble、`rclpy`、`tf2_msgs`、OpenCV 可用；`follow_bridges`、`follow_bringup`、`follow_sim` 三包构建成功 |
| 安装资源与 launch | 两个桥节点入口、launch 参数及配置资源可通过安装空间加载 |
| 节点与话题发现 | 发现 `/follow_sim`、`/codex_follow_actuator`，以及 `/cmd_vel`、`/odom`、`/scan`、`/PowerVoltage`、`/tf` |
| 执行器健康迁移 | 仿真启动前 `/health` 返回 `503`；里程计和电压到达后返回 `200`，实测电池电压 `12.4 V` |
| 人工 arm/stop HTTP 契约 | 无请求体的 `POST /arm`、`POST /stop` 均返回 `200 {"ok": true}`；同一 keep-alive 连接上的非空 JSON 请求体也被正确消费 |
| 低速运动 | 命令 `0.05 m/s` 后前进位移约 `0.030 m`，最大前进速度 `0.05 m/s`，末次命令速度为 `0.0` |
| 执行器看门狗 | 停止刷新命令后进入 `指令看门狗超时` 并发布零速度；配置阈值保持 `0.28 s` |
| 仿真看门狗 | 无新命令约 `0.499 s` 后停止积分；配置阈值保持 `0.5 s` |
| 传感器 HTTP | `/frame` 返回彩色 JPEG，实测帧龄约 `0.002 s`；`/scan` 最近距离 `0.12 m`、龄期约 `0.053 s` |
| TF 与雷达投影 | 合成静态 TF 下得到 179 个投影点，最近距离约 `0.376 m`，前方净距约 `0.3756 m` |
| 信号关停 | 容器 `SIGTERM` 转为 launch 的 `SIGINT`；`ExitCode=0`、`OOMKilled=false`，`sim_node` 与 `actuator_bridge` 均正常退出 |
| 主机回归 | `50 passed, 2 skipped`；两项跳过均因未安装可选 MuJoCo 依赖 |
| 发布包 | 构建、解压与全部 SHA-256 校验通过；归档大小 `809641` 字节，SHA-256 为 `53b6c161ec2c36a31091c81b4c062947764ca48d26249836513fc6811c1177f7` |

补充说明：

- DDS 发现需要时间，短时发布脉冲不能代表稳定话题；验收使用持续发布和条件轮询。执行器 `0.28 s` 阈值由单元测试验证，运行时观察值还包含订阅者发现延迟，不能把观察端延迟当作配置值。
- 当前 TF 实现直接订阅 `tf2_msgs/TFMessage`，支持正向、反向、动态/静态和多跳变换，并使用最新保存的变换；它不按图像时间戳插值。`10000` 次随机旋转与三次精确 180° 旋转压力检查通过。
- 实车仍需检查：真实话题和 TF 帧名、相机/雷达标定、底盘订阅与里程计、实际电压曲线、低速及转向、人工停止延迟、低电压锁存、遮挡/多人场景和制动距离。SIL 不构成车辆安全认证。
