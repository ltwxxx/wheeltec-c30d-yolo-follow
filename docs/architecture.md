# 架构与目录约定

```mermaid
flowchart LR
    Browser[电脑浏览器 :8769] --> Tunnel[Ubuntu-F SSH 转发]
    Tunnel --> Web[车端 Flask :18769]
    Camera[相机 / 雷达 / 里程计] --> Sensors[ROS 传感器桥 :18767]
    Sensors --> Perception[YOLO / 轨迹关联 / Re-ID]
    Perception --> Session[FollowSession 会话]
    Session --> Motion[FollowMotion 速度规划]
    Motion --> Actuator[执行器桥 :18768]
    Actuator --> Base[ROS 底盘]
    Web --> Session
```

## 模块职责

| 目录 / 模块 | 职责 |
| --- | --- |
| `src/camera_viewer.py` | HTTP 页面和接口、感知与控制循环协调 |
| `src/follow_session.py` | 人物选择、确认、等待、恢复、停止和会话标识 |
| `src/follow_motion.py` | 车头净距、障碍等待、速度上限和加速度限制 |
| `src/follow_control.py` | 传感器数据结构、人物测距关联和共享控制计算 |
| `src/edge_*.py` | YOLO ONNX 推理、两阶段轨迹关联和 OSNet Re-ID |
| `src/follow_actuator.py`、`src/follow_sensors.py` | 旧发布布局的兼容入口，转发到 ROS 节点实现 |
| `ros2_ws/src/follow_bridges/follow_bridges/lab_geometry.py`、`src/lab_mjcf.py` | RGB-D 点投影、SLAM 占据格挤出与 MuJoCo MJCF 环境导出 |
| `ros2_ws/src/follow_bridges/follow_bridges/` | ROS 相机/雷达读取、速度下发、指令看门狗、电压保护和 HTTP 兼容接口 |
| `ros2_ws/src/follow_bringup/` | 组合 launch、话题名和 HTTP 端口参数 |
| `ros2_ws/src/follow_bridges/follow_bridges/follow_settings.py` | 共享配置加载及范围校验 |
| `src/follow_settings.py`、`src/battery_state.py`、`src/lidar_geometry.py` | 旧平铺布局的兼容导入，复用 ROS 包中的唯一实现 |
| `src/runtime_paths.py` | 源码目录与车端发布目录的资源定位 |
| `web/templates/` | Flask 网页模板 |
| `ops/` | 运维与发布，不承载跟随决策 |

## 控制边界

会话状态由车端控制循环更新；网页读取状态不推动跟随决策。关闭页面不取消已启动会话。控制服务启动后进入待机；旧启动请求不能在人工停止后恢复运动。预测框只用于关联，运动需要新的可信观测。

执行器独立执行指令过期停车、电压保护和停止检查。网页所示计划速度、实际下发速度和里程计反馈应分别读取，不能互相替代。

## 仓库与发布目录

源码应用模块保持平铺；ROS 桥只维护在活动 workspace 中，发布器将其复制到既有车端布局。发布包沿用已安装小车的平铺应用模块结构：

| 仓库路径 | 发布包 / 车端路径 |
| --- | --- |
| `src/*.py` | `*.py` |
| `ros2_ws/src/follow_bridges/follow_bridges/*.py` | `follow_bridges/*.py` |
| `config/follow_settings.json` | `follow_settings.json` |
| `config/calibration.json` | `calibration.json` |
| `config/botsort_reid.yaml` | `botsort_reid.yaml` |
| `web/templates/follow.html` | `templates/follow.html` |
| `web/templates/lab_mapper.html` | `templates/lab_mapper.html` |
| `models/osnet_*`、相关许可证 | `models/` 中对应文件 |
| 选定的 `ops/` 文件 | `ops/` 中对应文件 |

完整白名单在 `ops/build_release.py`。`runtime_paths.py` 同时随 ROS 桥复制到容器，避免配置模块缺少依赖。不要把整个源码仓库直接覆盖到运行目录。ROS 2 包的构建、launch 和资源安装见 [ROS 2 包化运行](ros2-packages.md)。
