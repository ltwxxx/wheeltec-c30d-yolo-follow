# Wheeltec C30D 人物跟随

基于 Raspberry Pi 5、YOLO11n、二维激光雷达和 OSNet Re-ID 的室内跟随小车。支持指定人物跟随和不认主跟随。当前版本为 **2.3.4**，实车验收仍在进行中。

## 系统概览

**3090 自主补图。** 在[实验室建图页](http://127.0.0.1:8769/lab)打开已有 SLAM 建图会话，关闭模拟起点，按需框选补扫区与禁入区。点击「静止联调」，查看 3090 选择的观察位、推理时间和车端 Nav2 复核的路线长度。「停止实车任务」可取消选点、规划或行驶。实车入口需要停车验收和车端放行，程序重启后保持待机。[联调与回退记录](validation/2026-12-21-补图与五厘米净距.md)

自动通行、补图、找物巡搜与制动短测使用统一的四向雷达净距。半径 20 cm 的车身保护圈外，任一方向净距 **≤5 cm** 即禁止运动。行驶时另计延迟、制动和路径误差，可能提前减速或停车。人物跟随和找物的目标停距保留 30 cm。

**遥控绕场建图。** 从控制台进入「遥控驾驶」，需要地图时先点「开始雷达建图」，再点「接管遥控」。接管后由驾驶者判断障碍并停车，雷达继续采图。W/S 前进和后退，A/D 左转和右转，支持组合转弯。前进和倒车上限均为 0.25 m/s。行进中转弯上限为 1.00 rad/s，单按 A/D 原地转向上限为 1.80 rad/s。手动驾驶时由驾驶者查看电压并决定何时停车。要恢复手动低压保护，可将配置中的 `teleop_low_voltage_protection` 设为 `true` 后重启执行器。车头视频和实测里程计轨迹同时显示。松开按键停车，空格结束接管。结束后可导出轨迹，在「房间地图与禁入区」读取并保存雷达地图。[本机遥控页](http://127.0.0.1:8769/teleop)

**追踪抛出的纸团。** 在控制电脑打开 8769 控制页，进入「地面物品识别 → 打开纸团高速追踪」。车头彩色相机以 320×240、60 FPS 采样，RTX 3090 在原采样帧上叠加运动轨迹与 YOLO 检测框。[现场验收](validation/纸团高速追踪.md)

ROS 2 负责传感器和底盘接口；Python/Flask 应用完成检测、跟踪、会话状态与速度规划。当前桥接与安全逻辑已迁入 `follow_bridges` 包，组合启动由 `follow_bringup` 管理；两个本机 HTTP 桥接端口连接应用和 ROS 2 节点。

**2.2.0 支持按文字找物。** 在 8769 控制页输入「纸箱」或「透明矿泉水瓶」，可查看 RTX 3090 返回的候选框、对应照片和确认状态。车端还提供房间建图、禁入区与 Nav2 规划入口。当前实车开放静止找物，巡搜和靠近仍待停车验收。[房间找物指南](docs/房间找物.md) · [本版现场记录](validation/房间找物验收.md)

**2.1.0 增加 RTX 3090 多模态通行。** 在电脑的 8769 控制页输入任务并点击「开始只观察」，可以查看四向雷达净距、模型建议、底盘指令及延迟。实车制动标定期间，两种人物跟随模式前进指令均限制在 0.07 m/s，近距最高 0.05 m/s。多模态实车动作仍待 P0 验收。[多模态使用与验收](docs/多模态通行.md) · [P0 记录](validation/P0-验收记录.md) · [调参方案](docs/tuning-guide.md)

[小车说明书](docs/小车说明书.md) · [历史版说明书与项目工作汇报（PDF，12 页）](output/pdf/Wheeltec-C30D-小车说明书与项目工作汇报.pdf)

```mermaid
flowchart LR
    S[相机 / 深度 / 雷达] --> R[ROS 2 Sensors<br/>follow_sensors.py]
    R -->|HTTP :18767| A[Python / Flask<br/>camera_viewer.py]
    A --> P[检测、跟踪、Re-ID<br/>edge_*.py]
    P --> O[Observation<br/>follow_control.py]
    O --> F[会话与运动规划<br/>follow_session.py<br/>follow_motion.py]
    F -->|HTTP :18768| X[ROS 2 Actuator<br/>follow_actuator.py]
    X -->|/cmd_vel| B[底盘]
    B -->|/odom、/PowerVoltage| X
    X -->|健康状态| F
```

> 在这台 Windows 电脑上使用 [本机控制页](http://127.0.0.1:8769/)。手机等其他设备的局域网入口待配置。

## 目录结构

```text
.
├── src/                  Python 应用：网页、感知、会话、运动、安全与资源路径
├── web/templates/        Flask 控制页面
├── ros2_ws/src/          活动 ROS 2 节点、bringup 与轻量差速仿真包
├── reference/ros2_ws/    ROS 2 架构参考骨架，不参与当前构建
├── sim/                  MuJoCo 场景、演示脚本和批量跟随实验
├── config/               运行参数、几何标定和跟踪器配置
├── models/               推理权重、模型元数据及许可证
├── ops/                  发布、部署、连接、诊断和现场记录脚本
├── requirements/         开发、车端、桌面、导出和仿真依赖
├── tests/                自动化测试
├── validation/           实车验收摘要与遥测记录
├── docs/                 架构、开发、部署、研究和调参文档
│   └── html/             交互式硬件页与架构导览
├── assets/samples/       开发样本
├── output/pdf/           项目说明 PDF
├── releases/             发布归档输出目录
├── tools/legacy/         历史工具，不是当前运行入口
└── .github/              CI、Issue 与 Pull Request 模板
```

`src/` 保持应用模块平铺；`src/follow_bridges/` 是供旧发布布局使用的 ROS 节点实现副本，活动 ROS 包位于 `ros2_ws/src/follow_bridges/`。`ros2_ws/build/`、`install/` 和 `log/` 是本地产物，不属于源代码。

## 开发命令

```console
python -m venv .venv
python -m pip install -r requirements/dev.txt
python -m pytest -q -p no:cacheprovider
python ops/build_release.py
```

测试使用传感器数据和 ROS 替身，不会驱动小车。构建产物写入 `releases/`。本地运行网页需要配置相机、ROS 2 桥和推理后端；连接现有小车的 Windows 入口见 [部署指南](docs/deployment.md)。实车试跑脚本会发送运动指令，操作条件见部署文档。

## 文档入口

按“项目概览、开发、运行、验证、学习”浏览[文档索引](docs/README.md)。常用入口：[架构](docs/architecture.md) · [开发](docs/development.md) · [ROS 2 包化运行](docs/ros2-packages.md) · [部署](docs/deployment.md) · [调参](docs/tuning-guide.md) · [实车记录](docs/IMPLEMENTATION.md) · [仿真实验](docs/sim-experiments.md) · [项目 HTML 页](docs/html/说明.md) · [小车说明书 PDF](output/pdf/Wheeltec-C30D-小车说明书与项目工作汇报.pdf)。

凭据、SSH 私钥、运行缓存和原始日志不应提交。贡献流程见 [CONTRIBUTING.md](CONTRIBUTING.md)；仓库规范见 [AGENTS.md](AGENTS.md)。
