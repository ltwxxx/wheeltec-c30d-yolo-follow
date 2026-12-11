# 文档索引

按使用场景查找项目资料。第一次了解项目，可先读[架构说明](architecture.md)和[小车说明书](小车说明书.md)。

## 项目与架构

- [架构与目录约定](architecture.md)：运行链、模块职责、ROS 2 接口和发布目录映射。
- [小车说明书](小车说明书.md)：硬件组成、使用方式、跟随逻辑和安全状态。
- [实验室空间采集与 MuJoCo 导出](lab-mapping.md)：二维 SLAM 预览、采集页面和第一版 MJCF 环境导出。
- [小车说明书与项目工作汇报 PDF](../output/pdf/Wheeltec-C30D-小车说明书与项目工作汇报.pdf)：适合快速浏览和分享的导出版。
- [HTML 交互页与讲解稿](html/说明.md)：硬件结构探索页、18 页架构导览与页面预览。

## 开发与运行

- [本地开发](development.md)：Python 环境、依赖组、常用命令和 CI 范围。
- [ROS 2 包化运行](ros2-packages.md)：活动包结构、colcon 构建、launch、参数与 SIL 验证。
- [部署、连接与排障](deployment.md)：连接现有小车、发布更新、服务检查和故障定位。
- [控制页入口](control-page.md)：本机与局域网控制入口的配置状态。
- [运动与识别调参](tuning-guide.md)：参数含义、调节顺序和复测方法。

## 验证与项目记录

- [实车实施记录](IMPLEMENTATION.md)：已部署变更、现场测量和待完成验收项。
- [批量仿真实验](sim-experiments.md)：MuJoCo 场景、指标、结果和复现实验步骤。
- [技术评估](technical-assessment-2026-11.md)：当前实现与更完整机器人软件栈的差距分析。
- [现场验证摘要](../validation/README.md)：已记录的试车条件与结果。

## 学习与研究

- [ROS 2 学习笔记](ros2-learning-notes-01.md)：从本项目接口开始的 ROS 2 入门材料。
- [小车架构与具身岗位路线](embodied-robotics-architecture-research.md)：分层架构、岗位方向和学习路线调研。
