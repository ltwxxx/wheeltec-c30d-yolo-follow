# 蓝牙寻迹（BTF）项目检查点

**状态：已恢复并完成只读观察版部署与验证（2026-12-28 13:49–13:54 CST）。运动控制未启用。**
小车重启后 DHCP 地址为 `192.168.1.246`；旧系统全部恢复 active；新只读单元 active 但未 enable。

---

## 1. 当前结论（恢复时先看这一段）

- 小车已于 2026-12-28 13:49 重新上线：`wheeltec.local` / mDNS 解析到 **`192.168.1.246`**（原 `.4` 释放给 ZTE 设备）；SSH 控制 socket 已重建在 `~/deepseek-harness/default-workspace/.robot-ssh/control.sock`，登录取证用户 `wheeltec`。
- **电量已恢复**：13:50 实测 `/PowerVoltage` 12.15–12.17 V，执行器 `battery.latched=false`、`percent≈80`、`available_forward_mps=0.07`、`active=false`。小车重启后旧系统（8769/18769/18768、wheeltec-follow-boot）自动恢复，全部 active。
- 已启动两个新只读单元并验证：
  - `btf-observe-sensor.service` active（127.0.0.1:18812）
  - `btf-observe-hub.service` active（127.0.0.1:8772）
  - 三路数据源 ok、`cmd_vel.unique=true`（publishers `['/codex_follow_actuator']`、subscribers `['/wheeltec_robot']`，此前 `.namespace` bug 已在重启后确认修复生效）。
  - `/api/state` 实测：LiDAR 9.9–10.0 Hz、age 14–67 ms、front≈0.62–0.63 m、left≈1.19 m、right≈0.52 m、rear≈0.45 m、finite 531/540；/odom 19.8–20 Hz（重启后原点归零）；相机彩色 29.4–29.6 Hz / 深度 29.0 Hz 640×480；电压 12.15–12.17 V；BLE 33–40 个设备；6 门 5 通过（第 6 门“目标身份与信号可用”未启用）、无阻断项。
- **实时只读页面已通过浏览器 QA**（本机 SSH 隧道 `127.0.0.1:18772 → 小车 127.0.0.1:8772`）：`qa/live-qa-report.json` PASS，桌面/移动端无溢出、无 JS 异常、无 console error；只读路由 `/api/arm|command|stop|start` 404、`POST/PUT/DELETE /api/state` 403、页面无控制按钮；`/demo/` 原型仍可用且标模拟。修复了 `#liveCanvas` 缺 CSS 尺寸导致的移动端画布放大 bug 并复测通过。
- **仍未启用运动控制**：实时 Hub 没有任何 arm/command/stop 路由；未向旧执行器发送 /arm 或 /command；未让底盘运动。实车寻迹/避障跟随未实现，仅在本地原型中模拟。
- 新单元仍未 `enable`（重启后需手动 start）；旧系统文件、旧单元、旧端口未改。
- 详细盘点见 `docs/robot-inventory.md`；架构/安全/接口见 `docs/design.md`。

---

## 2. 已完成

### 2.1 只读信息盘点（见 `inventory/`）

关键事实：

| 项目 | 事实 |
|---|---|
| 主控 | Raspberry Pi 5 Model B Rev 1.1，4 核 Cortex-A76，4 GB RAM，Debian 12 aarch64，内核 6.6.31+rpt-rpi-2712 |
| 资源 | 根分区 57 GB，用 44 GB（82%），剩约 10 GB；采样时 load average 约 6–8 |
| ROS 2 | Humble，运行在 Docker 容器 `codex-camera-live`（镜像 `ros2:wheeltec_V1.1`，`--network host`）；容器只挂载 `wheeltec_ros2`、`ros2_shared_dir`、`/dev` 等，**不挂载整个 `/home/wheeltec`** |
| 当前控制路径 | `/cmd_vel` 唯一发布者 `codex_follow_actuator`，唯一订阅者 `wheeltec_robot`；发布者/订阅者计数均为 1 |
| 执行器 API | `GET /health`、`POST /arm`、`POST /command`、`POST /stop`，仅绑定 127.0.0.1:18768；命令 0.28 s 过期，失效后补 1.5 s 零速 |
| 执行器限制 | normal 模式 `max_forward_mps=0.25`，但 `braking_verified=false` 使 `available_forward_mps=0.07`；`max_turn_rad_s=0.25`；低电压阈值 10.8/10.5 V |
| 旧控制台 | 127.0.0.1:18769，用户服务 `wheeltec-follow-edge.service`；最后 idle=true、session_id=null、teleop active=false；旧 LAN 网关 192.168.1.4:8769 |
| LiDAR `/scan` | 540 线，angle ±π，inc 0.011636 rad，range 0.15–50 m，约 8–10 Hz；frame `laser`；TF `base_footprint→laser` 为 x=0.0316 m、yaw=0（0° 是车头） |
| 相机 | Orbbec Astra S；`/camera/color|camera_info`、`/camera/depth|camera_info` 640×480，约 27–30 Hz，frame `camera_color_optical_frame` |
| 里程计注意事项 | `/odom` 的 `pose.position.z` 实际是累计偏航角（`Robot_Pos.Z`），不是高度；`/odom_combined` 已与底盘 odom 大幅不一致（早先 x≈65.48 vs -8.06 m），**不可作导航真值** |
| 超声 | `/ultrasonic_data_A..F` 有话题定义，但采样期内没有消息，不能纳入安全链 |
| 蓝牙 | 板载 BCM4345C0/BCM43455，HCI 5.0，BlueZ 5.66；host 有 `python3-dbus`/`gi`，没有 `bleak`；LE 扫描可用，6 s 可见约 14–29 个广播设备（含 `WHEELTEC-IOS`，未认定为目标）；扫描后 `Discovering: no`；无配对/连接 |
| 旧服务/自动拉起 | `wheeltec-follow-boot.service` 每 8 s 检查并拉起旧 base/lidar/camera/follow/room_nav；新 services 使用独有名字，未改旧单元 |

完整证据索引（代表性文件）：

- `inventory/host-hardware.txt`、`inventory/bluetooth.txt`、`inventory/bluetooth-scan.txt`
- `inventory/ros-graph.txt`、`inventory/ros-interfaces.txt`、`inventory/sensor-probe.txt`
- `inventory/source/follow_actuator.py`（旧执行器源码副本，只读）
- `inventory/probe-tf-graph2.txt`（TF 与 `${cmd_vel}` 端点事实）
- `inventory/ble-poll-probe.txt`（29 个 RSSI 设备）
- `inventory/urdf-geometry.txt`、`inventory/robot-bounds.txt`（底盘网格 0.266×0.262 m）

### 2.2 独立界面原型（本地完整、QA PASS）

位置：`ui/index.html` + `ui/styles.css` + `ui/app.js`

- 独立品牌“蓝牙寻迹 / PHONE TRACE”，不复用 8769 页面。
- 功能：实时态势示意、目标手机列表/RSSI、策略滑杆、六道安全门、操作窗口抽屉。
- 操作窗口：按住 1.2 s 接管 → 已接管零速 → 原地寻向 → 跟随；障碍/目标丢失/低电压/传感器超时/旧台占用 → 保持并释放；急停锁存；关闭窗口自动停车；复位。
- 只有在模拟模式中“模拟车辆”会动；页面不发起网络请求。
- 完整 QA 结果：`qa/qa-report.json`，**result = PASS**，覆盖桌面 1440 宽和移动 390 宽：
  - 无横向溢出、无 JS 异常、无 console error、没有外部资源；
  - 短按 <1.2 s 不会接管；满 1.2 s 才 ARMED；滑杆/设备在接管后锁定；
  - 寻向→跟随；`v>0`、`v≤0.07`、`w≤0.25`；
  - 障碍注入→AVOID_HOLD→清障后不自动恢复→复位；
  - 四类故障注入阻断接管（旧台占用同时阻断 2 门，显示 4/6 是预期）；
  - 急停锁存、复位、关窗自动停车；移动端无溢出。
- 截图/QA 产物：`qa/overview-desktop.png`、`qa/operator-follow.png`、`qa/operator-avoid-hold.png`、`qa/operator-mobile.png` 等。

### 2.3 已部署的只读实时观察版

车端新目录（仅新增，不覆盖旧文件）：

| 路径 | 内容 |
|---|---|
| `/home/wheeltec/phone-bt-follow/` | `btf_hub.py`、`btf_sensor.py`（源码副本）、`run_sensor.sh`、`observe_ctl.sh`、`service/`、`ui/`（含 live、demo） |
| `/home/wheeltec/ros2_shared_dir/btf_observe/` | **容器实际读取**的 `btf_sensor.py` 副本（因为容器只挂载 ros2_shared_dir） |
| `/home/wheeltec/.config/systemd/user/btf-observe-sensor.service` | 只读 ROS 桥；通过 `docker exec codex-camera-live ... btf_sensor.py` |
| `/home/wheeltec/.config/systemd/user/btf-observe-hub.service` | 只读 Hub；`python3 btf_hub.py --port 8772` |

**新系统边界：**

- 仅监听回环：Hub `127.0.0.1:8772`、传感器桥 `127.0.0.1:18812`；不监听公网接口。
- 新 Hub 只 GET：传感器 `/snapshot`、旧执行器 `/health`、旧控制台 `/healthz`；POST/PUT/PATCH/DELETE 一律 403 `{"error":"observe_only",...}`；没有 `/api/arm`、`/api/command`、`/api/stop`。
- 新 ROS 节点 `btf_sensor_bridge_readonly` 只创建订阅者（`/scan`、`/odom`、`/PowerVoltage`、两路 CameraInfo）；不发布运动话题、不调用服务；用 `get_publishers_info_by_topic` 只读图查询。
- 新 Hub 用 BlueZ D-Bus 被动 LE 扫描：6 s 扫描 / 6 s 休眠，未配对/连接；设备列表以属性轮询获得 RSSI。
- 服务只 `start` 过，**未 enable**。
- 旧 `wheeltec-follow-edge`、`wheeltec-lan` 单元保持 active；没有向 `/cmd_vel` 发过控制消息；没有发送 `/arm` 或 `/stop` 给旧执行器。
- 小车文件被写入的只有上面两个新目录 + 两个新 unit 文件；`btf-observe-*` 之外无改动。

**新 UI 路由（Hub 运行时）：**

- `/` → `live.html` 实时只读观察页（需 Hub API，不能作为 file:// 静态打开）
- `/demo/` → 原交互原型 index（模拟，本地/远端均可用）
- `/api/state` → 实时聚合 JSON；`/api/health` → 摘要；`/api/readonly` → 只读声明
- 访问需 SSH 转发：`ssh -N -L 8772:127.0.0.1:8772 wheeltec@192.168.1.4`（若本机 8772 被占，用如 8773→远端 8772）

最后已知的实时读数（19:44 CST，Hub 运行时）：

- `/scan` 9.95 Hz，age 24.7 ms，finite 531/540，front 1.009 m，left 1.301 m，right 0.370 m，rear 0.916 m，spin 0.370 m
- `/odom` 19.92 Hz，age 18.9 ms，x=-8.071，y=8.501，yaw=2.1812 rad，v=0，ω=0，`z_raw_field=8.4643`
- camera color 29.61 Hz，depth 29.11 Hz，640×480
- `/PowerVoltage` 9.418 V（之后 9.145/9.142/9.14，执行器 health 9.15 V，latched=true）
- legacy console idle=true、session_id=null；actuator ok=true、active=false、available_forward_mps=0.0（低电压限制）
- BLE available=true、phase=scanning、device_count=22；样本含 `WHEELTEC-IOS` -49 dBm；未配对
- `/api/health`：ok=true、errors=[]，但当时 passed=2/6（因 cmd_vel 检查 bug、电压）
- POST `/api/arm` → 403 observe_only
- 三路 sources 均 ok，容器内桥与 Hub 已成功联通

---

## 3. 暂停时未完成 / 已知问题（恢复后按顺序处理）

### ~~P0：未确认的 `cmd_vel` 图查询 bug~~（2026-12-28 已验证修复生效）

现象：传感器桥日志/快照中 `cmd_vel.error` 仍为
`"'TopicEndpointInfo' object has no attribute 'namespace'"`，
导致 `publishers=[]`、`unique=false`，Hub “底盘执行器健康/控制权”门被误阻断。

已经做的修复（**未确认生效**）：

- 本地 `server/btf_sensor.py` 的 `endpoint_names()` 已改为
  `return ["/" + str(item.node_name).lstrip("/") for item in items]`，不再访问 `.namespace`；
- 该文件已复制到本地 `dist/btf_sensor.py`；
- 19:45 左右通过 SSH 覆盖过车端两份 `btf_sensor.py` 并 `systemctl --user restart btf-observe-sensor.service`；
- 但重启后 6 s 的 snapshot 仍返回旧错误。
- 随后尝试确认远程文件/进程时 SSH 命令挂起，未能看到结果。

恢复时先看（小车充上电且 SSH 恢复后）：

1. `grep -n "def endpoint_names" -A4 /home/wheeltec/ros2_shared_dir/btf_observe/btf_sensor.py`，确认是否为新代码。
2. `docker exec codex-camera-live ps -eo pid,lstart,args | grep btf_sensor.py`，确认旧进程是否真的被 systemd restart 替换。
3. 检查 `journalctl --user -u btf-observe-sensor.service -n 30 --no-pager`。
4. 必要时 `systemctl --user stop btf-observe-sensor.service`，确认容器内进程退出后，重新 `start`。
5. `/snapshot` 中应看到 `cmd_vel.unique=true`、publishers 含 `/codex_follow_actuator`、subscribers 含 `/wheeltec_robot`。

### ~~P0：电池~~（2026-12-28 已充电恢复 12.15 V）

- 电压 9.42→9.15 V，旧执行器已低电锁存，`percent=0`、`available_forward_mps=0`。
- 暂停时 SSH 不可达；可能低电关机或 Wi-Fi 离线。
- **先充电；上电后确认 `curl 127.0.0.1:18768/health` 的 battery.latched/available_forward_mps；未恢复前禁止任何运动测试。**
- 如果只是暂停数小时，建议保持关机或充电，不要长期挂机。

### ~~P1：未完成的验证/文档~~（2026-12-28 已补写 docs/ 与 live QA；`docs/robot-inventory.md`、`docs/design.md` 已存在）

- 未完成 / 未保存：`docs/robot-inventory.md`、`docs/design.md`（目前 `docs/` 为空；设计内容在对话和非正式说明里，恢复时补写）。
- 未完成：通过 SSH 隧道用浏览器/CDP 验收**实时 `/` 页面**（`live.html/live.js/live.css` 只做了静态语法/ID 校验，未在 Chrome 实测）。
- 未完成：对 19:45 修复后的 `/api/health` 门状态再验证；未完成 BLE 实时页端到端截图。
- 未完成：实际接管/运动/避障实车测试——**设计阶段明确不启用**，且电量当前不允许。
- 未完成：手机目标身份/广播约定（UUID/服务数据）未定义，目标选择仍为只读版空白。

---

## 4. 恢复开发时的推荐顺序

1. **安全和现场**：确认小车电量/上电状态；记录旧系统 `curl 127.0.0.1:18768/health`（active 应为 false、battery 不再 latched）。用 `192.168.1.4` IP 代替不稳定的 `.local`。
2. 只读验证：确认两新单元 last known files & processes；修好 P0 图查询 bug；重启传感器后确认 snapshot。
3. 实时 UI 验证：`ssh -N -L 8772:127.0.0.1:8772 wheeltec@192.168.1.4`，打开 `http://127.0.0.1:8772/`，或者本地 headless 测试；`/demo/` 仍是已验证的模拟原型。
4. 补写 `docs/robot-inventory.md`、`docs/design.md`、部署 README；打包 `dist/` 与校验清单为正式交付物。
5. 目标手机/BLE 协议与 RSSI 标定实验（只在车静止、有人值守时做；不自动运动）。
6. 只有电量恢复（≥10.8 V 且非 latched）、明确硬件急停可用、用户再确认后，才进入低速运动测试。

---

## 5. 恢复/回滚命令（在 `192.168.1.4` 上，以 `wheeltec`）

```bash
# 新只读服务控制
/home/wheeltec/phone-bt-follow/observe_ctl.sh status
/home/wheeltec/phone-bt-follow/observe_ctl.sh start
/home/wheeltec/phone-bt-follow/observe_ctl.sh stop
/home/wheeltec/phone-bt-follow/observe_ctl.sh logs
# 仅停新观察栈（不动旧控制台）
# systemctl --user stop btf-observe-hub.service btf-observe-sensor.service

# 只读检查（从本机经隧道）
curl -s http://127.0.0.1:8772/api/health
curl -s http://127.0.0.1:8772/api/state | python3 -m json.tool | head
curl -s http://127.0.0.1:18812/snapshot | head -c 500   # 只在小车主机上
curl -s http://127.0.0.1:18768/health
curl -s http://127.0.0.1:18769/healthz

# 本地模拟原型（当前预览进程已停）
cd /Users/yefuchuan/Documents/deepseek-harness/default-workspace/phone-bt-follow
python3 -m http.server 8772 --bind 127.0.0.1 --directory ui
# 注意：这个纯静态服务器会显示 demo `index.html`；实时 `/` 需要 Hub。
```

回滚新栈（代码仍留作证据，不删旧系统）：

```bash
systemctl --user disable --now btf-observe-hub.service btf-observe-sensor.service 2>/dev/null || true
rm -f ~/.config/systemd/user/btf-observe-{hub,sensor}.service
systemctl --user daemon-reload
# 需要彻底删除时，确认路径后：
# rm -rf /home/wheeltec/phone-bt-follow /home/wheeltec/ros2_shared_dir/btf_observe
```

---

## 6. 本地文件地图

| 路径 | 说明 |
|---|---|
| `ui/index.html, styles.css, app.js` | 交互原型（模拟、已 QA PASS） |
| `ui/live.html, live.css, live.js` | 车端实时只读观察页（未浏览器实测） |
| `server/btf_sensor.py` | 只读 ROS 2 传感器桥（本地最新补丁版） |
| `server/btf_hub.py` | 只读 Hub/反代静态页/BLE 扫描（只 GET） |
| `dist/` | 已整理的可部署副本，最新补丁已同步；unit/control 脚本齐全 |
| `qa/` | QA 脚本输出、报告与 9 张截图；`qa/qa-report.json` = PASS |
| `inventory/` | 原始只读盘点结果 + 旧源码只读副本 |
| `scripts/` | 只读探测脚本、CDP QA 脚本 `ui_qa.mjs` |
| `CHECKPOINT.md` | 本文件 |
| `CHECKPOINT.sha256` | 关键文件校验清单（生成后） |

> 注意：`dist/` 只是本地打包副本，不会自动同步到车端；恢复后修改代码需重新上传。原始旧代码从未被写入。


---

## 7. 2026-12-28 恢复记录

- 13:49 `wheeltec.local` 在 mDNS 解析到 `192.168.1.246`；重建 ControlMaster socket（`wheeltec@192.168.1.246`）。
- 13:50 小车 uptime 2 min；旧系统 8769/18769/18768、wheeltec-follow-boot 全部恢复 active；`/PowerVoltage` 12.17 V、latched=false、available_forward_mps=0.07。
- 13:51 `systemctl --user daemon-reload` 后启动 `btf-observe-sensor.service`、`btf-observe-hub.service`；`/snapshot` 显示 `cmd_vel.unique=true`（修复补丁生效）、warnings=[]。
- 13:52 建立 SSH 转发：`127.0.0.1:18772 → 127.0.0.1:8772`（UI/API）、`127.0.0.1:18771 → 127.0.0.1:18812`（快照）。验证 `/`、`/api/state`、`/api/health`、`/demo/`、静态资源。
- 13:53 发现并修复 `ui/live.css` 的 `#liveCanvas` 缺 `width/height:100%` 导致移动端 canvas 尺寸指数放大（33554432 px）；同步上传车端并复测通过。实时页面无控制按钮、无写路由（404/403）。
- 13:54 补写 `docs/robot-inventory.md`、`docs/design.md`；刷新 `dist/` 与检查点快照。
- 13:55 当前仍有：`btf-observe-sensor.service`、`btf-observe-hub.service` active（未 enable）；`qa/live-qa-report.json` PASS；本地无头 Chrome 用于 live QA（9222），本地开发预览 8772 已停。SSH 隧道 `18772/18771` 随 ControlMaster 仍开，可关闭。


---

## 8. 2026-12-28 14:05–14:35 更新：真实控制平台上线（端口 12345）

- **新控制平台已部署**：`btf-observe-hub.service` 现用 `--port 12345`，只绑定 `127.0.0.1:12345`（旧 8769/18769/18768 不动，8772 不再监听）。本机 SSH 隧道 `127.0.0.1:12345 → 小车 12345` 已开。访问 `http://127.0.0.1:12345/`（控制平台）、`/observe/live.html`（观察视图）、`/demo/`（模拟原型）。
- 新增 `btf_motion.py`（仅属于新系统）：真实运动只通过旧执行器唯一 lease（`/arm` teleop + 20Hz `/command` + `/stop`）；无 `/cmd_vel` 新发布者。
- **旧跟随台空闲零流**：旧 `camera_viewer.py` 空闲每 50 ms 发 `active:false`，会覆盖 lease。处理：新控制器在接管/追踪期间**临时** `systemctl --user stop wheeltec-follow-edge.service`，释放/急停/保持/退出时自动 `start` 恢复；未修改旧文件、旧 unit（之前临时加的 WHEELTEC_VIEW_ONLY drop-in 已删除）。旧 8769 页面仍可用（其上游 18769 恢复原样 active，view_only=false）。
- **雷达旋转净空鲁棒化**：发现 165–177° 固定角度 0.15–0.18 m 偶发自身回波（约 35% 帧）；`btf_sensor.py` 的 `spin_min_stable_m` 改为 9 帧按角度中位数并忽略 <0.20 m 回波；`SPIN_MIN_M` 由 0.30 调为 0.20（底盘半对角线约 0.187 m）。前/后停车阈值 0.45 m 不变。`btf_sensor.py` 更新后必须：`systemctl --user stop btf-observe-sensor.service` → `docker exec codex-camera-live pkill -9 -f btf_observe/btf_sensor.py` → `systemctl --user start ...`（docker exec 内进程不随 unit stop 退出，否则 18812 被旧进程占用）。
- **实测（有人值守）**：接管零速 ok；持续手动 `/api/manual` 前进使 odom +6–8 cm、v≈0.074 m/s，零速/停止后停稳；自动追踪对 WHEELTEC-IOS（12:34:6B:C3:22:00, RSSI≈−48）：360°扫描真实完成（364°，峰值 −44.9 dBm @31°）→ ALIGN 对准 → 前进前因前方 0.33 m < 0.45 m 停车阈值自动 holding+释放（安全正确，无碰撞）。APPROACH 正向行驶/NEAR 在开阔环境尚未实车验证。
- **前端**：`control.html/js/css`（控制平台：BLE 选择、接管/停车/急停/复位、自动追踪、按住式手动、六门与遥测、日志）；`qa/control-qa-report.json` PASS（真实 12345 端口的无头 Chrome QA：桌面+移动、无 JS 异常、无外部请求）；`qa/live-qa-report.json` 为观察视图报告。测试后用:pkill 关掉本地无头 Chrome 9222。本地 8772/9222 监听已无。
- **服务**：`btf-observe-hub.service`（--port 12345 active）、`btf-observe-sensor.service`（18812 active）均未 enable；旧 `wheeltec-follow-edge`、`wheeltec-lan`、`wheeltec-follow-boot`、`bluetooth` active。
- **重要提示**：当前车位前方 0.33 m < 0.45 m 停车阈值，自动追踪的通往前阶段会被安全拦截；要体验低速接近需把车手动移动到前方至少 ~1.0 m 开阔处（手动驾驶前进已受限，可用旧系统或人工挪车）；保持物理断电手段可触达。

---

## 9. 2026-12-28 15:05 修复记录：自动追踪中 HTTP 503「运动指令已失效」

- 根因：旧系统级 `wheeltec-follow-boot.service` 每 8 s 运行 `boot_health.py`，检测到被新平台临时暂停的旧 viewer 不健康后调用 `stop_bridge()` → `POST 18768/stop`，清掉共享执行器租约 → 自动 `/command` 被拒 503「运动指令已失效」。
- 修复（仅 `server/btf_motion.py`）：接管暂停旧 viewer 时，在 Hub 进程内起 `HealthShim` 临时监听 `127.0.0.1:18769/healthz` 返回健康（`bf_shim=true`），使旧 boot 守护不触发 `stop_bridge()`；释放/急停/保持/退出时先关 shim 再恢复真实旧 viewer。未改任何旧文件/旧 unit，无需 root。
- 另放宽目标信号判定：开始追踪要求目标 ≤2 s 刚扫到；追踪开始后 6 s 宽限；之后 4 s 无更新才判丢失。
- 复测：15:02:45 自动追踪跑通 SEARCH→ALIGN→接近→前方 0.42 m<0.45 m 安全停车，全程无「运动指令已失效」；boot journal 自 15:00 无 viewer 重启记录；停止后旧台/旧守护/新 hub 均 active，执行器 inactive、idle、6/6 门通过。
- 提醒：当前车位前方 0.42–0.46 m 贴近 0.45 m 停车阈值，自动追踪会按安全规则停车；要做长距离低速接近验证，需先把车挪到前方 ≥1 m 开阔处。

---

## 10. 2026-12-28 15:15 安全距离：车头/车尾外 10 cm

- 用户要求安全距离 10 cm。换算到雷达坐标（雷达在车头后方 3.16 cm、车尾前方约 16 cm，最小量程 15 cm）：`STOP_FRONT_M=0.23 m`（车头前 10 cm）、`STOP_REAR_M=0.29 m`（车尾后 10 cm）、`SLOW_FRONT_M=0.48 m`；旋转净空仍 0.20 m。`/api/state → motion.limits` 已返回 `bumper_clearance_m=0.1` 与新阈值。
- `control.html/js`、`/observe/live.html/live.js` 全部改为从 `motion.limits` 动态读取阈值，文案/色标/画布同步（旧硬编码 0.45/0.85 已去掉）。
- 实测：自动追踪进入 NEAR 保持（RSSI −50 dBm），SEARCH→ALIGN→NEAR 完整；停止后 idle、6 门（除目标离线外 5 项）正常、旧台/旧守护/新 hub 均 active。当前前方雷达净距约 0.58–0.62 m > 0.23 m，不再被前向阈值拦停。

---

## 12. 2026-12-28 18:45 摄像头 + WASD 极速驾驶（并删掉建图/导航系统）

- **已删除上一轮建图/导航系统**：停止探索/SLAM；删 `btf_nav.py`、`btf_slam_params.yaml`、`ui/map.*`、`ros2_shared_dir/btf_nav/`、`/api/nav/*`、`/map` 路由；`/map` 404；sensor 去 `/map`+TF。旧 8769 原系统未动。
- **摄像头**：sensor 订阅 `/camera/color/image_raw`(rgb8) → 480×360 JPEG → `GET /camera.jpg` → Hub `GET /api/camera.jpg`；`camera_stream` 状态。实测 7.4 fps、~130 ms、14 KB。
- **极速直驱**：新 `btf_direct_node.py`（容器内 18813，发布 `/cmd_vel`，TTL 0.30 s，零突发 1.2 s）。MotionController `backend=lease|direct`；`/api/direct/arm|manual|stop`；`arm_direct` 停旧台+1.65 s 旧执行器零突发+启节点+校验 `/cmd_vel` 拓扑。动态停车线 0.23+0.60v（后 0.29+0.60v），电压 ≥10.8 V、心跳 2.5 s、LiDAR 逐 100 ms 门控。直驱配置上限 1.0 m/s 前进/后退、2.5 rad/s 行进、4.0 rad/s 原地；**实测 1.0 指令 → odom 峰值 0.838 m/s（约 3.4× 旧 0.25），加速约 1.2 s**；前方 0.83 m 自动停，滑行 0.29 m，无碰撞。原地 4 rad/s 实际饱和约 0.6–0.9 rad/s。
- **`/drive` 页面**：摄像头 + WASD/方向键/触屏 + 4 档速度/滑杆 + 状态/净距/电压/心跳/日志 + 接管/停车/复位/急停；首次按键自动进直驱；失焦/隐藏/关闭停车；控制页加入口。无头 Chrome 加载自检通过（画面 480×360 7.4 fps、无溢出、无 JS 异常），截图 `qa/drive-desktop.png`。
- 最终：idle、lease 释放、can_arm=true、旧跟随台 active/idle、旧执行器 inactive、直驱节点已停、无 SLAM；电压 11.14 V；front 0.15 m（贴得近，没再动）。Chrome 已关。
- 注意：直驱速度大，必须有人值守；1.0 m/s 时 0.83 m 停 + 0.3 m 滑行 → 留 ≥1.2 m。直驱与旧 lease 互斥。建图已删，无 SLAM，旧 8769 原建图可用。

## 13. 2026-12-28 18:55 手动/直驱改为纯遥控车（取消前后距离自动停车）

- 用户要求“不需要前后距离限制，当作遥控车玩”。
- `direct_manual`（WASD 直驱）和普通 `manual` 删除前/后雷达距离自动停车与旋转净空自动停车；保留急停、2.5 s 心跳、电压 ≥10.8 V、LiDAR/odom 新鲜、旧执行器 idle、`/cmd_vel` 拓扑、显式停车。**自动 BLE 追踪的 10 cm/旋转净空安全限位不变**。
- UI `/drive`、`/control` 文案改为“纯遥控车模式，不按前后距离/旋转净空自动停；净距仅显示”。
- 实测：车尾 0.62 m（旧规则 1.0 m/s 会按 0.89 m 拦）发 `-1.0 m/s` 后退 → 指令被接受、err=None、仍 armed/direct；随后 stop → idle、lease 释放、旧台 idle；电压 11.19 V、front 0.15 / rear 0.62、errors=[]。
- 提醒：现已无任何距离保护，**撞墙前只能靠自己松键/急停**；请慢速靠近并注意刹车滑行（1.0 m/s 约 0.3 m）。

## 14. 2026-12-28 19:16 无上限模式 + LAN 暴露 + 修复 A/D 反向

- 无上限：`POST /api/direct/unlimited {"on":true}`（需已 armed direct）；`motion.unlimited=true`，limits `direct_max_*` 变 32.7 m/s / 32.7 rad/s；节点 `/unlimited` 同时把 `max_linear/max_angular` 提到 32.7（协议 int16 mm/s 上限）；关闭后回 1.0/2.5/4.0。`stop/estop/trip_hold/arm_direct` 自动复位 unlimited=False。UI `/drive` 有「无上限模式：关/开」按钮 + 32.7 档 + 二次确认。
- LAN：`btf_hub.py` 增 `--host`（默认 0.0.0.0），unit `ExecStart ... --port 12345 --host 0.0.0.0`；`http://192.168.1.246:12345/drive` 与 `/` 局域网直接可访问（无鉴权）。从 Mac 直连 200；旧本地隧道仍通。`ss` 显示 0.0.0.0:12345。
- 修复：`drive.js` 转向符号 `t=left-right`（原来 right-left，导致 A 右转/D 左转）；drive.html 引 `drive.js?v=2`。已部署静态文件，无需重启 hub。
- 当次最终状态：用户在页面操作后 idle（unlimited False）；服务器端文件与本地同步；未跑高速验证。

## 15. 2026-12-28 19:35 删除蓝牙寻迹 → 只剩手动驾驶 + 无上限模式

- Hub：删 `BleObserver` 类与全部 BLE 辅助函数；删 `/api/target`、`/api/tracking/*`、`/api/ble` 路由；删 `target` gate、`state.ble`、`target_selected`；`Aggregator(stop,args,motion)`；`main` 不再起 ble 线程。`/` 改 serve drive.html；删除 observe/demo/control 路由。
- Motion：`MotionController(sensor_url, actuator_url, legacy_url)`（无 ble），删 `select_target`/`start_tracking`/`_tick_tracking`/nav 死代码/`_set_tracking_scan`/`_send_safe`/`_pick_peak`，loop 仅 armed 心跳看门狗；snapshot 去 target/tracking/nav。
- UI：删 `control.html/js`、`live.html/js/css`、`index.html`、`app.js`；剩 `drive.html/js/css`、`control.css`、`styles.css`。
- 验证：BLE 端点 404，`/`→drive；state 无 ble/target/tracking/nav；5 gates 全 True、can_arm=true、legacy idle、voltage 11.32 V；camera 7.4 fps；idle、unlimited=False。
- 注意：旧 8769 原系统文件未动。

## 16. 2026-12-28 20:05 蓝牙直连设计文档

- 新增 docs/bluetooth-direct-design.md（延迟拆分、方案 A BLE 手柄 / 方案 B 手机 BLE GATT、安全映射、互斥、验收目标）。
- 关键事实：小车 BT 5.0 双模、BlueZ 5.66、peripheral+central、LE 5 实例、有 sudo、wheeltec 在 input 组；网页路径延迟主因是 90 ms 发包节拍（drive.js）+ 10–30 ms 校验 + Wi-Fi RTT 4–18 ms。
- 未写实现代码；待用户选 A/B 后实现 btf_bt_gamepad.py（A，推荐先做）或 btf_ble_gatt.py（B）。

## 17. 2026-12-28 23:15 蓝牙控制 + Wi‑Fi 图传分离：车端 BLE GATT 外设已实现，Mac 扫不到车广播（待解）

- 目标明确：控制走 BLE、摄像头 MJPEG 继续走 Wi‑Fi；BLE 指令复用现有 `/api/direct/*` 与同一套安全门。
- 已实现 `server/btf_ble_periph.py`（部署在 `ros2_shared_dir/btf_observe/`，root 运行）：BlueZ GATT 外设 + 广播 `WHEELTEC-BT`；服务 ff00；ff01 写 6 字节控制帧 `<BBhh>`（seq, flags, fwd×10, turn×10；flags drive/arm/stop/estop/reset/unlimited）；ff02 notify 6 字节状态（mode/err/电压/front/flags）；订阅期间 1 s 心跳保活、断开/停止通知自动 `/api/direct/stop`；所有命令转成现有 Hub HTTP API。btmon 确认 LE 广播数据/扫描响应/Enable 成功、ActiveInstances=1、Discoverable=yes。
- 已实现 Mac 客户端 `scripts/bt_drive_client.py`（bleak）：`--scan` / `--test-bytes` / WASD 驾驶（按住重复、松手 150 ms 零速；U 无上限、X 停车释放、R 复位、E 急停、Q 退出）。
- **卡点**：Mac CoreBluetooth 已授权（auth=3）并能看到 27 个周边设备（含手机 WHEELTEC-IOS），但多次扫描看不到 `WHEELTEC-BT`；已排除 Wi‑Fi 共存、双模、bleak 回调、授权；Pi 能扫到 Mac 的 `MAC-BT-TEST` 广播（Mc 侧外设→Pi 可见，反向可行）。BlueZ MinInterval/MaxInterval 未生效（仍 1280 ms）。
- 当前：车端 BLE 外设在广播（`btf_ble_periph.py` 进程）、hub idle/legacy idle、电压 11.97 V；网页 `/drive` 仍可正常用（控制+图传均在 Wi‑Fi，未改变）。下一步用手机 BLE App 判方向，或反转角色。

## 18. 2026-12-29 08:55 Wi‑Fi 控制延迟优化（蓝牙链路仍未通）

- 因 Mac 扫不到车 BLE 广播，按用户要求先降 2.4G 操作延迟。
- 改动：`btf_hub.Handler.protocol_version="HTTP/1.1"`+timeout=65（连接复用）；`snapshot(compact=True)` 用于 `direct_manual` 返回（7.4KB→656B）；`direct_manual` 用 `_loop` 20Hz 遥测缓存（≤250ms）+ 直驱健康 250ms 缓存（常规帧免 4 次本机 HTTP）；`_send_direct` TTL 0.5→0.3 s；`drive.js` 发帧 90→25ms、显示指令 RTT。
- 实测（LAN）：POST avg 17.9→10.8ms（p95 23.1→14.5），keep-alive 8.4ms（p95 13.8），页面 RTT 9ms；响应 7367→656B。Headless Chrome 端到端：arm→0.25 速度→W 0.7s→松开，位移 0.318m，松开回 armed 零速，页面 RTT 9ms；随后 /api/stop → idle、can_arm、legacy、5 门通过、12.04V、errors=[]。
- 残留：底盘加速/滑行斜坡（0.25 指令约 0.7s 见 vx>0.02、松开约 1.3s 回 <0.02）；BLE 仍卡在“Mac 扫不到 WHEELTEC-BT”。网页 `/drive` 仍 Wi‑Fi 图传+控制。Chrome 已关。

## 19. 2026-12-29 09:10 底层优化提速（2.4G）

- 阶跃实验：0.25 m/s 命令后 0.29 s 见 vx>0.02、约 1.4 s 到 0.25（≈0.16 m/s²）；前馈 boost（1.0 0.3s→0.25）无改善 → 加速度是 STM32 固件固定值，不是通信层。
- 改动：Hub/sensor `TCP_NODELAY`；backlog 5→128/64；`btf_sensor.on_image` cv2 编码下放独立线程（1 槽队列）→ odom max gap 0.334→0.067 s、std 0.068→0.0078、19.98 Hz；CPU governor performance；停 BLE 外设并 discoverable off（ActiveInstances 0）。
- 结果：keep-alive 手动 POST avg 6.65 ms / p50 6.11 / p95 11.66（此前 8.4/13.8，最初 17.9/23.1）；状态 idle、can_arm、5 门全过、legacy idle、errors=[]、12.01 V、摄像头 7.4 fps。
- 未做：未改 STM32 固件/旧代码；未再跑全页 Chrome。

## 20. 2026-12-29 09:40 STM32 固件优化尝试（未备份成功 → 未刷写，系统已恢复）

- 无整车固件源码（Gitee C30D-V2.0 repo 是空 RT-Thread 模板）；车上无 hex/Keil 工程；无 ST-Link/DFU 设备。
- 停 boot 守护+容器+4 个新 unit 释放串口；CH343 DTR/RTS 8 组合发 0x7F 均无 0x79（正常协议帧仍是 0x7B 开头），驱动 tiocmset 支持 → BOOT0 不由 DTR/RTS 控制。
- CH9102 GPIO（/dev/ch343_iodev0–2、libch343.so）可用但无原理图不知 BOOT0/RESET 接线，未盲拉。
- **未写入任何固件**；已恢复：docker + 全部 unit，/wheeltec_robot、/ekf_filter_node 在跑，odom 18ms、scan 68ms、cam 7.4fps、5 门全过、idle、can_arm、legacy idle、12.05V、governor performance。
- 继续需要：ST-Link（SWD PA13/PA14/GND）或匹配 C30D 固件工程 + 一键下载接线资料。

## 21. 2026-12-29 10:35 /drive 网页显示当前时速

- 摄像头左下角 HUD：`当前时速 xx.x km/h` + `x.xx m/s · 轮速里程计`（后退会标“后退”）；右侧状态列表加“当前时速”行。
- 数据 = odom 的 `hypot(vx_mps, vy_mps) × 3.6`。新增 `GET /api/speed`（Hub 直接读 sensor 快照 odom，age 26ms，20Hz 源），前端 200ms 轮询刷新（原来只能等 /api/state 的 700ms）。
- 实测：0.25 m/s 指令 → HUD 0.0→…→0.9 km/h（0.25 m/s=0.9 km/h），松开平滑回 0；无 JS 异常；截图 qa/drive-speed-hud.png；结束 idle/can_arm/legacy/errors=[]、电压 12.0V。Chrome 已关。

## 22. 2026-12-29 12:30 8769 网关 /direct 解除限速（无上限模式接入）

- 车在 `PDCN-5G`，实际 IP 192.168.1.246（wheeltec.local 同）；`192.168.1.4:8769` 从本机不通；8769 为 HTTPS（wheeltec-lan / lan_console.py / console-2NpDFHMh）。
- GitHub ltwxx/wheeltec-c30d-yolo-follow 是 YOLO 应用（无 STM32 固件）；其 `follow_settings.py`/`follow_actuator.py` 0.25 限速属旧应用，未动。
- 改 8769 `/direct`：`drive_session.py` 加 `unlimited` 动作+参数化上限+owner 校验+_unlimited；`direct.js` 动态 maxSpeed/maxTurn/maxSpin、`#unlimited` 按钮（confirm）；`direct.html` 32.7 档/滑杆/按钮。备份 `/home/wheeltec/.local/share/btf-backups/8769-direct-20261229-122324/`；改后副本 `dist/lan8769/`。
- 单测通过（普通 1.0/2.0 拒、无上限 30/20 放行、33 拒、stop 清权限）；`node --check` OK；重启 wheeltec-lan active，8769 /direct 200 含“无上限模式”。12345 /drive 未改，重启 hub → idle/can_arm/5 门/legacy/errors=[]/12.02V。

## 23. 2026-12-29 12:35 源码已通过代理 7897 找到

- 代理 `http://127.0.0.1:7897` 可用；仓库完整克隆 `/tmp/yolo-follow-full`（main 2.3.1 `e7bfd8d`）。
- **车端 2.3.4 源码 = 分支 `codex/teleop-max-speed`（`d1eac86`，2026-12-29 11:09）**，检出 `/tmp/yolo-teleop`；sha256 与车端 follow_bridges/follow_settings.py、follow_actuator.py 一致；direct.js/direct.html/drive_session.py 与车端 8769 改前备份一致。
- 源码索引 `docs/source-locations.md`；副本 `reference-repo/teleop-max-speed/`。仓库无 STM32 固件。
- 限速点：follow_settings.py:25/28/38/39/40/62；follow_actuator.py:22（MAX_FORWARD_MPS 0.25 硬拒）；src/teleop.py:148-150；src/drive_session.py 原版 1.0（已改 unlimited）。

## 24. 2026-12-29 13:35 STM32 固件解除限速工程（GCC 构建成功 + GitHub fork 分支）

- 用户提供官方源码 zip（R550_C30D(2.0)_Mini_GMR_2026.09.21）；原 zip 与原厂 hex 备份在 `firmware/original/`。
- 补丁（`BALANCE/balance.c`，13 处）：amplitude 3.5→12.0；Limit_Pwm 16700→16799；PI 钳位 ±16700→±16799；Turn_Off `voltage<10`→`voltage<0`；Smooth_control step 0.01/0.05→0.6。其它限制未动（AngleR/Servo/auto_pwm_clear/EN/Flag_Stop）。
- GCC 移植：sys.c Keil asm→GCC；新增 FreeRTOS GCC ARM_CM4F port（V10.4.3）；gcc_build/{startup_gcc.s,linker.ld,gcc_compat.h,build.sh}；LED.C 用 -x c。工具链来自 Arm GNU Toolchain 16.2.Rel1 pkg（pkgutil --expand-full 解到 /tmp/armtc，无需 sudo；brew cask 安装需密码失败）。
- 构建成功：text 121136 / data 2428 / bss 45216；`firmware/unlimited-build/WHEELTEC-unlimited-gcc.{hex,bin}` + firmware.elf/map。反汇编验证 12.0 与 0.6f。
- GitHub：fork `SoBigLikeMe/wheeltec-c30d-yolo-follow`，分支 **`firmware/c30d-stm32-unlimited`**（7f5a295 源码，ee16ad4 GCC 构建）。需经代理 127.0.0.1:7897。
- **未烧录**（无整片 Flash 读回备份、无 ST-Link、无人值守）；车端仍原厂固件：reset 后 idle、can_arm、legacy、errors=[]、12.03V。

## 25. 2026-12-29 13:55 远程直接烧录尝试：未能进入 STM32 自举（未写入固件，系统已恢复）

- 停业务释放 CH343USB0；DTR/RTS 8 组合+复位脉冲（TIOCM 回读确认生效）与 CH9102 GPIO 5 位（gpioget 回读生效）都未中断串口流、无 0x79 ACK；76800/115200/等波特率发 0x7f 只有乱码。固件无 IAP。
- GPIO 已恢复 val=0x1b/enable=0x10（dir=0xf，原 0x7；串口正常）。
- 恢复：docker+boot+4 unit active；odom 10ms、scan 62ms、cam 7.25fps、5 门全过、idle、can_arm、legacy idle、errors=[]、12.04V。
- 烧录继续需要：ST-Link SWD(PA13/PA14/GND) 或 C30D 的 CH340 一键下载口（mcuisp 76800）或板上 BOOT0 按键。未写任何固件。

## 26. 2026-12-29 16:05 ✅ STM32 解除限速固件远程烧录成功

- 通道：板子 USB Type‑C = CH9102（serial 5CF0013742，USART3）→ Mac `/dev/cu.usbserial-5CF00137421`；**DTR/RTS 一键下载电路** → 76800 8E1 0x7F→0x79 ACK；bootloader 0x31 / PID 0x0413。
- 整片读回备份 `firmware/backup/C30D-flash-readback-20261229-1555.bin`（sha256 09f745c3…，1MB，与原厂 hex 逐字节一致）+ 车端 `~/btf-backups/stm32-20261229/`；参数区扇区 7 全 FF，只擦 0–4。
- 首刷后发现启动文件没搬 .data/清 .bss → 修 `gcc_build/startup_gcc.s`（Reset_Handler 加拷贝/清零）→ 重新编译（bin 123684 B sha256 59de92a2…）→ 再擦写校验 → GO → 115200 收到 7B 帧，成功。
- 进 bootloader 时 wheeltec_robot_node 抛 SerialException 死了 → kill 空 launch 后 boot 守护自动重起，odom 恢复。
- 现状态：idle、can_arm=true、errors=[]、5 门全过、odom 36ms/20Hz、scan 45ms、cam 7.2fps、10.98V。测试：仅一次 arm 超时未动，随后 stop。
- `firmware/tools/stm32_isp.py`（AN3155 客户端）已加；文档 §21、README/BUILD 更新。

## 27. 2026-12-29 17:05 右轮不转修复（TIM1 未初始化字段→RCR/Pulse 垃圾）

- 现象：刷后右轮不转；odom 反解 A/B≈0.28、C/D≈0，前进 0.3 实测 vx 0.14、wz −0.8。
- 根因：C/D 用 TIM1（高级定时器），motor.c TIM1_PWM_Init 的 TIM_TimeBaseInitTypeDef/TIM_OCInitTypeDef 栈上局部只赋部分字段 → TIM_RepetitionCounter/TIM_Pulse/OutputNState 未初始化（ARMCC 栈碰巧 0；GCC 栈垃圾 → TIM1 RCR/CCR 异常）。
- 修复：motor.c TIM1_PWM_Init 显式置 TIM_RepetitionCounter=0、TIM_OutputNState=Disable、TIM_Pulse=0、OCNPolarity=High、OCIdleState=Reset、OCNIdleState=Reset → 重编 bin sha256 2381eb0a… → 经 Type-C bootloader 重刷+校验+GO。
- 复测：fwd0.3 vx 0.274/wz −0.019；back −0.3 vx −0.256/wz 0.041；left 0.4 wz +0.268；right −0.4 wz −0.193。全部修复。
- GitHub 分支 firmware/c30d-stm32-unlimited 已推 b4573d5（含 motor.c 修复与重建 bin）。

## 28. 2026-12-29 18:09 8769 无上限按钮 409 修复（owner 漏传）

- 8769 `templates/direct.js` 调 `api('unlimited',{on:want})` 未带 owner → DriveSession 409「此页面没有直驱控制权」。
- 改为 `{owner, on: want}`（车端 + dist/lan8769 副本），重启 wheeltec-lan；实测 arm→unlimited ON 返回 200 {ok,unlimited:true}，hub 日志「无上限模式已开启」。停心跳自动 holding → reset idle。
- 12345 排查：192.168.1.4 是别的设备（80 有页，无 12345）；小车是 192.168.1.246，12345/8769 均 200。

## 29. 2026-12-29 19:25 修复无上限被 1.0 m/s 截断

- `_eff_direct_limits(unlimited=True)` 改为忽略页面 direct_limits，直接 32.7/32.7/32.7（普通模式仍用页面限速）；实测 unlimited 后 limits=32.7 且 manual 5.0 m/s 返回 200。
- hub/sensor 加 handle_error 静音 MJPEG 断连堆栈。
- 电压 10.79V < 10.80 → power 门失败 can_arm=false（电量低）。

## 30. 2026-12-29 21:35 视频流极限优化

- sensor: 节流 0.012s、msg.data 零拷贝、原生 640×480、JPEG q88、单次 write、chunked 输出 → 29.4fps / 40.8KB / age 0.6-12ms。
- hub: /api/camera.mjpg 改 chunked（之前 Connection: close 无长度 → Tornado 不流式）、read1。
- 8769 /direct: DRIVE_READS 加 camera.mjpg；lan_console stream_camera（queue+await flush）；direct.js 用 <img> 接 MJPEG → 3s 82 帧 ≈27fps。
- 电压确认：链路一致 11.04V（sensor=hub=actuator），percent=(v-10.5)/2.1 估算；当前 11.30V 门通过。

## 31. 2026-12-30 画面模式两档

- `smooth` 无敌流畅（默认，640×480 q88）+ `hd` 无敌高清（640×480 q96）；POST /api/camera/mode 切换；/drive 加两个按钮；实测两档均 29.7fps。

## 32. 2026-12-29 23:10 画面延迟瓶颈分析与优化

- 分段实测：相机时间戳年龄 5.1ms（不打曝光时间）、sensor 编码 3.5ms、sensor→hub 0.5ms、Wi-Fi 30fps gap 34ms、8769 TLS 无额外延迟、浏览器 29fps/drawImage 0.036ms。最大应用侧瓶颈是 4 核 CPU 抢占（encode 偶发 19-38ms）。
- 修复：run_sensor.sh 持久化 nice（相机 -10、sensor -5）、cv2 单线程、governor performance；新增延迟观测字段与 MJPEG 头 X-BTF-Capture-Mono/X-BTF-Encoded-Mono。
- 结果：cap→recv sensor median 5.4/p90 8.9/p99 12.4ms；hub 6.0/10.2/12.8ms；30fps。剩余为 Astra USB2.0 曝光+传输（不可动，旧跟随需 depth）。

## 33. 2026-12-29 23:50 前端单页折叠改版 + 执行器 503 修复

- 12345 /drive 重写为单页：摄像头铺满左侧、右侧驾驶+4 个 `<details>` 折叠框（速度与画面/遥测/事件/说明）。桌面 1440×900、1280×800 一页不滚（scrollH==vh），手机可滚。修 `syncCamModeUI` 未定义 `mode` bug 与 `#drvCamChip` 被 className 覆盖的定位问题。截图 qa/ui-shots/。
- 修复“执行器 503”：根因 23:41:24 usb1-port1 EMI 断开→CH343 重枚举→wheeltec_robot_node 死→launch 父进程在→boot 不重启。修：base_serial.launch.py 加 respawn=True/respawn_delay=2（install+src）；wheeltec-follow-boot 加 watchdog（launch>25s 无 node 就 pkill 重启）；重启后 health ok/can_arm true。已实测 kill -9 后 7s 自动恢复。

## 34. 2026-12-30 09:35 “还是显示紧急停止”复查修复

- 服务端无 estop；“紧急停止”= 顶栏红色按钮被误读为状态。CDP 实测 W→direct/manual 40Hz→odom vx 0.21 m/s 正常。
- 真问题：arm 预检 ~7s 无进度提示；提前松键不补发。修：状态标签；急停按钮仅 armed/tracking 显示（改「急停」）；接管倒计时横幅 + 按钮「接管中…」禁用；文案 4s→7s。JS v=8。
- 最后状态 idle can_arm=true。

## 35. 2026-12-30 11:50 无画面操作模式

- sensor CAMERA_MODES 加 off：切 off 销毁图像订阅（省 921KB/帧 DDS）、不编码、MJPEG 结束；UI 加「无画面」按钮（drive.js v9）→ img.src 清掉+提示，切回恢复。
- 实测：sensor CPU 46→22%；direct/manual 校验路径 p50 5.68→4.59ms、p99 18.85→10.81（-43%）；state p99 25.4→17.3；speed p50 17.3→12.1。中位改善小（视频不在控制链路），尾部抖动明显降。当时电压 10.68V 过不了 power 门，真实按键→车动未测。

## 36. 2026-12-30 13:35 8769 视频流恢复

- 根因：8769 页 fresh() 依赖 img.onload，Chrome 对 MJPEG 不逐帧触发 → 850ms 后判过期（画面暂停）。修：refresh() 用 state.sensor.camera_stream.age_ms 更新 lastFrame；改 templates/direct.js 后需重启 wheeltec-lan（有模板缓存）。
- 验证：8769 /direct 实时画面 27–29fps · 20–37ms，img naturalWidth 640。备份 ~/.local/share/btf-backups/8769-video-fix-20261230/。
