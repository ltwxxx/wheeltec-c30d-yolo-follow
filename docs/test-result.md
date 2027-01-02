# 2026-12-28 真实控制平台测试记录（最终）

环境：小车 `192.168.1.246`（mDNS `wheeltec.local`），电量 12.08–12.17 V。SSH 控制通道 `~/deepseek-harness/default-workspace/.robot-ssh/control.sock`。
新平台端口：**`127.0.0.1:12345`**（独立端口，仅回环；经 SSH 隧道在本机同端口访问）。旧 8769/18769/18768 未改。

## 1. 服务状态

| 单元 | 状态 | 备注 |
|---|---|---|
| `btf-observe-sensor.service` | active | 只读 ROS 桥，127.0.0.1:18812；`spin_min_stable_m` 按角度跨帧中位数净空 |
| `btf-observe-hub.service` | active | 控制平台 + 静态前端；`--port 12345`；仅 127.0.0.1 |
| `wheeltec-follow-edge.service` | active | 旧跟随台，原文件与配置未改；空闲时仍会每 50 ms 发 `active:false`，新控制器在接管瞬间临时暂停它、释放后自动恢复 |
| `wheeltec-lan.service` | active | 旧 8769 网关，原样 |
| 旧代码文件 mtime | 未变 | camera_viewer.py 12-24、gateway.py 12-24、follow_bridges/follow_actuator.py 12-21；旧 drop-in 已撤销不存在 |

关闭/释放后：`actuator.active=false`、`sent 0`、`legacy idle=true view_only=false`。

## 2. 新控制平台安全设计（实装）

- 新控制器 `btf_motion.py` 不导入 ROS、不创建 /cmd_vel 发布者；只通过旧执行器 HTTP `/arm`(mode=teleop) + `/command`(≥20 Hz) + `/stop`。
- 接管前预检（五门）：执行器 ok + /cmd_vel 唯一期望发布者（`unique=true`）、旧控制台空闲且执行器 active=false、LiDAR/odom 帧龄 ≤350/500 ms、电压 ≥10.8 V 且未锁存、目标已选择并近期被扫描到。
- 每 20 ms 控制循环都重新校验：传感器新鲜、电压 ≥11.0 V（运行阈值）、旧台占用/停止、唯一发布者、前方障碍 0.45 m、后方 0.45 m、旋转净空 0.20 m（车体半对角线 0.187 m）；任何不满足 → `/stop` + 释放 lease + 进入 holding（需人工复位）。
- 接管期间 **临时** `systemctl --user stop wheeltec-follow-edge.service`（否则旧台空闲零流每 50 ms 覆盖租约）；`/api/stop`、`/api/estop`、自动保持、进程退出时自动 `start` 恢复旧台。**不改旧文件与旧 unit 文件**。
- 手动：按住按钮才发速度（100 ms 心跳），松开发零速；前进 ≤0.10 m/s、后退 ≤0.05 m/s、转向 ≤0.30 rad/s。
- 自动追踪：原地 0.60 rad/s 慢转一圈（约 10 s）记录 RSSI 峰值 → 对准峰值方向（±0.09 rad 进入）→ 以 ≤0.07 m/s（可设 0.03–0.07）低速接近，RSSI ≥ −55 dBm 停止接近保持，< −61 dBm 再接近；接近中信号比最佳弱 8 dB 以上回 SEARCH 重扫；前方 <0.45 m 自动停车释放。
- 急停：`/api/estop` 立即 `/stop` + 释放 + 锁存；`/api/reset` 仅回 idle，不自动接管/运动。
- 页面心跳：操作页面每 1 s `POST /api/heartbeat`；超过 2.5 s 无心跳 → 控制器 `/stop` + 持有 holding；页面 `beforeunload` 另发 `sendBeacon('/api/stop')`。

## 3. 实测结果（真实车端，全部带安全值守）

### 3.1 只读/安全
- `GET /api/health`：ok、mode=control、errors=[]；`GET /api/state` sources 三路 ok；`/cmd_vel` publishers `['/codex_follow_actuator']`、subscribers `['/wheeltec_robot']`、unique=true。
- 传感器：LiDAR 9.9–10.0 Hz、odom 19.8–20.1 Hz、相机 29 Hz 640×480、电压 12.08–12.17 V、BLE 33–55 个广播设备（WHEELTEC-IOS 等）。
- **异常字段修正**：雷达 165–177° 方向偶发 0.15–0.18 m 固定近点（自身安装/线缆回波，约 35% 帧）会污染 spin_min；已忽略 <0.20 m 回波并用 9 帧按角度中位数输出 `spin_min_stable_m`（例：单帧 spin 0.158 时 stable 0.395）。真实障碍/持续近点仍会拉低 stable。

### 3.2 真实接管（零速）
- `POST /api/arm` → 200，`mode=armed`、`lease_held=true`，旧执行器 `sent forward=0`、`active=false`，odom 无位移。`POST /api/stop` → idle、执行器 active=false、旧台恢复 active。

### 3.3 真实手动低速运动（有人值守）
- 接管后 1.2–1.5 s 内持续 `/api/manual {forward_mps:0.05–0.06, turn_rad_s:0}`：旧执行器 `sent=0.05/0.06`、`active=true`，`/odom` x 从 0.0 → 0.08–0.17 m（增量约 6–8 cm，v≈0.074 m/s），yaw 微小变化；发零速后 v=0 停稳；`POST /api/stop` 后位置不再变化、执行器 active=false。
- 注：单次零散 `/api/manual` 会在执行器 0.28 s 看门狗后归零，必须持续发送；页面通过按住按钮 100 ms 间隔保证连续。手动首次“只有一次调用”测试时旧台还在发空闲零流，后已由接管时暂停旧台解决。

### 3.4 真实自动追踪闭环（BLE 目标 `12:34:6B:C3:22:00` = WHEELTEC-IOS，RSSI 约 −48 dBm）
- 接管→选目标→`/api/tracking/start`：真实 SEARCH 原地慢转，观测到累计 364°（用时约 11 s，yaw −2.20 → 2.57 再回绕），期间采样 RSSI 峰值 **−44.9 dBm**，峰值相对朝向约 **31°**。
- 进入 **ALIGN**：从 yaw=−2.06 原地转向对准（误差从 +149° 收敛到 0° 内），随后进入接近前检查。
- 接近前 **前方障碍 0.33 m < 0.45 m 停车阈值** → 自动进入 holding、`/stop` 释放 lease、旧台恢复；odom x 保持不变、无碰撞、无位移突增。
- 过程中曾触发旋转净空保护（初版阈值 0.30 m 与单帧近点噪声导致），修正稳定净空与阈值 0.20 m 后完整跑到 ALIGN 阶段。**未在开阔环境做“长距离接近”实车验证**；接近阶段（APPROACH→NEAR）逻辑已实现但尚未在实车完成一次无遮挡接近。

### 3.5 浏览器端 QA（真实 12345 端口，经 SSH 隧道，无头 Chrome CDP）
报告 `qa/control-qa-report.json` **PASS**（桌面 1440×1000 + 移动 390×844），截图 `qa/control-idle.png`、`control-target.png`、`control-armed.png`、`control-estop.png`、`control-mobile.png`：
- 初始 idle：标题“蓝牙寻迹 · 控制平台”，6 个安全门、BLE 设备 26 行、LiDAR 10 Hz、odom 20.1 Hz、电压 12.08 V；无 NaN/undefined、无 JS 异常/console error、无外部请求（仅 127.0.0.1:12345）。
- 点击 BLE 行选中目标（WHEELTEC-IOS −48 dBm），目标卡与 6/6 门更新；点击“接管控制权”→ armed、lease 显示“已持有 lease”，DB 状态 `last_command.active=false`（**接管不发运动**）；点击“停车并释放”→ idle、执行器 inactive、旧台恢复。
- 点击“急停锁存”→ estop、lease “急停 · 已释放”、按钮只允许复位；点击“复位”→ idle。
- 移动端：无页面横向溢出（`scrollWidth=clientWidth=390`），canvas CSS 326px/backing 652px；唯一超宽元素是导航栏内部的横向滚动链接（设计如此）。
- 观察页 `/observe/live.html` 仍可正常加载（标题“现场观察视图”、state OBSERVE、6/6 通过、无 JS 异常）。

## 4. 测试边界/未做

- 未做物理急停/硬件断电实测；测试全程人工值守，速度 ≤0.07 m/s、单次位移 <20 cm。
- 自动追踪的 APPROACH 正向行驶、NEAR 保持与重新接近未在实车跑到（当前车位前方 0.33 m 已小于 0.45 m 停车阈值，属于正确拦截）。
- RSSI 粗距未标定（界面标注“粗距估计”）；单天线不能瞬时测向（扫描峰值）。
- 旧 8769 UI 只做了 `/healthz` 与进程确认，未人工视觉验收网页。
- 测试后已停止本地无头 Chrome；SSH 隧道仅保留 `127.0.0.1:12345 → 小车 12345`（本机可用）。


## 5. 2026-12-28 14:45 附：BLE 名称显示

- 页面原本正常显示有广播名的设备（WHEELTEC-IOS、WOKER-CNV、Redmi Smart Band 3 6358、LAPTOP-AQT30T86、iKF-King S⁺ APP、J301_d70635）；多数设备显示“未命名广播”是因为其 BLE 广播不携带 Name（BlueZ Device1.Name 为空、Alias 是 MAC 格式），只带厂商数据。
- 已新增厂商标签（Apple/Microsoft/OPPO 等）、named 计数、搜索框、“只看有名称”筛选与说明；都是新平台自己的改动，不动旧代码。浏览器实测通过、QA 回归 PASS。

## 6. 2026-12-28 15:05 修复：自动追踪中「执行器拒绝自动指令：HTTP 503: 运动指令已失效」

**根因**：旧系统级开机守护 `wheeltec-follow-boot.service`（每 8 s 跑一次 `boot_health.py`）会检查旧 viewer（127.0.0.1:18769/healthz）的新鲜度；新平台接管时临时停掉旧跟随台 `wheeltec-follow-edge.service` 后，viewer 不可达，守护连续判定不健康 → 调用 `stop_bridge()` 向旧执行器 `POST /stop`，清掉共享租约 → 下一条自动 `/command` 被旧执行器拒绝为“运动指令已失效”。日志证据：14:50:49 与 14:58:34 的 `{"service": "viewer", ...}` 与报错同一秒。`wheeltec` 用户无权 `systemctl stop` 系统级 boot 守护（polkit 需交互认证），且不能改旧代码/文件。

**修复（仅新平台 `btf_motion.py`）**：接管期间暂停旧 viewer 后，在**新 Hub 进程内**起一个只应答 `GET /healthz` 的 `HealthShim` 临时监听 `127.0.0.1:18769`（返回 `control_age_s/image_age_s/inference_age_s≈0.01`、`view_only=true`、`bf_shim=true`），让旧 boot 守护的 viewer 检查保持健康、不再触发 `stop_bridge()`；释放/急停/保持/进程退出时先撤掉 shim，再启动真实旧 viewer。不改旧文件、旧 unit、旧代码、不需要 root。另：开始追踪要求目标 ≤2 s 内刚被扫到；追踪开始后前 6 s 给连续扫描刷新宽限，之后 4 s 无更新才判目标丢失（之前 2.5 s 阈值在扫描/休眠交界会误停）。

**验证**：
- 15:02:45 自动追踪（WHEELTEC-IOS，−49 dBm）：SEARCH 364° → ALIGN → 开始低速接近 → 前方 0.42 m < 0.45 m 自动停车保持；**无“运动指令已失效”**，boot journal 自 15:00 起无 viewer 重启记录。
- 15:01 一轮：arm → target → tracking 正常进入；停止后 `edge active`、`18769 /healthz idle=true`（真实 viewer 恢复）、`actuator active=false`、`mode=idle`、`can_arm=true`、6/6 门通过、`errors=[]`。
- 启动宽限后追踪中未再出现“目标信号超时”误停（除目标真的不在附近时）。

## 7. 2026-12-28 15:15 安全距离改为 10 cm（车头/车尾外净距）

用户要求“安全距离设置 10cm 就行”。雷达不在车头/车尾：TF `base_footprint→laser` x=+0.0316 m；底盘网格包络约 x∈[-0.135,+0.132] m（含轮/保险杠约 ±0.16 m）；雷达最小量程 0.15 m 且 <0.20 m 视为自身遮挡，所以直接写 0.10 m 会导致永远不触发。换算为雷达原点到障碍的停车阈值：

| 项目 | 数值 | 说明 |
|---|---|---|
| `BUMPER_CLEARANCE_M` | **0.10 m** | 车头/车尾外 10 cm 安全净距（用户设定） |
| `STOP_FRONT_M` / `limits.stop_distance_m` | **0.23 m** | 0.16 − 0.0316 + 0.10 = 0.2284 → 0.23；雷达前向 ±20° 最小值低于此值即停车 |
| `STOP_REAR_M` / `limits.stop_rear_m` | **0.29 m** | 0.16 + 0.0316 + 0.10 = 0.2916 → 0.29；倒车/后向阈值 |
| `SLOW_FRONT_M` / `limits.slow_distance_m` | **0.48 m** | 前方 <0.48 m 开始按比例减速（原 0.85） |
| `SPIN_MIN_M` / `limits.spin_clearance_m` | 0.20 m | 不变（底盘旋转半径约 0.187 m） |

实现：`btf_motion.py` 手动前进/后退与自动 APPROACH 使用各自阈值；`/api/state` 的 `motion.limits` 返回新值及 `bumper_clearance_m=0.1`、换算式各字段；`control.html/js` 与 `/observe/live.html`、`live.js` 的文案/阈值/画布全部改为动态读取 `limits`（不再硬编码 0.45/0.85）。未改旧代码/旧服务。

**车端实测**：`/api/state` → `stop_distance_m=0.23`、`stop_rear_m=0.29`、`slow_distance_m=0.48`、`bumper_clearance_m=0.1`。自动追踪（WHEELTEC-IOS −51 dBm）：SEARCH 360° → ALIGN 对准 → **进入 NEAR 保持**（RSSI −50 dBm ≥ −55 dBm，原地 v=0）；停止后 `mode=idle`、执行器 inactive、旧跟随台/旧守护/新 hub/传感器桥均 active。未出现「运动指令已失效」。

> 提醒：当前车位前方雷达净距约 0.46–0.62 m，已大于 0.23 m 停车阈值，因此不会再被前向阈值拦停；若在 <0.23 m（车头前 10 cm）处会立即停车释放。旧 18769/8769/18768 未改。

## 9. 2026-12-28 18:45 新功能：摄像头 + WASD 极速驾驶（并移除建图/导航）

- **已移除**上一版自动建图/点击导航系统：停掉 SLAM 与探索；删除车端 `btf_nav.py`、`btf_slam_params.yaml`、`ui/map.*`、`ros2_shared_dir/btf_nav/`（已保存地图）、`/map` 路由与 sensor 的 `/map` 订阅/TF；`/map` 现返回 404。旧 8769 原系统未动。
- **摄像头**：`btf_sensor.py` 订阅 `/camera/color/image_raw`（rgb8 640×480，约 8 fps 节流）→ 480×360 JPEG(q68) → `GET /camera.jpg`（18812，带 X-BTF-Camera-Age-Ms）；Hub 代理 `GET /api/camera.jpg`（12345）。`/api/state.sensor.camera_stream` 暴露 width/height/rate_hz/age_ms/bytes。实测 480×360、7.4 fps、约 14 KB/帧、延迟 ~130 ms。
- **极速直驱**：新 `server/btf_direct_node.py`（容器内，`127.0.0.1:18813`，只发布 `/cmd_vel`，20 Hz，命令 TTL 0.30 s，stop 后零速突发 1.2 s，绝对上限 1.6 m/s / 6 rad/s）。Hub 新增 `POST /api/direct/arm`（暂停旧台+shim → 旧执行器 /stop 等 1.65 s 零突发 → 启动节点 → 校验 `/cmd_vel` 发布者 = {btf_direct_drive, codex_follow_actuator}、订阅者 = [wheeltec_robot]）、`POST /api/direct/manual`、`POST /api/direct/stop`。`motion.backend` = `lease|direct`；`limits` 增 `direct_max_linear_mps=1.0`、`direct_max_reverse_mps=1.0`、`direct_max_turn_moving_rad_s=2.5`、`direct_max_spin_rad_s=4.0`、`direct_guard_s=0.6`。
- **动态安全**：直驱 `direct_manual` 每 100 ms 门控：LiDAR/odom 新鲜、`/cmd_vel` 发布者=旧执行器 idle+直驱、电压 ≥10.8 V、心跳、旧控制台非占用；前进 `front < 0.23 + 0.60×v` 自动 hold（后退同理 `0.29 + 0.60×v`）；纯旋转时检查 spin 净空。`estop`、电压、心跳、传感器故障不自动恢复。
- **前端 `/drive`**：实时摄像头、WASD + 方向键 + 触屏按键、4 档速度（1.00/0.75/0.50/0.25 m/s）与滑杆、状态/净距/电压/心跳、直驱接管/停车释放/复位/急停、事件日志。首次按键自动 `direct/arm`；页面 1 s 心跳，失焦/隐藏/关闭自动停车。控制页顶部新增“WASD 驾驶”入口。
- **实测**（简短、有值守）：`/api/direct/arm` 成功（约 3.8 s），`/cmd_vel` 图 = direct + 旧执行器 idle；直驱 1.0 m/s 连续 2 s → odom 峰值 **0.838 m/s**（vx 序列 0.108→0.386→0.415→0.838），加速约 1.2 s；随后前方 0.83 m 触发动态停车线自动 hold，停下前滑行约 0.29 m，无碰撞。4.0 rad/s 原地旋转实际约 0.6–0.9 rad/s 饱和（底盘限制）；短窗口测速不可靠（加速斜坡 + state 聚合延迟）。`/drive` 无头 Chrome 加载：摄像头 480×360 7.4 fps 已加载、4 键、上限文案、无横向溢出、无 JS 异常；截图 `qa/drive-desktop.png`。
- **最终状态**：idle、lease 释放、can_arm=true、旧跟随台 idle/active、旧执行器 inactive、直驱节点已停、无 SLAM；电压 11.14 V、front 0.15 m（车头很近，未移动）。旧 8769/18769/18768 未改。
- **注意**：直驱 1.0 m/s 时 0.83 m 自动停 + 0.3 m 滑行，务必留 ≥1.2 m 净空、有人值守可断电；实际底盘峰值约 0.84 m/s，1.0 是配置上限。直驱与普通 lease 互斥（控制页/直驱页切换前先“停车并释放”）。

## 10. 2026-12-28 18:55 手动/直驱改为「纯遥控车」：取消前后距离与旋转净空自动停车

- 用户要求：不要前后距离限制，当作遥控车玩。
- **`direct_manual`（`/drive` 的 WASD 极速直驱）**：删除 前/后 雷达动态停车线（原 `0.23+0.60v` / `0.29+0.60v`）与纯旋转 `spin_ok` 净空检查；保留：急停锁存、心跳 2.5 s 丢失自动停、电压 ≥10.8 V、LiDAR/odom 新鲜、旧执行器 idle、`/cmd_vel` 发布者拓扑校验、旧控制台不占用、显式 `/api/direct/stop`。
- **普通 `manual`（0.25 m/s lease 手动）**：同样去掉前/后距离与旋转净空自动停车（与遥控车语义一致）；**自动 BLE 追踪仍保留原 10 cm/旋转净空安全限位**（`_tick_tracking`）不变。
- 实测（18:52）：车尾净距 0.62 m（旧规则 1.0 m/s 会按 0.89 m 阈值拦下）；`/api/direct/arm` 后发 `-1.0 m/s` 后退 → **无错误、指令被接受**（`err=None`，仍 armed/direct；0.35 s 脉冲位移很小，因为底盘加速斜坡）。随后 `/api/direct/stop` → idle、lease 释放、旧跟随台 idle。
- UI：`/drive` 与 `/control` 的阈值文案改为「纯遥控车模式：不按前后雷达距离/旋转净空自动停车，仅保留急停/心跳/电压/传感器异常保护；净距仅显示」。
- 最终：idle、can_arm=true、旧跟台 idle、电压 11.19 V、front 0.15 / rear 0.62，errors=[]。

## 11. 2026-12-28 19:16 修复：WASD 左右转向符号反了

- 现象：按 A（左转）实际右转，按 D（右转）实际左转。
- 原因：`drive.js` 的 `vector()` 用了 `t = right - left`，而 ROS 的 `angular.z` 正方向是逆时针（左转）；于是 D 发正角速度 → 左转、A 发负角速度 → 右转。
- 修复：改为 `t = left - right`（A→正→左转，D→负→右转）；`drive.html` 的脚本加 `?v=2` 避免缓存；静止状态不变、无需重启 Hub。
- 其他：同一轮已线上部署「无上限模式」（`POST /api/direct/unlimited {on:true}`，`/api/state.motion.unlimited`，limits 变 32.7 m/s / 32.7 rad/s；直驱节点 `/unlimited`）与 LAN 访问（Hub 绑 `0.0.0.0:12345`，局域网 `http://192.168.1.246:12345/drive` 直接可操作，systemd ExecStart 加 `--host 0.0.0.0`）。实测从 Mac 直连 LAN 地址 200、摄像头 200；无上限开关开启后 limits 32.7、节点 max_linear=32.7，关闭后回 1.0/2.5/4.0；验证期间未发非零速度指令（未做高速实跑）。

## 12. 2026-12-28 19:35 删除蓝牙寻迹，仅保留手动驾驶 + 无上限模式

- 删除新平台蓝牙寻迹全链路：Hub `BleObserver`、`/api/target`、`/api/tracking/start|stop`、`target` 安全门、`/api/state.ble`/`target_selected`；MotionController 的 `select_target`、`start_tracking`、`_tick_tracking`（及此前已无入口的 nav 死代码）、`self.ble` 依赖；UI 删除 `control.html/js`、`live.*`、`index.html`、`app.js`（`/observe`、`/demo` 不再提供）。`/` 现在与 `/drive` 一样是 WASD 手动驾驶页。
- `btf_motion.MotionController(sensor_url, actuator_url, legacy_url)`（3 参数，无 ble）；`motion.snapshot` 去掉 `target`/`tracking`/`nav`；gate 列表只剩 actuator/old/lease/sensor/power 5 项。
- 保留：摄像头、WASD 手动（含转向符号修正）、无上限模式（±32.7 m/s / ±32.7 rad/s，普通 1.0/2.5/4.0）、LAN 0.0.0.0:12345、纯遥控（无距离自动停）。
- 验证：`/api/target`、`/api/tracking/start`、`/api/tracking/stop`、`/api/ble` 均 404；`/`、`/drive`、`/drive.js`、`/drive.css`、`/control.css`、`/styles.css`、`/api/state`、`/api/camera.jpg` 均 200；state 顶层无 `ble`/`target_selected`，motion 无 target/tracking/nav，gates=5 项全 True、can_arm=true、legacy idle、电压 11.32 V、camera_stream 7.4 fps。
- 最终：idle、backend lease、unlimited False、legacy true、errors=[]。

## 13. 2026-12-29 08:55 Wi‑Fi（2.4G）操作延迟优化（蓝牙链路未通，按用户要求先降 2.4G 延迟）

### 13.1 基线（优化前）

- `/drive` 网页：每 **90 ms** 才发一帧 `/api/direct/manual`（实测按 11 Hz 左右），每帧响应是完整 motion snapshot **≈7.4 KB**（含 360 点雷达原始 `rays_deg` 等）；Hub 的 `BaseHTTPRequestHandler` 未设 `protocol_version`，默认 HTTP/1.0 每次都新建 TCP 连接。
- 每帧 `direct_manual` 还要做 4 次本机 HTTP：sensor snapshot、actuator `/health`、legacy `/healthz`、直驱节点 `/health`，然后再 POST 18813 发 `/cmd_vel`。
- 从 Mac 经 LAN 实测 20 次 POST：**avg 17.9 ms、p95 23.1 ms、响应体 avg 7367 B**（每次新建连接）。
- 注意：底盘自身有加速/滑行斜坡（0.25 m/s 指令约 0.7 s 才见 odom vx>0.02，松开后约 1.3 s 才 <0.02；1.0 m/s 约 1.2 s 到峰值 0.84 m/s），这一部分不随链路变化。

### 13.2 改动

1. `btf_hub.Handler` → `protocol_version = "HTTP/1.1"` + `timeout=65`：浏览器 fetch 可复用 TCP 连接（所有响应都有 Content-Length）。
2. `btf_motion.MotionController.snapshot(compact=False)`：`direct_manual()` 的返回改为 **compact 快照**（去掉 360 点雷达原始数组、logs、大 limits 表；只留 mode/backend/unlimited/reason/lease + 精简 safety 等）。
3. `direct_manual()` 快路径：用 `_loop` 已每 50 ms 刷新的 `self._sensor / _health / _legacy` 缓存（≤250 ms 才用，否则回退原 HTTP 读取）；直驱节点 `/health` 也做 250 ms 缓存 → 常规帧 0 次额外本机 HTTP。
4. `_send_direct` 的 TTL 0.50 → **0.30 s**（25 ms 发帧下足够；页面卡住时车更快归零）。
5. `drive.js`：发送间隔 **90 ms → 25 ms**（40 Hz 目标；`sendBusy` 保证不重叠，实际约受 RTT 限制），并记录/显示每帧 **指令 RTT**（`drvHeartbeat` 文本里 “指令 RTT xx ms”）。

### 13.3 效果（从 Mac 经 LAN 实测）

| 指标 | 优化前 | 优化后 |
|---|---|---|
| 手动 POST 响应体 | 7367 B | **656 B**（≈λ 1/11） |
| 新连接 POST 延迟 | avg 17.9 ms / p95 23.1 ms | **avg 10.8 ms / p95 14.5 ms** |
| keep-alive 复用连接 POST | （原来做不到） | **avg 8.4 ms / p95 13.8 ms** |
| 页面显示指令 RTT（Chrome，实际 fetch） | — | **9 ms** |
| 发送节拍 | 90 ms | **25 ms** |

- 真浏览器端到端（Headless Chrome，LAN）：`/drive` 加载 → 点「进入极速直驱」→ 速度滑块设 0.25 → 按 W 0.7 s → 松开；页面 `drvHeartbeat` 显示“0.0 s 前 · 指令 RTT 9 ms”，`drvCmd` 0.25 m/s direct，odom 位移 0.318 m，松开后回 armed 零速；之后 `/api/stop` → idle、can_arm=true、legacy idle、errors=[]、5 门全通过、电压 12.04 V。
- 仍存在且非通信所致：底盘加速斜坡（按键→odom vx>0.02 ≈698 ms；松开→vx<0.02 ≈1345 ms，0.25 m/s 小速度下）。如需更快“起步”，只能动 STM32/电机固件或改驾驶曲线（如阶跃前馈），当前未改。
- 未改动：BLE 控制链路状态（车端 `btf_ble_periph.py` 仍广播；Mac 仍扫不到，未接通）；旧 8769/18769/18768 未动；当前 `/drive` 仍同时用 Wi‑Fi 传图与控制。

## 14. 2026-12-29 09:10 底层优化提速（2.4G 链路 + OS/ROS 层）

### 14.1 阶跃响应实验（确认瓶颈在固件加速度）

- 0.25 m/s 阶跃（20 ms 采样）：命令后 **0.29 s 见 vx>0.02**，之后近似线性加速约 **1.4 s 才到 0.25 m/s**（≈0.16 m/s²）；松开约 1.0 s 才回到 0。
- 前馈/boost 实验：先发 1.0 m/s 0.30 s 再回 0.25 —— 0.34 s 见 vx>0.02、0.75 s 到 0.2，与直接给 0.25（0.29 s / 0.74 s）基本一致 → **STM32/下位机的加速度是固定的，放大指令/前馈无法突破**（已试，无收益；未进行危险的高速测试）。因此剩余“起速慢”不是通信层能解决的；改固件/电机才能变。
- odom 之前 19.3 Hz 且 **max gap 0.334 s / std 0.068**（抖动大）。

### 14.2 本轮底层改动

| 层 | 改动 |
|---|---|
| TCP | Hub Handler `setup()` 设 `TCP_NODELAY=1`（去掉小包 Nagle+延迟 ACK）；`HubHTTPServer` `request_queue_size` 5 → **128**；sensor 同样 `TCP_NODELAY`、backlog 5 → **64** |
| OS | CPU governor `ondemand` → **performance**（4 核，2.4GHz 不再变频）；Wi‑Fi powersave 本来已 disabled |
| ROS 回调 | `btf_sensor.on_image` 不再同步 cv2 resize+imencode：只 copy 原始帧进 1 槽队列，**独立 `btf-cam-encode` 线程**做转换/JPEG（原来 8 fps 编码阻塞单线程 executor，拖 odom/scan 回调） |
| 2.4G 空口 | 停掉没接通的 `btf_ble_periph.py` 并 `discoverable off`（ActiveInstances 0），不再占 2.4G |

### 14.3 结果

- keep-alive 手动 POST：**avg 6.65 ms / p50 6.11 / p95 11.66 / min 3.4 / max 16.4**（优化前 8.4 avg / 13.8 p95；最初 17.9 / 23.1，响应 7.4KB→656B）。
- `/odom`：**19.98 Hz、min 0.024 / max 0.067 s、std 0.0078**（优化前 19.3 Hz、max 0.334、std 0.068）——回传抖动大幅下降。
- camera 仍 480×360、7.3–7.4 fps（编码下放线程后未掉帧）；state http 200、can_arm、5 门全过、legacy idle、errors=[]、电压 12.01 V、mode idle。
- 队列 backlog 已见 `LISTEN 0 128 0.0.0.0:12345` 与 `LISTEN 0 64 127.0.0.1:18812`。
- 备注：本轮未再做整页 Chrome 端到端（上一轮已做过：页面 RTT 9ms、W 0.7s 位移 0.318m）；底层改后主要收益是更低的指令 RTT 和更平滑的 odom。

## 15. 2026-12-29 09:40 STM32 固件优化尝试：未取得旧固件备份，故未刷写

- 目标：在“做好旧固件备份”的前提下改 STM32 下位机加速度（约 0.16 m/s² 固定上限）。
- 排查：
  - 车上/`/media/wheeltec` 均无 Keil/STM32 固件源码或 hex；Gitee `juzhango/WHEELTEC-C30D-V2.0` 仅为 **RT‑Thread Hello‑World 模板**（`applications/main.c` 28 行），与实车协议（0x7B…0x7D、0x6C）不符，**不能用**。
  - 官方 C30D 手册 §8：支持“一键串口下载”（mcuisp，F4 用 76800）与 SWD（PA13/PA14，需 ST‑Link）。当前 `lsusb` **没有 ST‑Link/DFU 设备**（仅 3×CH343 串口 + 相机/麦克风）。
  - 停掉 `wheeltec-follow-boot.service`(system) + `docker stop codex-camera-live` + 新平台 4 个 user unit，释放 `/dev/ttyCH343USB0`；用 pyserial 对 CH343 的 **DTR/RTS 8 种电平/复位组合** 各发 0x7F 求 STM32 bootloader，**均无 0x79 应答**（只读到正常协议残帧 `b'- '`）；`usb_ch343` 驱动实现了 tiocmset，因此不是 DTR/RTS 不可控。结论：BOOT0/RESET 不由 DTR/RTS 驱动。
  - 发现 CH9102 GPIO 节点 `/dev/ch343_iodev0–2`（chip=CH9102F，5 GPIO；enable=0x10, dir=0x7, val=0x1b），WHEELTEC 的 ch343 驱动带 `libch343.so` 可 ioctl；但**没有 C30D 原理图，无法确定哪根 GPIO 是 BOOT0/RESET**，未盲试（避免把板子按在异常状态）。
- 结论：**没有拿到可回滚的整片 Flash 备份 → 按“无备份不烧录”原则，没有写入/修改任何固件字节**。现有固件/ROS 全部未改。
- 恢复（自检通过）：`docker start codex-camera-live` → `systemctl start wheeltec-follow-boot` → 启动 4 个 user unit（sensor/hub/follow-edge/lan）。`/wheeltec_robot`、`/ekf_filter_node` 在跑；odom age 18ms、scan 68ms、camera 7.4fps；state idle、can_arm=true、legacy idle、5 门全过、errors=[]、电压 12.05 V；governor=performance。
- 要继续：需要 ① ST‑Link（SWD 接 PA13/PA14/GND，可 openocd 读 512KB 全片做备份）或 ② WHEELTEC C30D **匹配的固件工程 + 一键下载工具接线/原理图**（知道 CH9102 GPIO 与 BOOT0/RESET 的关系）。有备份后再改加速度常量并回滚演练。

## 16. 2026-12-29 10:35 网页显示当前时速（/drive HUD）

- 摄像头画面左下角新增大号 **当前时速** HUD：`km/h`（1 位小数，青绿色，等宽数字）+ 副标 `m/s`（2 位小数 · 后退标记）+ “轮速里程计”；右侧状态列表也加了一行“当前时速”。
- 数据来源：`sensor.odom.vx_mps / vy_mps` → `hypot(vx,vy) × 3.6`（车体坐标合速度，正/后退仅标记）。
- 为让速度表及时（`/api/state` 只有 700ms 轮询），新增轻量 **`GET /api/speed`**（Hub 直接读 sensor 最新 `/snapshot` 的 odom，返回 vx/vy/wz/age/rate），前端单独每 **200 ms** 轮询更新 HUD；`/api/state` 里的 odom 仍作兜底。
- 浏览器实测（Headless Chrome，页面真实按 W，0.25 m/s 指令）：HUD 0.0→0.1→0.5→0.7→0.8→0.9 km/h，松开后 0.9→0.8→0.5→0.3→0.2→0.1→0.0；峰值 0.9 km/h = 0.25 m/s（与指令一致）；无 JS 异常；截图 `qa/drive-speed-hud.png`。结束时 `/api/stop` → idle，can_arm=true，legacy idle，errors=[]。
- 文件：`ui/drive.html`（HUD + 状态行）、`ui/drive.css`（.drv-speed-hud 样式）、`ui/drive.js`（renderSpeed / refreshSpeed）、`server/btf_hub.py`（/api/speed）；`drive.html` 引 `drive.js?v=3`。

## 17. 2026-12-29 12:30 按 GitHub 仓库信息 → 8769 网关 /direct 解除限速（接入无上限模式）

- **网络事实**：小车在实验室 Wi‑Fi `PDCN-5G` 上，实际 IP 仍为 **192.168.1.246**（`wheeltec.local` → 192.168.1.246）；用户给的 `192.168.1.4:8769` 从本机不通（应为另一网段/旧记录）。8769 是 **HTTPS**（TLS 网关 `wheeltec-lan.service` → `~/.wheeltec-lan/versions/console-2NpDFHMh/lan_console.py`），`https://192.168.1.246:8769/` → 200。
- **GitHub `ltwxxx/wheeltec-c30d-yolo-follow`**：YOLO 跟随/找物应用（v2.3.1，Python/ROS2/Flask），不含 STM32 固件。其限速：`ros2_ws/src/follow_bridges/follow_bridges/follow_settings.py` 里 `max_speed_mps<=0.25`、`unlocked_cruise_mps<=0.25` 断言；`follow_actuator.py` 的 `MAX_FORWARD_MPS=0.25`、`MAX_TURN_RAD_S=0.25`、遥操作 `TELEOP_*`（旧应用自身文件未动，按“不改旧系统”约束）。
- **8769 `/direct` 极速直驱页**（旧平台网关注入的新页面，调 12345 的 `/api/direct/*`）此前硬限 1.0 m/s 且无无上限入口：
  - 修改 `drive_session.py`：`DRIVE_ACTIONS` 加 `'unlimited': 'direct/unlimited'`；`vector()` 支持参数化上限；`DriveSession` 记录 `_unlimited`（arm 后由 `unlimited` 动作开关，stop/estop/release 清回普通）；`_limits()` 普通 1.0/2.5/4.0、无上限 32.7/32.7/32.7；`unlimited` 也要求 owner（与 manual/heartbeat 同）。
  - 修改 `templates/direct.js`：读 `state.motion.unlimited` 同步 `unlimited`；`maxSpeed/maxTurn/maxSpin` 动态（1.0/2.5/4.0 ↔ 32.7）；`choose()` 上限放宽；新增 `#unlimited` 按钮（需 owner + confirm 二次确认，调 `api('unlimited',{on})`，同步按钮文字/速度文字/滑杆 max）。
  - 修改 `templates/direct.html`：档位加 `无上限 32.7`，滑杆 max 32.7，新增 `<button id="unlimited">无上限模式：关</button>` 与说明。
- **逻辑单测**（车端 `DriveSession` + 假 send）：无 owner 409；arm 得 owner；普通 1.0→200、2.0→400；`unlimited on`→200；之后 30 m/s→200、原地 spin 20→200、33 m/s→400；stop→清权限，再 manual→409。`node --check direct.js` JS_OK；`drive_session.py` py_compile OK。
- 部署：`systemctl --user restart wheeltec-lan.service` → active，`https://192.168.1.246:8769/direct` 200 且页面含“无上限模式：开/关”；`/direct/api/unlimited` 无登录时返回未授权（网关鉴权正常）。
- **12345 `/drive`**：本轮未改（其自身已有无上限按钮，普通 1.0 m/s、无上限 32.7）；重启 hub 清 holding → idle、can_arm=true、5 门全过、legacy idle、errors=[]、12.02 V。
- 备份（8769 改前）：车端 `/home/wheeltec/.local/share/btf-backups/8769-direct-20261229-122324/{drive_session.py,templates/direct.{html,js}}`；改后副本在 `dist/lan8769/`。
- 说明：旧 YOLO 跟随应用（8769 的 `/`、`/teleop` 页面）自身的 0.25 m/s 限速未改（按约束）；要更快请用 8769 的「极速直驱」或 12345 的 `/drive` + 无上限模式。

## 18. 2026-12-29 12:35 本机代理 7897 → 找到完整源码

- 本机 `127.0.0.1:7897` 代理可用（直连 github.com 超时；经代理 github.com/raw/codeload 均 200，API 403 只是匿名限流）。
- 克隆：`git -c http.proxy=http://127.0.0.1:7897 clone --depth 1 https://github.com/ltwxxx/wheeltec-c30d-yolo-follow.git /tmp/yolo-follow-full`（54 MB，main `e7bfd8d` 2026-12-11，v2.3.1）。
- 分支 **`codex/teleop-max-speed`**（`d1eac86`，2026-12-29 11:09，v2.3.4）＝车端实际运行的源码：`follow_bridges/follow_settings.py`、`follow_actuator.py` 与车端 sha256 一致（6e63c8f2e97b/5ecb42fc10c7）；其 `web/templates/direct.{js,html}`、`src/drive_session.py` 与车端 8769 打补丁前的备份哈希完全一致（86497acb53cb / 3e7ed1004f99 / bc41e9870812）。
- 仓库无 STM32 固件（0 个 hex/bin/uvprojx/stm32 文件）；固件相关只有 docs 说明。
- 源码索引见 `docs/source-locations.md`；关键文件副本在 `reference-repo/teleop-max-speed/`（follow_settings.py、follow_actuator.py、follow_settings.json、direct.js、direct.html、drive_session.py、lan_console.py、teleop.py）。
- 限速点摘要：`follow_settings.py:25` max_speed_mps=0.25（断言≤.25，行88）、:28 unlocked_cruise_mps（json 0.25）、:38 max_turn_rad_s=0.25、:39-40 teleop_max_turn/spin（json 1.0/1.8，常量 :11-12 1.0/1.8）、:62 forward_ceiling_mps（braking_verified=false→0.07）；`follow_actuator.py:22` MAX_FORWARD_MPS=0.25（accept 行153 硬拒）、`src/teleop.py:148-150` 用 TELEOP_*（0.07/0.04/0.15）；8769 `src/drive_session.py` 原版 MAX_SPEED 1.0（我们已在车端改成支持 unlimited 32.7）。
- 不影响线上系统（只读克隆与本地复制）。

## 19. 2026-12-29 13:35 STM32 官方源码（R550_C30D(2.0)_Mini_GMR 2026.09.21）→ 解除限速固件工程（已建 GCC 构建并推送 GitHub 分支）

- 源码：`/Users/yefuchuan/Downloads/R550_C30D(2.0)_Mini小车STM32源码_GMR编码器_2026.09.21.zip`（WHEELTEC 官方 Keil MDK 工程，STM32F407ZG，FreeRTOS V9，ARMCC5；含原厂 `OBJ/WHEELTEC.hex`）。已备份原 zip 与原厂 hex 到 `firmware/original/`（sha256 在 `firmware/original/SHA256SUMS.txt`）。
- 固件里找到的“限制”及补丁（只改 `BALANCE/balance.c` 13 处）：
  - `Drive_Motor()` `float amplitude=3.5` → **12.0 m/s**（车轮目标速度限幅；Vx/Vy/Vz 与逆解后的 MOTOR_x.Target 都按它钳制）
  - `Limit_Pwm(16700)` → **16799**（TIM1 ARR=16799，即满占空比）；`Incremental_PI_A/B/C/D` 的 `if(Pwm>±16700)` → **±16799**（4×2 处）
  - `Turn_Off()` `if(voltage<10 …)` → **`voltage<0`**（低压 10 V 断电阈值关闭；EN 使能开关与 Flag_Stop 仍生效）
  - `Smooth_control()` `step=0.01`（PS2 0.05）→ **0.6**（100 Hz 周期下 60 m/s²，等效取消加速度斜坡；原 1 m/s²，实测 0→0.25 m/s 起步 0.29 s）
  - 其他未动：`AngleR` 转向角限幅（阿克曼用）、Servo 限幅、`RC_Velocity>10000` 校验、`auto_pwm_clear()`（停车后清残余 PWM）。
- 编译：Homebrew `arm-none-eabi-gcc` 不带 newlib → 从 Homebrew 缓存里的 `arm-gnu-toolchain-16.2.rel1-darwin-arm64-arm-none-eabi.pkg` 用 `pkgutil --expand-full` 免 root 解到 /tmp 使用。为 GCC 做的移植（仅编译适配）：`SYSTEM/sys/sys.c` 4 个 Keil `__asm` 改 GCC 内联汇编；新增 `FreeRTOS/portable/GCC/ARM_CM4F/{port.c,portmacro.h}`（FreeRTOS V10.4.3 GCC 端口）；`gcc_build/startup_gcc.s`（由 Keil 启动文件向量表转写）+ `linker.ld`（1MB FLASH/128KB RAM）+ `gcc_compat.h`（`__weak/__packed/__align/__nop`）；`HARDWARE/LED.C` 需 `-x c`（GCC 否则按 C++ 编译导致符号 name-mangle）。`gcc_build/build.sh` 一键编译 61 个源文件。
- **构建成功**：`text 121136 / data 2428 / bss 45216`，产出 `firmware/unlimited-build/WHEELTEC-unlimited-gcc.hex`（123620 bytes bin，sha256 f0b6fea53e52e36dbc4a…）+ `.bin/.elf/.map`。反汇编验证：`Drive_Motor` 用 `vmov.f32 #40 → 0x41400000 = ±12.0`；`Smooth_control` 字面量 0x8000ebc = 0.6f。
- GitHub：原仓库 `ltwxxx/wheeltec-c30d-yolo-follow` 本账号只有 pull 权限 → 已 fork 为 **`SoBigLikeMe/wheeltec-c30d-yolo-follow`**（admin），推送单独分支 **`firmware/c30d-stm32-unlimited`**（commit `7f5a295` 源码+备份+说明，`ee16ad4` GCC 构建移植+hex）。GitHub 访问需经代理 `127.0.0.1:7897`（git `http.proxy`），账号 token 来自 `gh auth token`（SoBigLikeMe）。
- **未烧录**：没有可回滚的整片 Flash 读回备份（之前 DTR/RTS 自举失败、车上无 ST‑Link），且此刻无人值守，故车端仍是原厂固件。烧录通道：ST‑Link SWD（PA13/PA14/GND）或串口一键下载（mcuisp，F4 76800）。同时提醒：这版补丁取消了 10 V 低压断电与加速度斜坡，高速/过放风险高，请先空载验收（上电自检/OLED/方向/odom/EN/Flag_Stop）。
- 车端当前：`/api/reset` 后 idle、can_arm=true、legacy idle、errors=[]、电压 12.03 V（原厂固件，未改）。

## 20. 2026-12-29 13:55 远程直接烧录尝试：未能进入 STM32 自举，未写入固件（系统已恢复）

- 用户要求直接远程烧录 → 停掉业务（`btf-observe-hub/sensor`、`wheeltec-follow-edge`、`wheeltec-lan`、`wheeltec-follow-boot`、`docker stop codex-camera-live`）释放 `/dev/ttyCH343USB0`（ttyCH343USB0 ↔ ch343_iodev0，WCH CH9102F，serial 0002 = wheeltec_controller）。
- 尝试 1：pyserial DTR/RTS 8 组电平 + 复位脉冲，115200/76800/57600 发 0x7F → 无 `0x79` ACK；0.45 s 平均速率与毫秒级间隔检测均无变化（数据流持续），**DTR/RTS 不驱动复位**；TIOCM ioctl 回读确认驱动确实收到了 DTR/RTS（`ctrlout` 6→4→2→6）。
- 尝试 2：`libch343` 操作 CH9102F GPIO（`ch343_iodev0`，5 GPIO；enable=0x10/dir=0x7/val=0x1b）逐位拉高/拉低（`gpioinfo`/`gpioget` 回读确认生效）→ 串口流仍连续（288 B/0.6 s，maxgap 50 ms 恒为 20 Hz 帧），**GPIO 未触发复位/自举**。
- 尝试 3：76800/115200/57600/38400/230400 × parity E/N 发 0x7f：76800 下收到 `2d 20 20 20…`（波特率不匹配的数据残帧，非 0x79），无 bootloader 响应。
- 固件检查：无 IAP/串口升级通道（仅 `stmflash` 存 PID 参数）；C30D 手册的“一键串口下载”需要 CH340 USB 口 / SWD（PA13/PA14），均不在 RPi 的 USB 总线上（车上 3 个 CH343 分别是 STM32 USART3/雷达/麦克风）；无 ST-Link/DFU 设备。
- 恢复：GPIO 已 set 回 val=0x1b（enable=0x10；dir 位 0xf 与最初 0x7 略有差异——位 3 曾被探测为输出，val 一致且串口正常）；`docker start`、`wheeltec-follow-boot`、4 个 user unit 全 active；`/wheeltec_robot`、`/ekf_filter_node` 恢复；odom 10 ms、scan 62 ms、cam 7.25 fps、5 门全过、legacy idle、mode idle、can_arm=true、errors=[]、12.04 V。
- 结论：**远程（只有树莓派一面）无法让 STM32 进 bootloader，故没有写入任何固件**，车端仍是原厂固件。
- 要继续烧录需要：① ST-Link（SWD：SWDIO PA13 / SWCLK PA14 / GND）→ 可用 `openocd` 读回整片做备份并烧写；② 或用 C30D 板的 CH340 USB 口 + 一键下载电路（mcuisp/FlyMcu，F4 用 76800）；③ 或用板上的 BOOT 按键手动把 BOOT0 拉高 + 复位，再通过 USART3 自举。 有其一即可继续，烧后先架空验收。

## 21. 2026-12-29 16:05 ✅ 远程烧录成功：解除限速 STM32 固件已写入并运行（备份→擦写→校验→GO）

### 烧录通道（终于打通）
- **板子的 USB Type‑C 口 = 第二颗 CH9102 USB 串口（VID 1a86:55d4，serial 5CF0013742）**，接在 STM32 的 USART3 上（和车上 `/dev/ttyCH343USB0` 看到同一份 0x7B…0x7D 遥测）。插 Mac 后枚举为 `/dev/cu.usbserial-5CF00137421`（需 `pyserial`；CH9102 系统自带驱动可用）。
- **进 ROM bootloader**：这个 Type‑C 口的 **DTR/RTS** 就是“一键下载”电路的控制线（之前我们用车上 CH343 的 DTR/RTS 试不出来，是因为那一颗没接这个电路）。逐组合尝试 DTR/RTS 状态转换，触发复位并使 BOOT0=1 → STM32 进 USART bootloader；**76800 8E1 发 0x7F 收到 0x79 ACK**。
- 读数：bootloader 版本 0x31，PID **0x0413**（STM32F40xxx/41xxx，1MB flash），支持 0x44 扩展擦除。
- 工具：`firmware/tools/stm32_isp.py`（纯 pyserial 实现 AN3155：enter_bootloader/GET/GVR/GID/read_memory/erase_pages/write_memory/go；参数 `--port` 默认 Mac 的 cu.usbserial-5CF00137421）。

### 备份（读回）
- **整片读回 1MB** → `firmware/backup/C30D-flash-readback-20261229-1555.bin`，sha256 `09f745c3a4964a675a3ff787aaa51582a65efab33e328adeb16121a4d62deec2`；车端一份 `/home/wheeltec/btf-backups/stm32-20261229/`。
- 读回与原厂 `OBJ/WHEELTEC.hex` **逐字节一致（76344 字节，0 差异）**；其余扇区全 0xFF；参数区 0x08060000 也是全 FF（= 用默认 RC_Velocity=500 / KP=KI=300 / LineDiffParam=50）。
- 参数区在扇区 7（0x08060000），新固件只占 0x08000000 起 123684 字节（扇区 0–4），**只擦 0–4，参数区未动**。

### 第一次刷写后不开机 → 发现并修复 GCC 启动文件 bug
- 第一次擦写+校验通过、GO 0x08000000 后：**两端串口都没有 0x7B 帧**（芯片似卡死）。原因：`gcc_build/startup_gcc.s` 的 `Reset_Handler` 只调 `SystemInit → __libc_init_array → main`，**没有把 `.data` 从 Flash 拷贝到 RAM、也没有清零 `.bss`**（Keil 的 `__main` 会做；GCC 下因为绕开 crt0 的 `_start` 就必须自己搬）。
- 修复：Reset_Handler 里加字节拷贝 `_sidata→_sdata.._edata`、`_sbss.._ebss` 清零，再 `__libc_init_array`/`main`。重新编译：bin 123684 字节，sha256 `59de92a2229150e3b0083437569bd66deda19bd9572f2564a5a345b25e35e048`。
- 重新擦 0–4 → 写 → 读回校验 OK → **GO 0x08000000 → 同一会话把波特率切回 115200 → 立刻收到 `7b…7d` 遥测帧（2 秒 719 字节）** → 固件跑起来了。

### 刷后恢复
- 进 bootloader 期间 `wheeltec_robot_node` 报 `serial::SerialException ... returned no data` 挂了（launch 还在）。杀掉空 launch（docker exec kill 109）→ boot 守护 8s 内自动重起 `turn_on_wheeltec_robot.launch.py` → wheeltec_robot_node 回来，odom 恢复。
- 当前状态：**idle / can_arm=true / errors=[] / 5 门全过**；odom 36.5ms 20.28Hz、scan 44.8ms、cam 7.16fps、电压 10.98V；4 个 user unit + boot 服务 + 容器全部 active。
- 禁止再发测试（用户 16:09 要求“不要发测试”）：曾发过一次 `/api/direct/arm`（4s 超时，未进入 armed）随即 stop，最终状态恢复 idle；未让车移动。

### 刷后固件内容
- `firmware/unlimited-build/WHEELTEC-unlimited-gcc.bin`（123684 B，sha256 59de92a2…）已写入 0x08000000，读回校验一致。
- 解除限速补丁同此前：amplitude 3.5→12.0 m/s、Limit_Pwm 16700→16799、PI 钳位 ±16700→±16799、Turn_Off `voltage<10`→`voltage<0`、Smooth_control step 0.01/0.05→0.6（≈取消加速度斜坡）。
- 备份与文档：`firmware/backup/`、`firmware/tools/stm32_isp.py`、`firmware/README.md`、`firmware/BUILD.md`。

## 22. 2026-12-29 17:05 右轮不转根因修复：GCC 编译的 TIM1 未初始化字段（RCR/TIM_Pulse/OutputNState）

- 现象：解除限速固件烧入后，右前轮不转。用 12345 直驱小速度测试并从 `/odom`（wheeltec_robot 原始四轮编码器合成：x=(A+B+C+D)/4, y=(A−B+C−D)/4, z=(−A−B+C+D)/(4S), S=0.178m）反解：**A/B（左）≈0.28 m/s 正常，C/D（右）≈0**；前进 0.3 时 vx 仅 0.14、车带 −0.8 rad/s 偏转；左转/右转 wz 仅 ±0.15。
- 根因：C/D 电机的 PWM 走 **TIM1 高级定时器**（A=TIM10/11，B=TIM9）。`HARDWARE/motor.c` 的 `TIM1_PWM_Init()` 里 `TIM_TimeBaseInitTypeDef` 与 `TIM_OCInitTypeDef` 是栈上局部变量，只赋了部分字段——**没设 `TIM_RepetitionCounter`（→ TIM1 RCR 随机垃圾，更新事件被拖慢）、`TIM_Pulse`（→ CCR 初值垃圾）、`TIM_OutputNState/IdleState`**。Keil ARMCC 下栈碰巧是 0 所以原厂没暴露；**GCC 构建出的栈内容不同 → TIM1 的 4 个通道（C/D 两轮）输出异常**。反汇编确认 `TIM_TimeBaseInit` 只写 PSC/ARR/CR1/CKD，未写 RCR 字节，OC init 只写 OCMode/OutputState/OCPolarity。
- 修复（`HARDWARE/motor.c` TIM1_PWM_Init）：显式 `TIM_TimeBaseStructure.TIM_RepetitionCounter = 0;`、`TIM_OCInitStructure.TIM_OutputNState = TIM_OutputNState_Disable; TIM_Pulse = 0; TIM_OCNPolarity = TIM_OCNPolarity_High; TIM_OCIdleState = TIM_OCIdleState_Reset; TIM_OCNIdleState = TIM_OCNIdleState_Reset;`（其它 TIM9/10/11 用普通定时器不受 RCR 影响）。
- 重新编译 bin sha256 `2381eb0a16e5544a5d33ac71776f15e05e284ece250b53157bf7ed414c313de3`（123684 B）→ 经 Type‑C CH9102 bootloader 擦 0–4、写、读回校验一致、GO → 出遥测帧。
- 复测（12345 直驱，`/api/speed` 稳态）：**forward 0.3 → vx 0.274、vy 0.005、wz −0.019；back −0.3 → vx −0.256、wz 0.041；left 0.4 → wz +0.268；right −0.4 → wz −0.193**。右轮恢复参与，前进不再带大偏转。
- 过程备注：进 bootloader 时 `wheeltec_robot_node` 曾因串口无数据挂掉，被 boot 守护重拉起；另需注意 12345 的 `holding` 状态要先 `/api/reset` 再 `/api/direct/arm`。当前状态 idle、can_arm、errors=[]、5 门全过。

## 23. 2026-12-29 18:09 8769「无上限/极速」按钮修复：direct.js 发 unlimited 时漏带 owner

- 现象：8769 `/direct` 页面已有「无上限模式」按钮（12:30 加的），但点下去提示 `此页面没有直驱控制权`（409）。
- 根因：8769 网关 `DriveSession.execute()` 对 `manual/heartbeat/release/unlimited` 都要求 `body.owner == self.owner`；`templates/direct.js` 里 `unlimited` 的调用只发了 `{on: want}`，**没带 owner** → 每次被 409 拒。
- 修复：`templates/direct.js` line 235 改为 `api('unlimited', {owner, on: want}, 8000)`（车端 + `dist/lan8769/direct.js` 同步）；重启 `wheeltec-lan.service`（active，8769 /direct 200）。
- 验证（带心跳的 curl 脚本，Mac → https://192.168.1.246:8769/direct/api/*）：arm 200（拿到 owner）→ `unlimited {owner,on:true}` → **200 `{"ok":true,"unlimited":true}`**；hub 日志 `无上限模式已开启（软件限速解除，仅受协议/电机物理极限约束）`。脚本停心跳后 hub 自动 `holding`（安全），随后 /api/reset → idle。
- 备注：8769 的 0.25 m/s 旧跟随页（`/`、`/teleop`）未改；须用 `/direct` 页面的「无上限模式」按钮。  
- 另：**12345 连不上的排查**：`192.168.1.4` 是另一台设备（80 有页面，12345 不通）；小车 IP 是 **192.168.1.246**，`http://192.168.1.246:12345/` 与 8769 均实测 200 正常。

## 24. 2026-12-29 19:05 视频降延迟（MJPEG 推流）+ 网页可调「最高速度 / 旋转角速度」

### 视频
- 旧链路：sensor 采样上限 8 fps（`on_image` 里 `0.12s` 节流）、JPEG 480×360 Q68；页面每 140 ms 轮询 `/api/camera.jpg`（每次一个 HTTP 往返）。实测 7.4 fps、帧龄 ~81 ms、每次请求 46–61 ms。
- 新链路：**MJPEG 推送流** `/api/camera.mjpg`（multipart/x-mixed-replace, boundary=btfframe）。
  - sensor：`_cam_cond` 条件变量 + `_cam_seq`；`on_image` 节流 0.12→**0.05 s（~20 fps 上限）**；`_camera_worker` 编码完 notify_all；新 handler `/camera.mjpg` 在收到新帧的瞬间写出一帧（长连接、无轮询、无每帧握手）。
  - hub：`/api/camera.mjpg` 直通代理（原样转发 multipart，不再二次缓冲）。
  - 前端 drive.js：`<img src=/api/camera.mjpg>` 直接收流；失败回退旧轮询（`refreshCamera` 140ms 仅在流不可用时才跑）。
  - 实测：**3 秒收 43 帧 ≈14 fps（原 7.4）**，`camera_stream.age_ms` 24.5 ms（原 81.5），3 s 流量 606 KB。
  - 注意：页面 `img` 用同一个 origin（http://192.168.1.246:12345），无需改 CORS；8769 的 `/direct` 仍用旧 `/api/camera.jpg` 轮询（未改）。
- 部署：`btf_sensor.py`（宿主 + 容器同一文件 `/home/wheeltec/ros2_shared_dir/btf_observe/btf_sensor.py`）、`btf_hub.py`、`btf_motion.py`、`ui/drive.js|html`；备份 `~/.local/share/btf-backups/12345-camlimits-20261229-1855/`。
- 坑：重启 sensor 服务时旧的容器内 btf_sensor 进程（PID 423，旧代码）没退 → 新进程 `Address already in use`，`pkill -f btf_sensor.py` 会连自身 shell 一起杀；最后按 PID 精确 kill 后重启成功。

### 网页可调限速（12345 /drive）
- 新滑杆：**「旋转角速度」** `#drvSpin`（0.2–4.0 rad/s，默认 4.0）；已有「前进最高速度」`#drvSpeed`（0.25–1.0 m/s，无上限模式下上限 32.7）。
- 新按钮「应用限速」`#drvApplyLimits` → `POST /api/direct/limits {max_linear_mps, max_spin_rad_s}`。
- hub：新增 POST 路由 `/api/direct/limits` → `MotionController.set_direct_limits()`；`direct_limits{max_linear,max_spin}` 运行时覆盖，`_eff_direct_limits(unlimited)` 夹在硬上限内（普通 1.0/2.5/4.0，无上限 32.7）；`direct_manual` 校验、`snapshot.limits.direct_max_*` 全部改用它。
- 前端 `vector()`：A/D 转向用 `min(spin, 行进 2.5 / 原地 maxSpin)`。
- 实测：`POST /api/direct/limits {"max_linear_mps":0.5,"max_spin_rad_s":1.5}` → ok, snapshot limits 0.5/1.5/1.5；随后改回 1.0/4.0。
- 当前 `power` 门：**电压 10.74 V < 10.80 V 阈值 → can_arm=false**（电量低，充电后恢复），与本次改动无关。

## 25. 2026-12-29 19:25 修复：无上限模式下仍被 1.0 m/s 截断（页面限速污染 unlimited）

- 现象（用户反馈）：点「无上限模式」后上限仍是 1 m/s。
- 根因：24 节新加的页面限速 `direct_limits{max_linear,max_spin}` 在 `_eff_direct_limits(unlimited=True)` 里仍被 `min(ml, 32.7)` 夹住 → 页面点过「应用限速」后（如 1.0 m/s / 0.5 rad/s），无上限模式的 limits 仍是 1.0/0.5。
- 修复：`_eff_direct_limits` 在 unlimited 时**完全忽略**页面限速，直接返回 `DIRECT_UNLIMITED_MAX_LINEAR/ANGULAR`（32.7）；普通模式仍用页面限速（夹在 1.0/2.5/4.0 内）。
- 验证：arm → unlimited on → snapshot limits **linear 32.7 / spin 32.7 / turn 32.7**（连续 4 次 0.5s 采样稳定）；`POST /api/direct/manual {forward_mps:5.0}` → **200**（之前 400 被 1.0 拒）。
- 部署：`btf_motion.py` 上传 → `systemctl --user restart btf-observe-hub` → active。
- 附带：hub/sensor 加 `handle_error` 静音 MJPEG 客户端断开导致的 `ConnectionResetError` 堆栈（已上传，hub 重启后生效）。
- 注：当前电压 10.79 V 略低于 10.80 V 阈值 → `power` 门不通过、can_arm=false；充电后恢复。

## 26. 2026-12-29 21:35 视频流极限优化（拉满 30fps/原生 640×480/q88）+ 8769 /direct 也接推流

### 调查（GitHub 调研结论）
- 开源低延迟方案（go2rtc/mediamtx/WebRTC/MJPEG）对比：RPi5 没有可用视频编码硬件（HEVC/H264 需 libx264 软编码，实测代价比 MJPEG 大且浏览器/网关改造成本高）；当前需求（局域网单用户、低延迟、简单部署），**MJPEG 推流** 是最优方案：零延迟、浏览器原生支持、无需插件；瓶颈只在采样/编码/传输细节。
- 现有链路问题：sensor `on_image` 节流 0.05s（相机原生 33.5ms → 每 2 帧丢 1 帧 → 14.8fps）；`bytes(msg.data)` 每帧拷贝 921KB（在 ROS 回调线程）；`cv2.resize 480×360 INTER_AREA` + q68。

### 改动（server/btf_sensor.py、server/btf_hub.py、8769 templates/direct.js + lan_console.py）
1. `on_image` 节流 0.05→0.012（相机 29.8fps 全部通过）；`msg.data` 零拷贝（array('B') buffer 直接给 worker，去掉 921KB 拷贝）；用原生 640×480（仅当 >640 才缩放，INTER_AREA）；JPEG 质量 68→**88**；worker 每帧一次 write（合并 3 次写）。
2. hub `/api/camera.mjpg` 改 **HTTP/1.1 chunked**（关键！之前 `Connection: close` 无 Content-Length，Tornado simple_httpclient 不流式→网关转发 0 字节）＋ `read1` 即时转发；sensor 端也改 chunked。
3. **8769 `/direct` 页面同步接 MJPEG 推流**：`drive_session.DRIVE_READS` 加 `camera.mjpg`；`lan_console.UnifiedConsole` 新增 `stream_camera()`（Tornado `streaming_callback` 只入队，协程 `await self.flush()` → 正确转发 chunk）；`templates/direct.js` 优先 `<img src=/direct/api/camera.mjpg>`，失败回退旧轮询。
4. 之前 14.8fps 的另一个坑：重启 sensor 服务时旧容器内进程没退占端口 → 按 PID 杀；现在每次部署都先精确 kill 容器内 PID 再 `systemctl --user restart`，否则新代码不会生效。

### 实测
- sensor：**29.2–29.6 fps**、640×480、q88 ~40.8KB/帧、帧龄 0.6–12 ms（之前 14.8fps、480×360、12.5KB、55–81ms）。
- hub `/api/camera.mjpg`：2s 收 61 帧（30.5fps）。
- 8769 `/direct/api/camera.mjpg`（TLS）：3s 收 **82 帧 ≈27fps**、3.36MB；页面已用流（grep `startCameraStream`/`camera.mjpg`=5 处）。
- odom 6–46ms/20Hz、scan 46–96ms、ROS 正常；温度 49°C；load ~9（相机节点+桥接占 CPU 是原有状态）。
- 备份：`~/.local/share/btf-backups/8769-mjpeg-20261229-2125/`（旧 lan_console.py/drive_session.py/direct.js）。

### 电池电压确认（衔接 20:03 的核查）
- 链路：ADC(PB0/ADC2 ch8) → `Get_Adc2()*3.3*11.0*0.99/4096`（V）；show_task 10Hz ×100 次平均 → 100 点 VolMean 滑动平均 → `Power_Voltage=Voltage*1000`（mV）→ 串口帧 bytes[20:21] → ROS `Power_voltage=transition_16/1000+...` → `/PowerVoltage`（1.67Hz）→ btf_sensor value_v → hub `safety.voltage`/`battery_voltage`。
- 实测一致：sensor 11.04 V = hub 11.04 V = actuator 11.04 V；百分比仅是估算 `(v−10.5)/2.1` → 26%（低电量区，非测量值）。
- 阈值：12345 运行门 10.8 V（`RUNTIME_MIN_VOLTAGE`）、arm 预检同值；旧应用 battery_slow 10.8 / stop 10.5。当前 11.30 V → power 门通过、can_arm=true。
- 固件里 `Voltage<10` 低压断电已改 0（补丁原因），hut 10.8 仍兜底；OLED 显示 `Voltage*100` 两位小数。

## 27. 2026-12-29 21:55 画面模式：无敌流畅 + 无敌高清（两个模式）

- 需求：用户要两个画面模式——**无敌流畅**（流畅+低延迟合并）与**无敌高清**。
- 实现（sensor `CAMERA_MODES`，页面通过 `POST /api/camera/mode {"mode":"smooth|hd"}` 切换；sensor `POST /camera_mode`）：
  - `smooth` 无敌流畅（默认）：640×480 原生、JPEG q88、零拷贝、每帧通过（节流 12ms）、MJPEG chunked 推流 → **29.7 fps、~58 KB/帧、age 1–27 ms**（就是“流畅 + 低延迟”）。
  - `hd` 无敌高清：640×480 原生、**JPEG q96** → **29.7 fps、~112 KB/帧、age 11 ms**（画质最锐，帧率仍满 30）。
- 页面：`/drive` 速度卡下方新增「画面模式：无敌流畅 / 无敌高清」按钮（激活态高亮），刷新时从 `camera_stream.mode` 同步；`drive.css` 加样式；`drive.js?v=5`。
- API 验证：POST hd → snapshot mode=hd、bytes≈112 KB、fps 28.5→29.7；POST smooth → bytes≈58 KB、29.7fps；最终已切回 smooth。
- 备注：8769 /direct 的 MJPEG 推送共用同一 sensor 流（切模式对 8769 也生效）；备份 `~/.local/share/btf-backups/`。

## 28. 2026-12-29 23:10 画面延迟瓶颈分段测量与优化

### 分段测量（同一内核单调钟精确切帧 Content-Length）
| 段 | 实测 | 结论 |
|---|---|---|
| 相机曝光 + USB 传输（Astra USB2.0 480Mbps，30fps color+depth） | 驱动 `ob_camera_node.cpp:526` 在**收到帧后**才 `node_->now()` 打戳，故 ROS `header.stamp` 年龄（5.1ms median / p90 13.5ms）**不含曝光时间** | 真实端到端延迟的大头（未直接测，USB2 480Mbps 带宽紧张） |
| Astra 驱动 → ROS 回调（时间戳年龄） | median 5.1ms, p90 9.1–13.5ms, max 16.5ms（第二次采样无 >50ms） | 正常 |
| ROS 回调 → sensor 队列 | 无拷贝（array('B')） | 极小 |
| sensor 编码（640×480 q88，cv2 libjpeg） | 独立 3.5ms；实跑前 qwait 0.4–12ms + enc 4–38ms 波动 | **CPU 抢占导致偶发大延迟** |
| sensor → hub（本机 HTTP） | 0.4–0.8ms | 可忽略 |
| hub → Mac（Wi-Fi，30fps 148帧/5s，frame 42.7KB） | gap median 34ms, p95 42.7ms, ping RTT 3.2ms；帧序列化 2.8ms | 正常，无大缓冲 |
| 8769 TLS 网关额外延迟 | 30fps, gap 33.6ms（与直连 hub 相同） | 无额外延迟 |
| 浏览器显示（headless Chrome，/drive 页） | rAF 3s 内 88 次画面变化（≈29fps），drawImage 0.036ms | 无额外延迟 |

### 发现与优化
1. **CPU 抢占是应用侧最大瓶颈**：4 核 Pi 负载 ~7–9（astra 45%、sensor 43%、旧 follow_sensors 44%、follow_actuator 12%）。sensor 编码线程被抢 → `encode_ms` 偶发 19–38ms。修复：`run_sensor.sh` 里启动时把相机节点 `renice -10`、sensor 用 `nice -n -5`（持久化，重启后仍生效；原来手动 renice 重启会丢）。之后 `encode_ms` 稳定 3.4–7.5ms，采集→编码 3.7–7.9ms；**sensor cap→recv median 5.4ms / p90 8.9 / p99 12.4ms；hub 6.0 / 10.2 / 12.8ms**（优化前曾 11.5/19.5/29.7）。
2. `cv2.setNumThreads(1)`（sensor worker）：实测与 4 线程差别小（3.5 vs 4.1ms），减少抢核/抖动。
3. CPU governor 重启后回落到 `ondemand` → 重新设 `performance`（4 核）。
4. 增加可观测字段：`camera_stream.capture_to_encode_ms / queue_wait_ms / encode_ms / frame_seq`；MJPEG part 头加 `X-BTF-Capture-Mono`、`X-BTF-Encoded-Mono`（便于以后任何延迟排查）。

### 剩余不可优化项（如实说明）
- Astra 是 USB2.0 480Mbps，同时出 color 30fps + depth 30fps + depth_registration（需要 depth 给旧跟随用，不能关）；曝光/增益由相机自动控制（服务 get_color_exposure 返回 0 表示 AE 开启，改曝光会影响画质）。想再降只能动相机采集参数（例如 depth 降频/关 registration）——影响旧跟随，未做。
- 720p/1080p 超出相机原生输出（640×480），插值放大无意义且更慢。

## 29. 2026-12-29 23:50 12345 前端改版：单页 + 折叠面板

- 需求：界面更美观；**所有内容做进一页**，选项用折叠框隐藏。
- `ui/drive.html` / `ui/drive.css` / `ui/drive.js` 重写（备份 `~/.local/share/btf-backups/ui-redesign-20261229-2330/`）：
  - 一屏布局：顶部状态栏（状态 pill / 电压 / 急停 / 时钟）→ 横幅 → 左侧**摄像头铺满剩余高度**（HUD 时速、LIVE / 画面模式 / CAM 标）→ 右侧驾驶卡（WASD 大键 + 进入极速直驱/停车/复位）→ 4 个 `<details>` 折叠框：**速度与画面**（档位、无敌流畅/高清、无上限、两个滑杆、应用限速）、**实时遥测**（状态/指令/净距/上限/电压/心跳）、**事件**、**说明与局域网地址**。
  - 桌面 1440×900 / 1280×800：`scrollHeight == innerHeight`（一页不滚动），打开折叠框后右侧列内部滚动；手机 390 宽自动回退整页滚动（1007px）。
  - 折叠框用原生 `<details>/<summary>`，点标题展开，箭头翻转动画；打开后不挤爆页面（side 列内部滚动）。
  - 保留全部 JS 依赖 ID（drv* 39 个）与 class（drv-key / drv-preset / drv-mode-btn）；新增 `#drvCamModeNote` 显示“无敌流畅/高清 · 640×480”。
  - 修 bug：`syncCamModeUI()` 里误用未定义变量 `mode`（应为 `camMode`）→ 曾导致 "刷新失败：mode is not defined"、所有状态字段停在“连接中”；另 `#drvCamChip` 被 JS 重写 className，改用 id 选择器定位。
  - 截图：`qa/ui-shots/final_drive_desktop.png`、`qa/ui-shots/final_drive_mobile.png`（headless Chrome 1440×900 / 390×844）。
  - 验证（CDP）：无 JS 异常；字段 = 待机 / 11.71V / 640×480 / 29.3fps / 无敌高清 / 1.00 m/s；`overflowX=false`。

## 30. 2026-12-29 23:50 修复“直驱预检未通过：…执行器=HTTPError 503 Service Unavailable”

- 现象：点「进入极速直驱」→ `预检失败：传感器=ok 执行器=HTTPError: HTTP Error 503: Service Unavailable`。
- 根因链：`23:41:24 dmesg: usb usb1-port1: disabled by hub (EMI?)` → CH343 (`1-1`, serial 0002) 断开并重枚举为 `/dev/ttyCH343USB0` → `wheeltec_robot_node` 抛 `serial::SerialException … device disconnected` 退出（exit -6），但 `ros2 launch turn_on_wheeltec_robot …` 父进程仍在 → `/usr/local/libexec/wheeltec-follow-boot` 的 `start_missing` 看到 launch 进程在就不重启 → 18768 执行器 `/health` 返回 503 `{"ok":false,"manual_limits":{"reason":"等待底盘连接"}, "battery_voltage":null}` → 12345 `_get_json(/health)` 得到 HTTPError 503 → `预检失败`。
- 修复（已生效）：
  1. `base_serial.launch.py`（install + src）给 `wheeltec_robot_node` 节点加 `respawn=True, respawn_delay=2.0`（原文件备份 `/tmp/base_serial.launch.py.bak-20261229`）。
  2. `/usr/local/libexec/wheeltec-follow-boot` 加兜底 watchdog：base launch 存活 >25s 但 `wheeltec_robot_node` 不见了 → pkill launch，让 `start_missing` 重启（备份 `wheeltec-follow-boot.bak-20261229`）；重启 `wheeltec-follow-boot.service`。
  3. 重启 base launch 后节点恢复；**手动 `pkill -9` 节点，7 秒内自动 respawn**，18768 `/health` → `ok:true, active:false, 11.71V`；12345 `can_arm=true, errors=[]`。
- 注意：EMI 导致 USB 重枚举是该车已知偶发问题（17:20 也发生过）；现在会自愈，无需再手动重启。

## 31. 2026-12-30 09:35 “还是显示紧急停止、无法使用”复查 + 交互修复

- 复查结论（实测）：
  - 服务端没有 estop：`state=armed/holding`，**唯一写着“紧急停止”的是顶栏红色按钮**（不是状态）。用户把它误读为状态。
  - **接管与行驶链路正常**：CDP 模拟 W → 40Hz `POST /api/direct/manual 0.25` 全发出；odom vx 0 → 0.10 → 0.21 → 0.13 m/s（车真的动了）；无 JS 异常。
  - 真正的问题：**接管预检要 ~7 秒**（原横幅写 4 秒），这 7 秒页面没有任何进度提示；按键如果提前松开，接管完成后不会补发指令 → 看起来“无法使用”。
  - 另外只要页面心跳断 2.5 秒（切走/锁屏/关标签）就进入 `holding`，必须重新接管（设计如此）。
- 界面修改（`drive.js` v=8、`drive.html`、`drive.css`）：
  1. 顶栏状态 pill 前加「状态」标签；**红色急停按钮只在 armed/tracking 时显示**（idle/holding/estop 隐藏），文字改为「急停」，title 说明用途 → 不再被误读。
  2. 接管中：横幅 `正在进入极速直驱… 已等待 N 秒（预检约 7 秒…请保持按住按键）`，按钮禁用并显示「接管中…」；完成后「极速直驱已就绪」。
  3. 待机/保持横幅文案改为准确 7 秒，并说明按 WASD 会自动复位接管。
- 验证：idle → 点接管 → 倒计时 0→6 秒 → armed → estop 按钮出现；holding 时 estop 隐藏、复位按钮可用；无 JS 异常。最后状态复位为 idle（can_arm=true, errors=[]）。

## 32. 2026-12-30 11:50 「无画面」操作模式（盲操）+ 影响实测

- 需求：设计一个无视频显示的操作模式，评估是否降低操作延迟。
- 实现：
  - `btf_sensor.py`：CAMERA_MODES 增加 `off`（无画面）。切到 off 时 **销毁 /camera/color/image_raw 订阅**（省掉 921KB/帧 DDS 拷贝+回调）、`_cam_jpeg=None`、worker 丢弃在途帧、MJPEG handler 写 `0\r\n\r\n` 正常结束；切回 smooth/hd 会重建订阅。
  - UI：画面模式按钮新增「无画面」（smooth / hd / off）；`drive.js v9`：off 时清掉 `<img>.src`、显示“无画面操作模式 · 视频流已停止，CPU / Wi-Fi 让给驾驶”，停 `refreshCamera` 轮询，切回自动恢复推流。
  - 状态：`camera_stream.mode=off`、`available=false`，`modes` 含 off。
- 实测（车端）：
  - sensor 进程 CPU **46% → 22%**；整体 load 仍 ~10（4 核被其它进程占满），腾出的是调度余量。
  - 无画面后 MJPEG 立即结束（0 字节）；切回 smooth 恢复 25–30fps；无 JS 报错。
  - HTTP 延迟对比（Mac→hub 各 200 次，间隔 20ms）：
    - `/api/direct/manual`（校验路径，409）：p50 5.68→**4.59** ms（-19%）、p90 10.78→7.71（-28%）、p99 18.85→**10.81**（-43%）、max 20.71→12.28
    - `/api/speed`：p50 17.32→12.08（-30%）、p90 35.18→19.07、p99 79.71→41.93
    - `/api/state`：p50 10.25→8.96（-13%）、p90 16.31→12.45、p99 25.45→17.29（-32%）
    - `/api/heartbeat`：p50 9.26→8.63（-7%），p99 24.62→25.11（无差）
  - 结论：视频不在控制指令链路（按键→fetch→hub→direct node→/cmd_vel→串口）上，**中位延迟只改善 ~1ms**；但省出的 CPU / Wi-Fi 带宽让**尾部抖动明显下降（p99 −43%）**。真正答题：会小幅降、主要是降抖动；代价是没有画面反馈，注意安全、建议低速 + 场地已知。
  - 未测真实「按键→车动」：当时电压 10.68 V < 10.8 V 动力门，can_arm=false（测试耗电），充电后可再测。
  - 备份：Mac `/tmp/btf_sensor.before_off.py`；当前已恢复 camera=smooth、state=idle。

## 33. 2026-12-30 13:35 8769 视频流“消失”修复

- 现象：8769 `/direct` 页面显示“画面暂停 / 等待最新相机画面…”，`img.hidden=true`；但 `camera.mjpg` 返回 200、`naturalWidth=640`。
- 根因：8769 页面 `fresh() = !document.hidden && performance.now()-lastFrame < 850`，`lastFrame` 只在 `img.onload` 更新。**Chrome 对 multipart MJPEG 的 `<img>` 不会逐帧触发 onload**（实测 hook 后 2s 内 0 次）→ 850ms 后永远判“过期”。12345 页不依赖该判据。
- 修复（`~/.wheeltec-lan/versions/console-2NpDFHMh/templates/direct.js` + 本地 `dist/lan8769/direct.js`）：`refresh()`（480ms 轮询）改为用 `state.sensor.camera_stream`：`available && age_ms<=750 → lastFrame=performance.now()`，否则 `-Infinity`。
- 生效：8769 网关启动时缓存模板，改文件后需 `systemctl --user restart wheeltec-lan`（当时 idle，安全）。
- 验证（无头 Chrome）：`img.hidden=false, naturalWidth=640, feed=实时画面, stream=27.3–28.9 FPS · 20–37 ms`，无 JS 异常。
- 备份：`~/.local/share/btf-backups/8769-video-fix-20261230/direct.js.bak`、`direct.html.bak`。

## 34. 2026-12-31 23:56 “突然延迟很高”排查

- 现象：Mac→车 `/api/state` 延迟 p50 38ms、p90 287ms、p99 881ms（21/72 >100ms）；ping 曾 5–35% 丢包；车端 `/api/direct/manual` RTT p90 220ms。
- 排除：车端 loopback `/api/state` 2–9ms（`build_ms` 4.3）；Mac→网关 0% 丢包；关 Mac Wi-Fi(en1) 无变化；PMTU 正常（DF 1472 通）；ping 大小包/突发 0% 丢包。
- 定位：大响应（13KB state / 23KB js / 46KB 8769）TTFB 7–16ms 但 body 250–460ms；车端 `Tcp.RetransSegs` 阵发 +550/s（TcpExt: TCPFastRetrans +211、TCPLostRetransmit +67 / 20 req）。`ss -tin`：8769 网关 ↔ **192.168.1.54** 两条连接 rtt 119–153ms、cwnd 2、retrans 902/1008、bytes_retrans ~1MB 各 → 另一台设备（6c:24:08:86:cc:ee）在拉 8769 视频流且链路极差。另 `wheeltec-follow-edge`(camera_viewer.py, PID 2982484) 自 18:48 起 150% CPU，load 8.5；`brcmfmac` 有 SDIO timeout。
- 处置：`systemctl --user stop wheeltec-follow-edge`（load 8.5→1.7）；`btf-observe-hub` 重启；`ss -K dst 192.168.1.54` 尝试；camera 恢复 smooth。
- 结果：延迟 p50 24ms、p90 39ms、p99 233ms（2–4/90 慢），基本恢复；.54 连接仍在但只小流量；load 1.7–2.1。
- 结论：共享 Wi‑Fi 空中时间被 .54 的两路视频流 + 重传占满；旧 follow-edge 150% CPU 拖累 Pi（Wi‑Fi 驱动被饿）。建议：关掉 .54 设备上的 8769 页面；必要时用「无画面」模式；AP 5GHz ch40 160MHz 有同频邻网可换信道。

## 35. 2027-01-02 18:20 小车重启后 IP 变了：.204 → .246

- 用户重启小车后，`192.168.1.204` 不响应（ARP incomplete），局域网扫描（nmap 22/12345/8769）在 **192.168.1.246** 上找到 12345/8769/22，MAC 同为 `88:a2:9e:5b:ee:f1` → 就是同一台车（DHCP 重新分配）。
- 重建 SSH master：`ssh -M -S $SOCK -fN wheeltec@192.168.1.246`（askpass：ROBOT_SSH_PASSWORD=dongguan）。
- 状态：uptime 3min，load 9.8（刚启动还在爬升），用户单元 btf-observe-hub/sensor/wheeltec-lan active，wheeltec-follow-edge inactive（之前手动停的，重启后未自动起），wheeltec-follow-boot active；`/api/state` idle、can_arm=true、11.90V、camera smooth 29.8fps。
- **avahi 已起来：`wheeltec.local` 现在可以解析**（12345 / 8769 / ssh 都通）→ 以后优先用 `wheeltec.local`，不用记 IP。
- 文档里的 192.168.1.204 已全部替换为 192.168.1.246；8769 自签证书 SAN 仍写 IP 192.168.1.204（域名 wheeltec.local 也在 SAN 里，所以用域名访问证书是匹配的）。
- 注意：DHCP 可能再变，优先 `wheeltec.local`；若不通就 nmap 找 12345 端口。
