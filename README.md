# WHEELTEC C30D 极速直驱控制台

> 分支：**`firmware/c30d-stm32-unlimited`**（基于 `ltwxxx/wheeltec-c30d-yolo-follow` 的 `main`）

把 C30D 变成一台可以用浏览器直接开的「极速直驱」小车：

- **12345 直驱控制台**（`/drive`）：单页一屏，实时摄像头 + WASD + 可调限速 + 安全门；
- **8769 `/direct`**：原网关里的直驱页，同样能接管、开无上限、看 MJPEG；
- **STM32 解除限速固件**：速度上限 3.5 → 12 m/s、PWM 满量程、取消加速斜坡、关掉 10 V 低压断电；
- **摄像头链路**：640×480 @30fps 的 MJPEG 推流，三档画面模式（无敌流畅 / 无敌高清 / 无画面）；
- **完整实测记录**：`docs/test-result.md`（§1–33）与 `CHECKPOINT.md`。

> 原主线（人物跟随 / 房间找物 / 遥控建图）的文档仍保留在 `docs/`，见文末「原主线」。

---

## 1. 快速开始

| 入口 | 地址 | 说明 |
|---|---|---|
| **12345 直驱控制台** | `http://wheeltec.local:12345/drive`（或 `http://192.168.1.246:12345/drive`） | 推荐。`/` 同 `/drive` |
| 8769 `/direct` | `https://192.168.1.246:8769/direct` | 原网关直驱页（自签 HTTPS 证书） |
| 8769 控制台 | `https://192.168.1.246:8769/` | 原控制台（遥控/建图等） |

**驾驶步骤**

1. 打开 `http://192.168.1.246:12345/drive`，确认状态是「待机」；
2. 点 **「进入极速直驱」** → 预检约 5–8 秒（横幅显示倒计时，按钮变「接管中…」）；
3. 状态变 **「极速直驱 · 已接管」** 后按住 **W / A / S / D**（或方向键）行驶，**松开即停**；
   - W/S 前进后退，A/D 原地转向；W+A / W+D 行进转向；
   - 默认上限：前进/后退 **1.0 m/s**、行进转向 **2.5 rad/s**、原地旋转 **4.0 rad/s**；
4. 「速度与画面」折叠里可以调 **最高速度 / 旋转角速度**、切 **画面模式**、开 **无上限模式**；
5. 停下 → 「停车并释放控制权」；急停 → 顶部 **「急停」**（只在驾驶中显示）→ 需「复位保持」后重新接管。

> 界面是**单页一屏**：左摄像头、右驾驶卡；「速度与画面 / 实时遥测 / 事件日志 / 帮助」都是折叠面板。

**画质三档**（`速度与画面` → 画面模式）

| 模式 | 参数 | 说明 |
|---|---|---|
| 无敌流畅 `smooth` | 640×480, JPEG q88, 30fps, ~42 KB/帧 | 默认，延迟最低 |
| 无敌高清 `hd` | 640×480, JPEG q96, 30fps, ~82 KB/帧 | 更清晰 |
| 无画面 `off` | 停视频 | 盲操：不订阅图像、不编码、不传 MJPEG，CPU/Wi-Fi 让给驾驶 |

**无上限模式**：解除全部软件限速（纯遥控，没有距离/净空自动停车），只受串口协议上限 **±32.7 m/s / ±32.7 rad/s** 与电机/电池物理极限约束。开之前有二次确认；**此时速度滑杆上限会变成 32.7，不要把滑杆拖满**。`停车 / 急停 / 心跳丢失` 后自动回到普通 1.0 m/s 上限。

---

## 2. 安全模型（必读）

| 保护 | 行为 |
|---|---|
| **页面心跳** | 页面每秒 `POST /api/heartbeat`；**2.5 s 无心跳 → 自动停车 → `holding`**（页面写「已停车 · 保持」）。切标签页 / 锁屏 / 关页会触发 |
| **急停** | `POST /api/estop` → `/stop` + 释放控制权 → **`estop` 锁存**；之后所有指令 409，必须 `POST /api/reset`（页面「复位保持」） |
| **恢复** | `holding` 时按一次 W/A/S/D 或点「进入极速直驱」会自动 `reset` 并重新接管（约 5–8 s，期间请保持按住按键）；`estop` 必须先复位 |
| **5 个安全门** | `actuator`（`/cmd_vel` 发布者唯一）、`old`（旧执行器 idle）、`lease`、`sensor`（LiDAR ≤350 ms、odom ≤500 ms）、`power`（≥10.8 V）—— `can_arm` 要求全绿 |
| **电压** | 预检与运行时都是 **10.8 V**（`RUNTIME_MIN_VOLTAGE`）；旧跟随另有 10.5 V 低电锁存。电压低于 10.8 V 时 `can_arm=false` |
| **`/cmd_vel` 契约** | 直驱时发布者必须恰好是 `/codex_follow_actuator` + `/btf_direct_drive`，订阅者 `/wheeltec_robot`；不一致会被「直驱安全拦截」 |
| **直驱模式 = 纯遥控** | 不再按雷达距离/净空自动停车（净距只显示）；只保留急停、心跳、电压、传感器、旧执行器、显式停车保护 |
| **无上限模式** | 只在当前直驱会话有效；**没有**距离保护；`stop/estop/心跳丢失` 后自动关闭 |
| **固件** | 已关闭 10 V 低压断电（`Turn_Off()` 阈值改 0 V）→ **电池过放没有固件保护**，看电压，≥10.8 V 才能 arm |

界面上的「急停」按钮**只在已接管（armed）时显示**——它是按钮，不是状态；状态看左上角的胶囊（`待机` / `极速直驱 · 已接管` / `已停车 · 保持` / `急停锁存`）。处于 `holding` / `estop` 时它不显示，属正常。

---

## 3. 架构

```mermaid
flowchart LR
    B["浏览器 /drive"] -->|HTTP :12345| H["btf_hub.py<br/>12345 网页 + API + MJPEG 代理"]
    H --> M["btf_motion.py<br/>状态机 + 安全门 + 限速"]
    M -->|"HTTP :18813 /command"| D["btf_direct_node.py<br/>直驱节点（docker codex-camera-live）"]
    D -->|"/cmd_vel"| R["wheeltec_robot_node"]
    R -->|"串口 /dev/ttyCH343USB0"| STM["STM32F407 · unlimited 固件"]
    S["btf_sensor.py :18812<br/>激光 / 里程计 / 电压 / 相机"] --> H
    S -->|"/snapshot"| H
    G["8769 网关 /direct"] -->|HTTP| H
```

- **状态机**：`idle`（待机）→ `armed`（已接管，backend=`direct`）→ `holding`（心跳丢/安全拦截）→ `estop`（锁存）；`/api/reset` → idle。
- **`btf_direct_node`** 只发布 `/cmd_vel`，20 Hz tick + 每条指令立即发布；指令带 TTL（0.30 s），过期自动归零。
- **旧跟随台**在直驱时暂停（`lease`/`old` 门），退出/急停/心跳丢后恢复。
- 相机：Astra RGB → `btf_sensor` 订阅 → 单线程 cv2 编码 → **chunked MJPEG push**（不轮询）→ 12345 直接代理；8769 网关再转一层。

---

## 4. 端口与 systemd 服务

| 端口 | 进程 / 单元 | 用途 |
|---|---|---|
| **12345** | `btf_hub.py` · 用户单元 `btf-observe-hub` | 直驱网页、`/api/*`、`/api/camera.mjpg` 代理 |
| **18812** | `btf_sensor.py` · `btf-observe-sensor`（`run_sensor.sh`） | 传感器桥：scan / odom / 电压 / 相机快照 + MJPEG |
| **18813** | `btf_direct_node.py` · （docker `codex-camera-live` 内） | 直驱 `/cmd_vel` 发布节点（仅 armed 时起） |
| **8769** | `lan_console.py` · `wheeltec-lan` | 原控制台 + `/direct` 直驱页（HTTPS 自签） |
| 18768 | 旧 follow actuator | 旧跟随的速度执行器 / 旧 lease 手动路径（0.25 m/s） |
| 18769 | `wheeltec-follow-edge` | 原控制台相机查看服务 |
| — | `wheeltec-follow-boot`（系统级） | 开机引导循环，拉起缺失的服务 |

车端运行目录：`/home/wheeltec/phone-bt-follow/`（扁平放置 `btf_*.py`、`ui/`、`dist/`）；`btf_sensor.py` 与 `btf_direct_node.py` 同时在 `/home/wheeltec/ros2_shared_dir/btf_observe/` 有一份（docker 里读的是这份）。**改 sensor 要两处都更新。**

---

## 5. HTTP API（12345）

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/`, `/drive` | 直驱单页 |
| GET | `/drive.js`, `/drive.css` | 页面脚本/样式（`?v=N` 断缓存） |
| GET | `/api/state` | 完整快照：`state`、`motion`（mode/backend/limits/safety/logs…）、`sensor`、`actuator`、`gates`、`errors` |
| GET | `/api/speed` | 实时速度（odom `vx_mps`/`wz_rads`，HUD 用） |
| GET | `/api/camera.mjpg` | 低延迟 chunked MJPEG 流（`multipart/x-mixed-replace`） |
| GET | `/api/camera.jpg` | 单帧 JPEG（兜底） |
| GET | `/api/health` · `/api/readonly` | 健康检查 / 只读快照 |
| POST | `/api/direct/arm` | 接管：停旧台 → 停旧执行器 → 起直驱节点（约 5–8 s 预检） |
| POST | `/api/direct/manual` | `{"forward_mps":…,"turn_rad_s":…}` —— 40 Hz 持续发；直驱唯一的行驶入口 |
| POST | `/api/direct/limits` | `{"max_linear_mps":…,"max_spin_rad_s":…}` 页面限速 |
| POST | `/api/direct/unlimited` | `{"on":true\|false}` 无上限模式（需已 armed） |
| POST | `/api/camera/mode` | `{"mode":"smooth"\|"hd"\|"off"}` |
| POST | `/api/stop`, `/api/direct/stop` | 停车并释放控制权 |
| POST | `/api/estop` | 急停锁存 |
| POST | `/api/reset` | 从 holding / estop 复位到 idle（不会自动接管、不会恢复运动） |
| POST | `/api/heartbeat` | 页面心跳（也刷新 `heartbeat_age_s`） |
| POST | `/api/manual`, `/api/arm`, `/api/settings` | 旧 lease 路径（界面已不用；`/api/manual` 0.25 m/s 级） |

所有控制路由都算一次心跳；`POST` 出错返回 `{"ok":false,"error":"…"}` + HTTP 4xx/5xx（409 = 状态不允许，503 = 预检失败）。

---

## 6. 目录结构（本分支新增 / 关键文件）

```text
server/
  btf_hub.py          12345 HTTP 服务：页面、/api/*、MJPEG 代理
  btf_motion.py       直驱状态机 + 安全门 + 限速 + 心跳/急停/复位
  btf_sensor.py       18812 传感器桥（scan/odom/电压/相机，smooth|hd|off）
  btf_direct_node.py  ROS2 直驱节点：/cmd_vel（18813 HTTP 控制面）
  btf_ble_periph.py   旧 BLE 外设脚本（未启用）
ui/
  drive.html|js|css   12345 单页直驱控制台（v9）
  control.css|styles.css
dist/                 车端部署副本（btf_*.py、ui/、lan8769/direct.js、service/、run_sensor.sh）
dist/lan8769/         8769 /direct 页面的 JS（模板内联源）
firmware/
  c30d-stm32-unlimited/  官方 Keil 工程 + 已打补丁的 BALANCE/balance.c
  unlimited-build/        GCC 构建产物 WHEELTEC-unlimited-gcc.{hex,bin,elf,map}
  tools/stm32_isp.py      纯 pyserial 的 AN3155 ISP 烧录客户端
  backup/                 原厂 hex / 整片读回备份
  README.md · BUILD.md    固件改动说明 / GCC 构建与烧录
docs/test-result.md    逐次实测记录（§1–33，含所有数字）
CHECKPOINT.md          恢复检查点（当前结论 / 未完成项）
qa/final_drive_desktop.png · final_drive_mobile.png   12345 页面截图
```

---

## 7. STM32 固件：解除限速（unlimited）

源码：`firmware/c30d-stm32-unlimited/`（WHEELTEC 官方 `R550_C30D(2.0)_Mini` 工程，STM32F407ZG / FreeRTOS，只改 `BALANCE/balance.c` 13 处）。
产物：`firmware/unlimited-build/WHEELTEC-unlimited-gcc.bin`（123684 B，sha256 `59de92a2…5e048`），已烧录并实车验证。

| 改动 | 原值 | 新值 | 效果 |
|---|---|---|---|
| `Drive_Motor()` amplitude | 3.5 m/s | **12.0 m/s** | 车轮目标速度限幅取消 |
| `Limit_Pwm` / PI 输出钳制 | 16700 | **16799** | PWM 满占空比（TIM1 ARR） |
| `Smooth_control()` step | 0.01 | **0.6** | 取消加速斜坡（100 Hz 下 ≈60 m/s²） |
| `Turn_Off()` 低压断电 | 10 V | **0 V** | 关闭低压断电（`EN`/`Flag_Stop` 仍能停） |

- **GCC 构建**：`firmware/BUILD.md`（Arm GNU Toolchain 16.2.Rel1，`gcc_build/build.sh`；修了复位向量 `.data/.bss` 初始化与 TIM1 未初始化字段导致右轮不转的 bug）。
- **烧录**：板子 USB Type‑C = 第二个 CH9102（USART3，DTR/RTS 一键下载，76800 8E1），`firmware/tools/stm32_isp.py`；**先整片读回备份再擦写**。原厂备份在 `firmware/backup/`。
- **风险**：低压断电关闭后电池可能过放；无斜坡起步可能打滑/过流；12 m/s 只是不再被固件提前钳制，真实最高速取决于电机/电池/机械。详见 `firmware/README.md`。

---

## 8. 相机与延迟（实测）

- MJPEG **分块推流**：每帧带 `X-BTF-Capture-Mono` / `X-BTF-Encoded-Mono` 头；采集→送达浏览器中位 ~5–6 ms（p99 ~12–13 ms），30 fps 帧间隔 33.6 ms。
- 两档画质（smooth/hd）+ 无画面 `off`：off 时 sensor **销毁图像订阅、不编码、MJPEG 正常结束**，切回自动重建订阅。
- 实测（`docs/test-result.md` §32，Mac→hub 各 200 次）：

| 指标 | smooth（有视频） | off（无画面） |
|---|---|---|
| `POST /api/direct/manual` p50 | 5.68 ms | **4.59 ms** |
| 同上 p99 | 18.85 ms | **10.81 ms** |
| `/api/state` p99 | 25.45 ms | 17.29 ms |
| `/api/speed` p50 | 17.32 ms | 12.08 ms |
| sensor 进程 CPU | 46% | **22%** |

**结论**：视频不在控制指令链路上（按键→fetch→hub→direct node→`/cmd_vel`→串口），所以**中位延迟只差 ~1 ms**；无画面释放 CPU 与 Wi-Fi 后**尾部抖动明显下降（p99 −43%）**。代价是没有画面，建议低速、熟悉场地、有人看着。

---

## 9. 实测摘要

- 直驱链路：CDP 模拟按 W → 40 Hz `POST /api/direct/manual 0.25` → odom 0 → 0.10→0.21 m/s（实车动）；
- 固件方向：forward `vx 0.274` / back `−0.256` / left `wz +0.268` / right `−0.193`；
- 视频：smooth 29.7 fps / hd 29.7 fps / 相机模式切换与恢复；
- 8769 `/direct`：`实时画面` 27–29 FPS · 20–37 ms（修了 Chrome 不逐帧触发 `img.onload` 的 watchdog 问题，见 §33）；
- 交互：接管倒计时（7 s）、急停只 armed 时显示、holding/estop 提示文案、`无上限` 残留限速修复等（§25、§31）。
- 全部记录：`docs/test-result.md` §1–33；检查点 `CHECKPOINT.md`。

---

## 10. 部署与重启（车端）

```bash
# 12345 hub（改 btf_hub.py / btf_motion.py 后）
ssh wheeltec@192.168.1.246 'systemctl --user restart btf-observe-hub'
# sensor（改 btf_sensor.py 后：两处文件都要 scp，先杀容器里的旧进程再重启单元）
# 8769 网关（改 direct.js 模板后——进程启动时缓存模板，必须重启）
ssh wheeltec@192.168.1.246 'systemctl --user restart wheeltec-lan'
```

- 部署副本在 `dist/`，车端在 `/home/wheeltec/phone-bt-follow/`；`ui/` 改完**不用重启 hub**（每次读盘 + `Cache-Control: no-store`）。
- 8769 页面模板：`~/.wheeltec-lan/versions/console-2NpDFHMh/templates/direct.js`（改完 `wheeltec-lan` 重启才生效）。
- 备份在 `~/.local/share/btf-backups/`（每次改动前的文件）。
- 页面刷新：改过 JS 用 **Cmd+Shift+R** 强制刷新（HTML 里 `drive.js?v=N`）。

---

## 11. 常见问题

| 现象 | 原因 / 处理 |
|---|---|
| 显示「已停车 · 保持」 | 2.5 s 没收到页面心跳（切标签/锁屏）。按一次 W 或点「进入极速直驱」→ 自动复位+接管（5–8 s，请保持按住按键） |
| 显示「急停锁存」 | 点过「急停」。点 **「复位保持」** → 再「进入极速直驱」 |
| 看不到「急停」按钮 | 它是驾驶中才出现的按钮（armed 时显示）；不是状态。状态看左上角胶囊 |
| `can_arm=false` / 无法接管 | 看 `/api/state` 的 `gates`：常见是电压 <10.8 V（充电）、sensor 过期、旧执行器占用 |
| 8769 没画面 | 已修（`docs/test-result.md` §33）；`Cmd+Shift+R` 刷新 8769 页面；确认 `camera_stream.mode` 不是 `off` |
| 无上限开了但没变快 | 无上限不改滑杆值：还要把「最高速度」滑杆拉上去（上限会变成 32.7）。建议 1–3 m/s |
| 接管要等 7 秒 | 预检（停旧台 → 停旧执行器 → 起直驱节点），横幅有倒计时，属正常 |

---

## 12. 文档索引

| 文档 | 内容 |
|---|---|
| [`docs/test-result.md`](docs/test-result.md) | **逐次实测记录**（§1–33：固件、视频、延迟、UI、故障修复…） |
| [`CHECKPOINT.md`](CHECKPOINT.md) | 恢复检查点：当前结论、未完成项 |
| [`firmware/README.md`](firmware/README.md) · [`firmware/BUILD.md`](firmware/BUILD.md) | 固件改动、GCC 构建、烧录步骤 |
| [`docs/architecture.md`](docs/architecture.md) · [`docs/deployment.md`](docs/deployment.md) | 原系统架构 / 部署 |
| [`docs/小车说明书.md`](docs/小车说明书.md) | 原小车使用说明 |
| `qa/final_drive_desktop.png` · `qa/final_drive_mobile.png` | 12345 页面截图（1440×900 / 390 宽） |

---

## 13. 原主线

`main` 上的原功能（人物跟随、房间找物、遥控建图、RTX 3090 多模态通行等）文档没有删，仍见 `docs/` 与 `validation/`；原 README 的说明要点：Python/Flask + ROS 2 的跟随系统、8769 控制台、YOLO11n/OSNet Re-ID、跟随桥接（18767/18768）、房间地图与禁入区等。本分支只动了直驱相关部分（`server/btf_*`、`ui/`、`dist/`、`firmware/`、`docs/test-result.md`、`CHECKPOINT.md`），未改原跟随代码路径。

---

## 风险与限制

- 12345 与 8769 都**没有鉴权**，同一 Wi-Fi 下知道地址的人都能操作；别接公网。
- 直驱＝纯遥控，**没有**雷达距离自动停车；1.0 m/s 松手后还会滑行约 0.3 m。请在视线内、低速试。
- 无上限模式（32.7）+ 固件解除限速 = 危险组合，随时可能撞/翻；速度滑杆别拖满。
- 固件已关 10 V 低压断电，电池过度放电可能损坏或掉电，务必留意电压（≥10.8 V 才能 arm）。
- 电量百分比是**电压线性估算**（hub：`(V−10.5)/2.1`；固件 App：`(V−9.5)/2.7`，两者不一致），3S 锂电中段电压平台期会「卡在 70%」，不等于真实电量。
- 8769 用自签 HTTPS 证书，浏览器首次访问需信任。
