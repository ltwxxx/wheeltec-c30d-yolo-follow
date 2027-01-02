# 蓝牙直连小车操控 — 设计文档（2026-12-28）

> 目标：操作端 **直接用蓝牙连到小车** 发驾驶指令（WASD 等价），不走 Wi-Fi/路由器/HTTP，降低 2.4G 空口排队与 TCP 重传带来的延迟。
> 现状：小车主控自带 Cypress **BT 5.0 双模**（Classic + BLE）、BlueZ 5.66、**central + peripheral 双角色**、LE 支持 5 个广播实例；当前无配对手柄、无 `evdev`。
> 现有控制面（不动）：`/drive` 网页 → `/api/direct/manual` → `btf_direct_node`（容器内 ROS 节点）→ `/cmd_vel` → STM32。`/api/state.motion.unlimited` 无上限模式（软件上限 32.7 m/s / rad/s）、纯遥控（无距离自动停）。

## 1. 延迟从哪来（先看清问题）

| 段 | 现状（Wi-Fi 网页） | 数量级 |
|---|---|---|
| 按键事件 → JS 发请求 | `drive.js` 每 **90 ms** 发一帧 `/api/direct/manual`（另有 700 ms 的 state 轮询，互不阻塞） | 0–90 ms 抖动 |
| HTTP over Wi-Fi → Hub | Mac→车 RTT 实测 **4.4–18.3 ms**（均值 11.5 ms），JSON 小包，`ThreadingHTTPServer` | ~10 ms + 抖动 |
| Hub 安全校验 + 转给直驱节点 | 每次新开 `urlopen` GET snapshot / health / legacy + POST 18813（都在本机） | ~10–30 ms（树莓派负载高时更大） |
| 直驱节点 → `/cmd_vel` → STM32 串口 | 节点 20 Hz tick + 命令 TTL，命令到达即发；STM32 串口 115200，控制帧 11 字节 | < 1 ms/帧；底盘自身有加速度斜坡（实测 ≈1.2 s 到 0.84 m/s） |
| **合计（人感到的“迟滞”）** | | **主要 = 90 ms 发包间隔 + 10–30 ms 校验，100–150 ms 量级** |

结论：换蓝牙能省掉的是“Wi-Fi 空口 + TCP/HTTP + 90 ms 发包节拍”，能省约 20–60 ms 的真实延迟和大部分**抖动**；底盘自己的加速斜坡（几百 ms 到 1 s）不会因为换链路变快。

## 2. 两条路线

### 方案 A ⭐ 推荐：BLE HID 手柄直连小车（零手机、零网页、可盲操）

小车当 **BLE 主机（central）**，直接连一个便宜的 BLE 手柄（Xbox 新款蓝牙手柄 / 8BitDo / 小米/飞智蓝牙手柄等 HID over GATT），手柄按键 → BlueZ `Device1`/`hog` → **Linux input 子系统 `/dev/input/eventX`** → 我们新增的**车载本地守护进程**直接调 `MotionController` 的同一把锁（不再走 HTTP）。
- 延迟：手柄 BLE 连接间隔 7.5–15 ms（iOS/Android 通常 15 ms），事件到内核 <1 ms，到直驱 < 30 ms；**不需要联网、不需要手机**。
- 按键语义（完全对齐 `/drive`）：左摇杆 Y=前进/后退，X=左转/右转（可切“油门+转向”或坦克式）；十字键=点动；L2/R2=两档速度；**Start=急停，A=进入直驱/复位，B=停车释放**；**LB 无上限模式**（长按 1.5 s 二次确认）。
- 结构：`btf_bt_gamepad.py`（新，宿主机）→ 复用 `btf_motion` 的 `MotionController` 实例（同一进程内，或在 Hub 里加 `btf_bt_bridge` 线程）→ `arm_direct()` / `direct_manual()` / `set_direct_unlimited()`。**不碰旧执行器/旧代码**。
- 安全：手柄断连=指令流停止，TTL 0.5 s 自动零速 + 心跳 2.5 s 自动 hold；跟网页互斥（同一时间只能一个控制源，后到的要等前一个释放）。

### 方案 B：手机 App/网页 通过 BLE GATT 直连小车（手机不连 Wi-Fi）

小车开 **BLE GATT 外设**（BlueZ 5.66 `LEAdvertisingManager1` + `GattManager1`，两个 Custom Service/Characteristic），手机端用 **Web Bluetooth**（Chrome/安卓）或轻量 App 连接：
- Service `0xFF00`：`0xFF01` **Write Without Response** 指令特征：每帧 4 字节 `[seq, fwd_i8, turn_i8, flags]`（前进/后退 −100…100 → 映射到 ±32.7 m/s；turn 同）；`0xFF02` **Notify** 状态：`mode, unlocked, voltage_v, front_m, err_code`（约 5 Hz）。
- 手机侧**必须保留相机画面**：BLE 只有 2.4M kbps 级，不能传 480×360 JPEG 流；画面仍走 Wi-Fi（MJPEG 拉流），只有**控制指令走 BLE**——这就是“避免 2.4G 延迟”的实用形态（控制 15 ms 级、画面照旧 7 fps）。若手机完全不连 Wi-Fi 就没画面（只能盲操或加本地屏）。
- 延迟：连接间隔 7.5–15 ms、Write Without Response、每个包到达即发 /cmd_vel（不等 90 ms 轮询）→ 端到端约 10–25 ms；比 HTTP 好 30–100 ms，抖动显著降低。
- 安全：BLE 侧需配对/白名单（`bluetoothctl` 先 pair/bond，或在特征上只接受已绑定设备），断连 0.5 s TTL 自动零速；同样走 `MotionController.direct_manual` 的电压/LiDAR/旧执行器 idle/心跳门控。
- 限制：Chrome 的 Web Bluetooth 默认不能跑在 `192.168.1.246` 这种 **非 HTTPS 局域网 IP** 上（要 `localhost`/HTTPS）；可加自签 HTTPS 或 `--unsafely-treat-insecure-origin-as-secure`，所以更省事的是配套一个极小安卓 App（或应用市场现成“BLE 串口”App 按帧发）。iOS 需 App（Web Bluetooth 不支持）。

### 方案对比

| | A：BLE 手柄 | B：手机 BLE GATT | 现状：网页 Wi-Fi |
|---|---|---|---|
| 端到端控制延迟 | **~10–25 ms**（且无 90 ms 节拍） | ~10–25 ms | ~100–150 ms、抖动大 |
| 稳定性（抖动） | 极低（本机直连） | 低 | 高（路由器/Wi-Fi 忙时） |
| 需要手机/App | 不需要 | 需要（安卓 Web Bluetooth/小 App；iOS 要 App） | 浏览器即可 |
| 摄像头画面 | 没手机屏幕 → 靠车（或另配屏/手机只看） | 手机仍走 Wi-Fi 看画面 | 有 |
| 实现量 | 小：一个 evdev 读取 + 复用 MotionController | 中：GATT server（D-Bus）+ 手机页/App + 配对流程 | 已存在 |
| 额外硬件 | 一个 BLE 手柄 | 无 | 无 |

## 3. 推荐落地（建议先 A，B 作为“手机直连”的下一期）

1. **直接复用现有控制内核**：新文件 `server/btf_bt_gamepad.py`（宿主机进程，非容器；因 `/dev/input` 在宿主机），以 `MotionController` 为唯一动作入口。可做成一个独立 systemd user unit `btf-observe-bt.service`，或作为 Hub 的可选线程（推荐独立进程，崩了不影响网页）。
2. **读取输入**：BlueZ 配对后的 HID 手柄会生成 `/dev/input/eventX`；宿主机当前没有 `evdev` 库，用 **纯标准库读 `/dev/input/eventN` 结构体（24 字节 `struct input_event`）**即可，无需装包；`wheeltec` 已在 `input` 组，有读权限。先 `bluetoothctl scan on` → `pair <MAC>` → `trust <MAC>` → `connect`，之后手柄按键直接出事件（内核 `hid-generic`/`hid-playstation` 已在内核 6.x 中；实测手柄厂商键码时再标一次）。
3. **控制流（关键，避免 90 ms 节拍）**：守护进程用 **每 10 ms 读取 + 状态变化立即发送**；摇杆持续按住时以 **20–25 ms** 更新 `direct_manual`（TTL 0.5 s 的连续命令，不因间隔 25 ms 而断）；松手/松杆 **立即** 发零速（`_send_direct(0,0)`）。
4. **与网页的仲裁**（同一把 MotionController 锁）：只允许一个控制源。BT 手柄拿到“控制权”时 Hub 的 `/api/direct/arm` 返回 409 “蓝牙手柄控制中”，反之手柄启动前等网页 `mode=idle`。也可让 `/drive` 页面顶部显示“蓝牙手柄已接管”。先做“先到先得 + 手柄有 stop 就释放”。
5. **安全映射**（与现有直驱一致）：`arm_direct()` 预检（旧执行器 idle、`/cmd_vel` 拓扑）→ 手柄就绪后手按 A 才 arm；断连/心跳 2.5 s / 电压 <10.8 / 旧执行器占用 → 立即 `stop/hold`；**无上限模式 = 长按 LB 1.5 s**（二次确认可改为“LB+RB 同时按 1.5 s”）；默认是普通直驱 1.0 m/s；右手柄无权自动改无上限。
6. **延迟验收目标**（可测）：手柄事件到 `/cmd_vel` 发出 P50 < 15 ms；到 STM32 的 `odom.twist.vx` 响应 P50 < 30 ms；对比网页路径 P50 100 ms（被 90 ms 节拍限制）。

## 4. BLE GATT 外设细节（方案 B，供二期实现）

- **广播**：`org.bluez.LEAdvertisingManager1`（实测 `SupportedInstances: 0x05`）注册 `Advertisement`，local-name `WHEELTEC-BT`，service UUID `ff00`；`Discoverable` 需 `bluetoothctl`/`btmgmt` 打开（有 sudo）。
- **GATT 应用**：`GattManager1.RegisterApplication`（`/org/btf/gatt`），一个 service `ff00` 两个 characteristic：
  - `ff01`：`write-without-response`，4 字节 `seq:u8, fwd:i8, turn:i8, flags:u8`；`fwd = round(v_mps/0.2)`（−160…160 以覆盖 ±32 m/s），`turn` 同理 `rad/s/0.1`；`flags` bit0=arm, bit1=stop, bit2=estop, bit3=unlimited, bit4=reset。
  - `ff02`：`notify`，`state[u8], mode[u8], unlimited[u8], voltage_0.1V[u8], front_cm[u8], err[u8]`；5 Hz；让手机/手柄知道是否被安全拦截。
- **鉴权**：外设自己的 GATT 不强制 MITM；通过 **先 `pair/bond`（LE Secure Connections，BlueZ 已支持）并把车机适配器设为 non-discoverable，只有已知手机 MAC 能连** 来限制；或在 `ff01` 首包带 16-bit 会话 token（由 `/api/direct/session` 预取）。
- **命令语义一致**：所有 GATT 写入都调 `MotionController.direct_manual({forward_mps, turn_rad_s})`，所以电压、心跳、旧执行器 idle、`/cmd_vel` 拓扑门控、TTL、急停、无上限开关**全部复用现成实现**，不出现两套安全逻辑。
- **速率**：连接间隔请求 7.5 ms（iOS 15 ms）；一帧 4 字节 + ATT 3 字节，单包即发；来包即 `_send_direct`，不需等定时器。

## 5. 与现有系统边界

- 不改旧 8769/18769/18768 与旧 `wheeltec-follow-boot`。
- 不改现有网页 `/drive` 的行为（新增互斥显示与仲裁）。
- BLE 适配器从“扫描”用途（已删的寻迹）释放出来，New platform 不再扫描外设——现在它可作为被连接端/主机，不会互相干扰。
- `btf_direct_node` 不变（仍 20 Hz 发布 + 0.5 s TTL）；蓝牙侧只是“更快地喂命令”。
- 摄像头仍走原 Wi-Fi MJPEG（`/api/camera.jpg`）；方案 B 只让控制走蓝牙，画面照旧。

## 6. 待确认 / 下一步

1. 选 **A（BLE 手柄）** 还是 **B（手机 BLE GATT）**，或先 A 后 B？→ 建议先 A 打通延迟与安全，再 B。
2. 手柄型号（决定按键码；推荐 Xbox Wireless Controller 蓝牙版或 8BitDo，支持 BLE HID + 标准 keycode）。
3. 无上限模式入口：手柄 **长按 LB 1.5 s**（推荐）或“LB+RB+Start”组合。
4. 若选 B：手机平台（安卓 Chrome Web Bluetooth 还是配套 App），以及是否接受“控制走 BLE、画面仍走 Wi-Fi”。

实现落点：`server/btf_bt_gamepad.py`（A）/ `server/btf_ble_gatt.py`（B 的 D-Bus GATT 外设）+ `btf_motion.MotionController` 现有 `arm_direct/direct_manual/set_direct_unlimited/stop/estop`，并新增 `unit btf-observe-bt.service`（宿主机，wheeltec 用户）。

---

## 7. 2026-12-28 23:15 实现进度（目标：蓝牙管控制、2.4G Wi‑Fi 管图传）

### 7.1 已实现（车端 + Mac 客户端脚本）

- **车端 `server/btf_ble_periph.py`**（部署到 `/home/wheeltec/ros2_shared_dir/btf_observe/btf_ble_periph.py`，root 运行；wheeltec 有 NOPASSWD sudo）：
  - BlueZ GATT 外设（`GattManager1.RegisterApplication` / `LEAdvertisingManager1.RegisterAdvertisement`，均异步注册）+ 广播名 **WHEELTEC-BT**，服务 `0000ff00-…`，写特征 `0000ff01-…`（write-without-response），通知特征 `0000ff02-…`（notify/read，5 Hz + 每次处理后立即通知）。
  - 控制帧 6 字节 `<BBhh>`：seq, flags, forward×10, turn×10。flags：`0x01 drive`、`0x02 arm`、`0x04 stop`、`0x08 estop`、`0x10 reset`、`0x20 unlimited on`、`0x40 unlimited off`。
  - 状态帧 6 字节：last_seq, mode(0 idle/1 lease/2 direct/3 direct+unlimited/4 holding/5 estop/6 tracking), err, voltage_dV, front_cm, flags(unlimited/direct/lease/last_ok)。
  - 全部指令转发到 **现有 Hub HTTP API**（`/api/direct/arm|manual|unlimited|stop`、`/api/estop`、`/api/reset`、`/api/heartbeat`），复用同一套 MotionController 安全门与 TTL，不产生第二份安全逻辑；通知订阅期间每 1 s 发心跳保活；客户端停止通知/断开 → 自动 `/api/direct/stop`；控制帧含 TTL，0.5 s 无新帧自动零速。
  - 广播已 truly 发出（btmon 确认 `LE Set Advertising Data`(flags+FF00)/`Scan Response Data`(WHEELTEC-BT)/`LE Set Advertise Enable: Enabled`、`Advertising Added`；ActiveInstances=1、Discoverable=yes、connectable）。
- **Mac 客户端 `scripts/bt_drive_client.py`**（bleak，venv 在 /tmp/btvenv，可重建）：扫描 → 连接 → 订阅状态 → 自动 ARM → 终端 WASD（按住重复、松手 150 ms 置零）、U 切换无上限、X 停车释放、R 复位、E 急停、Q 退出；`--scan`/`--test-bytes` 只读模式。

### 7.2 当前卡点（未完成全链路）

- Mac 已授权 CoreBluetooth（auth=3），bleak 扫描能看到 27 个周边 BLE 设备，也能看到手机的 WHEELTEC-IOS；**但多次 5–15 s 扫描始终看不到小车的 `WHEELTEC-BT` 广播**。
- 已排除：频率/广播设置（btmon 已 Enable）、Wi‑Fi 2.4G 共存（关 Mac/车 Wi‑Fi 仍无）、BR/EDR 双模（LE-only 仍无）、bleak 回调（Swift 全量扫描同样未见）、授权（auth=3）。
- 反向已验证：Pi 能扫到 Mac 的 `MAC-BT-TEST` 广播 → 两端 BLE 射频本身都正常；问题局限在“小车广播 → Mac 扫描”这一段。
- BlueZ 的 `MinInterval/MaxInterval` 属性未生效（btmon 仍 1280 ms）；`Discoverable` 打开后 `btmgmt` current settings 才出现 `connectable`。
- 因此目前 `/drive` 的网页控制仍然走 Wi‑Fi（和之前一样），**蓝牙控制尚未接通**；车端广播进程仍在跑、状态 idle、legacy idle。`/api/direct/*` 的 HTTP 接口未变。
- 下一步建议：① 用手机 BLE 扫描 App（nRF Connect / LightBlue）确认能否看到 WHEELTEC-BT（手机能看到→Mac 侧扫描/缓存问题；手机也看不到→车端广播参数问题，可改用 `btmgmt add-adv` 显式带 interval / manufacturer data）；② 若 Mac 扫描始终不行，可反转角色（**Mac 作 BLE 外设广播、Pi 作 BLE central**，已验证 Pi 能发现 Mac 的广播）；③ 临时用 BLE 调试工具直连 FF00 服务、手写 6 字节帧验证 GATT 写/通知路径。
