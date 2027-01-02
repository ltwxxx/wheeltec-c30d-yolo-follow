# 蓝牙寻迹与避障跟随 — 独立系统设计与安全边界

> 状态：**只读观察版已部署并验证**（v0.2.0-obs，2026-12-28）。中断/运动控制与实车跟随尚未启用。
> 目标：在不修改旧 ROS 2 工作空间、旧 8769/18769/18768 系统和旧跟随代码的前提下，建立一套独立的“按指定手机 BLE 信号寻迹 + 雷达自动避障跟随”能力。

## 1. 总体架构

```
┌────────────────────────────── 小车主控 (Raspberry Pi 5, Debian 12) ──────────────────────────────┐
│                                                                                                  │
│  宿主机 wheeltec 用户                                                         已有 ROS 2 容器     │
│  ┌───────────────────────────────────────────┐        ┌────────────────────────────────────────┐  │
│  │ btf_hub.py  (新, 127.0.0.1:8772, 只读)     │        │ docker: codex-camera-live (ros2:humble)│  │
│  │  ├─ 静态 UI: / (live)  /demo/ (模拟原型)    │        │                                        │  │
│  │  ├─ GET /api/state /api/health /api/readonly│  GET   │  ┌──────────────────────────────────┐  │  │
│  │  ├─ BLE 被动扫描线程 (BlueZ D-Bus, 6s/6s)  │◀───────│  │ btf_sensor.py (新, 只读桥)        │  │  │
│  │  ├─ 聚合线程 (每 0.5s)                      │  :18812│  │ 订阅 /scan /odom /PowerVoltage    │  │  │
│  │  └─ 只 GET 现有服务 /health /healthz        │        │  │ /camera/color|depth/camera_info   │  │  │
│  └───────────────┬───────────────────────────┘        │  │ 图查询 get_publishers/subscriptions│  │  │
│                  │ GET (绝不 POST)                      │  └──────────────────────────────────┘  │  │
│        ┌─────────┴──────────┐                           │      ▲ 只读订阅（不发布任何话题）       │  │
│        ▼                    ▼                          └──────┼─────────────────────────────────┘  │
│  旧执行器 127.0.0.1:18768   旧控制台 127.0.0.1:18769             │                                 │
│   codex_follow_actuator     camera_viewer.py (Flask)   /cmd_vel │（唯一发布者仍是旧执行器）       │
│        │                    ▲                          ▼         │                                 │
│        │ 唯一 /cmd_vel 发布  │                  底盘节点 /wheeltec_robot ── 串口 /dev/wheeltec_controller
│        └────────────────────┴────────────────── /scan (LiDAR), /odom, /PowerVoltage, 相机
│                                                                                                  │
│  旧 8769 网关 (.wheeltec-lan/gateway.py, HTTPS) ── 旧控制台页面/转发（原样保留）                  │
└──────────────────────────────────────────────────────────────────────────────────────────────────┘
        ▲ SSH 隧道（本地 127.0.0.1:18772 → 小车 127.0.0.1:8772，仅本机浏览器访问）
```

### 组件职责

| 组件 | 路径 | 状态 | 职责 |
|---|---|---|---|
| **BTF 传感器桥** `btf_sensor.py` | 容器内 `ros2_shared_dir/btf_observe/btf_sensor.py`；源码 `server/btf_sensor.py` | 已部署、只读、验证通过 | 在 ROS 2 容器中运行 `btf_sensor_bridge_readonly` 节点；只创建订阅者、只做只读图查询；在 `127.0.0.1:18812` 暴露 `/snapshot`、`/health`；POST→403 |
| **BTF 观察 Hub** `btf_hub.py` | `~/phone-bt-follow/btf_hub.py` | 已部署、只读、验证通过 | 聚合传感器快照 + 旧执行器 `/health` + 旧控制台 `/healthz` + BLE 扫描；只读静态页面/API；无任何运动接口；POST/PUT/PATCH/DELETE→403 |
| **BTF 交互原型** | `ui/index.html` + `app.js` + `styles.css` | 本地 QA PASS；通过 Hub `/demo/` 访问 | 完全模拟的界面/状态机设计验证：按住接管、寻向/跟随/避障保持/急停/复位、故障注入；不发任何网络请求 |
| **BTF 实时观察页** | `ui/live.html` + `live.js` + `live.css` | 已部署，经隧道浏览器 QA PASS | 现场只读展示：实时 LiDAR 画布/四向净距、/odom 位姿、相机频率、电压、旧执行器/旧台健康、BLE 列表、6 道门现状 |
| **新 systemd user units** | `btf-observe-sensor.service`、`btf-observe-hub.service` | 已部署文件、当前 active、**未 enable** | 独立启停，不影响旧单元；重启后需手动 start |

## 2. 不侵入承诺与隔离边界

1. **不修改旧代码/配置**：旧 `wheeltec_ros2/src`、旧 `/tmp`/宿主 `follow_bridges`、`.wheeltec-lan`、`.local/share/wheeltec-follow-edge` 一律只读；本次新增内容只有：
   - `/home/wheeltec/phone-bt-follow/`（新目录）
   - `/home/wheeltec/ros2_shared_dir/btf_observe/`（新目录，容器内桥副本）
   - `~/.config/systemd/user/btf-observe-{sensor,hub}.service`（新单元）
2. **不新增运动发布者**：`/cmd_vel` 的发布者永远是 `codex_follow_actuator`；新节点 `btf_sensor_bridge_readonly` 只订阅；任何“跟随”的最终输出都必须复用旧执行器的 `/arm` + `/command` 租约（设计见 §6，当前未实现/未启用）。
3. **端口隔离**：新 UI/HUB `127.0.0.1:8772`（仅回环），新快照桥 `127.0.0.1:18812`（仅回环）；旧 8769/18769/18768 原样；新端口不监听 LAN，经 SSH 本地端口转发访问。
4. **只读路由面**：实时 Hub 的 `do_POST/PUT/PATCH/DELETE` 统一 403；没有 `/api/arm`、`/api/command`、`/api/stop`、`/api/start`；`/api/readonly` 明确声明 `writes:["none"]`。BLE 只扫描不配对/不连接。
5. **服务生命周期独立**：新 user units 只有显式 `start` 才运行；旧 `wheeltec-follow-boot.service` 不认识新单元；停机只需停两个 `btf-observe-*`，旧系统无感。

## 3. 传感器与坐标系约定

- **坐标系**：`base_footprint` 为车体水平中心投影；车头 `+x`，左 `+y`，上 `+z`。实际 TF（2026-12-25 实测）：
  - `base_footprint → laser`: translation ≈ (0.0316, 0.0001, 0.095) m，yaw=0 rad（扫描 0° 即车头方向）
  - `base_footprint → camera_link`: translation ≈ (0.1071, 0.0003, 0.0762) m，yaw=0
  - 注意：URDF 文件里 `laser_joint` 写了 π，但运行中实际 TF 为 0；以实测 TF 为准，不能同时假定两者一致。
- **LiDAR `/scan`**：540 线，`angle_min=-π`, `angle_max=+π`, `increment=0.0116355 rad`，`range 0.15–50 m`；有效点约 530。BTF 桥按 1° 分箱（`rays_deg[0]` 对应 −180°，`rays_deg[180]` 对应 0° 即正前，`rays_deg[359]` 对应 +179°），并计算：
  - 前向走廊 ±20°：`front_min_m`（及角度）
  - 左/右扇区 ±45°–135°：`left_min_m`/`right_min_m`
  - 后向 ±150–180°：`rear_min_m`
  - 全向最小：`spin_min_m`（用于原地旋转净空检查）
  - 帧龄与频率：`age_ms`、`rate_hz`
- **底盘 `/odom`**：`frame_id=odom_combined`, `child=base_footprint`；使用 `x,y,yaw_rad,vx,vy,wz` 作**相对量/瞬时速度**；**丢弃 `pose.position.z`（其实是累计偏航角）**；不使用与底盘发散的 `/odom_combined` 绝对坐标。
- **相机**：Orbbec Astra S，彩色/深度 640×480 @~29 Hz；`camera_info` 当前只用于展示帧率/分辨率/时间戳；深度图配准参数 `depth_registration=true color_depth_synchronization=true`。
- **电压**：`/PowerVoltage` 约 1.5 Hz；旧执行器另有自己的低电锁存（10.8/10.5 V）。
- **超声**：`/ultrasonic_data_A..F` 当前无消息；保留订阅位但不纳入安全判断。

## 4. 目标手机 BLE 信号模型

### 4.1 信号获取
- `btf_hub.py` 的 `BleObserver` 线程通过 BlueZ D-Bus `ObjectManager.GetManagedObjects()` 每 0.4 s 读取 `org.bluez.Device1` 的 `Address/Name/Alias/RSSI/AddressType/Paired/Connected`，写保护锁保存，按 RSSI/新鲜度排序（最多 40 个）；扫描 6 s / 休眠 6 s，退出/停止时 `StopDiscovery` + 清空 `DiscoveryFilter`。
- **不配对、不连接、不写设备对象**，不需要手机 root/App 权限。只要手机处于 BLE 广播状态（如开启蓝牙、部分机型在后台/锁屏时仍广播、定位/可发现设置等影响因机型而异），即可观察到地址、名称和 RSSI。

### 4.2 目标身份与抗干扰
- 运动版本（尚未实现）不能只凭 MAC：手机 MAC 可能随机化；应优先使用 **广播中的固定 UUID/服务数据/厂商字段 + 名称指纹**，MAC 仅辅助；用户从列表显式选择并持久化 `{uuid_fingerprint, name, preferred_address}`。观察版仅展示设备（掩码地址），不选择目标。
- 目标丢失判定：RSSI 样本超过 `TARGET_STALE_MS=1000` 无更新，立即停车（见 §5）。

### 4.3 距离/方位估计（诚实边界）
- **单天线 RSSI 不能瞬时测向**。采用：
  - **粗距**：平滑 RSSI（EMA）→ 对数路径损耗模型 `d = 10^((TxPower - RSSI)/(10*n))`，参数 `TxPower/n` 必须现场标定（不同手机握持/朝向/遮挡会造成 ±几米级误差）；界面显示距离带而非点值，并显示“估计”标签。
  - **方位**：原地以 `0.25 rad/s` 慢速旋转（完整 360° 约 25 s），记录按角度分箱的平滑 RSSI；峰值角度 ±20° 为粗略目标方位，可信度取决于峰值幅度/对比度与样本数。只有在旋转期间机器人静止点可测（当前只读版未执行）。
  - 目标移动时建议短扫（例如 ±90° 扫描）后朝峰值方向低速接近；这与单天线 BLE 的物理限制一致，不是厘米级 UWB/视觉定位。

## 5. 安全状态机与硬约束（设计目标）

### 5.1 状态机

```
                 ┌──────────────(人工复位/重新按住接管)──────────────┐
                 ▼                                                   │
 IDLE ──按住1.2s─▶ ARMED(零速,持lease) ──开始─▶ SEARCH(线速度0,慢转) ──峰值可判─▶ FOLLOW
   ▲                 │                              │                              │
   │                 │ 释/停                        │ 释/停/旋转净空<0.30m         │ 目标丢失>1s / 前向<停车阈值 / 安全门失效
   │                 ▼                              ▼                              ▼
   └────────────── 任意状态 人工停车并释放       HOLD/TARGET_HOLD/AVOID_HOLD/SAFETY_HOLD/ESTOP（已置零、释放lease，需人工复位）
```

- **IDLE**：无租约、零输出。安全门（6 项）全通过才允许“按住 1.2 s”接管。
- **ARMED**：已取得唯一 lease，但只发零命令；不自动前进。
- **SEARCH**：`v=0`，只原地慢转，记录 RSSI 峰值；若旋转包络内最近障碍 `<0.30 m` → `AVOID_HOLD`。
- **FOLLOW**：
  - 线速度 `v = clamp(k_d*(d_est - d_target), 0, min(0.07, 执行器 available_forward_mps, 用户上限))`；
  - 角速度 `w = clamp(k_b*bearing_err, -0.25, +0.25)`；`|bearing_err| > 12°` 时只转不走（差速/全向均安全）；
  - `front_min_m < stop_distance` → 立即 `v=0,w=0` 并释放 lease（AVOID_HOLD）；
  - `front_min_m` 落在 `[stop, slow=1.10 m]` → 减速/只允许安全动作；
  - 目标丢失 >1 s → 停车并释放（TARGET_HOLD）；
  - LiDAR/odom 年龄 >0.35 s、旧台占用、执行器不可用、电压 <10.8 V → 停车、释放（SAFETY_HOLD）；
  - 操作窗关闭/心跳丢失 → 停车并释放（HOLD）；急停按钮 → `ESTOP` 锁存。
- **HOLD 状态**一律不自动恢复：必须操作员确认并复位的 IDLE → 重新按住接管；ESTOP 必须先复位。**先停后想**。

### 5.2 六道安全门（实时页展示现状）

1. **底盘执行器健康**：旧执行器 `/health ok=true` 且 `/cmd_vel` 发布者仍唯一（`/codex_follow_actuator`）且订阅者唯一（`/wheeltec_robot`）。当前实测 `unique=true`。
2. **旧控制台空闲**：旧 `/healthz idle=true` 且 `session_id=null`；结合执行器 `active=false`。
3. **唯一控制权可取得**：执行器 `active=false` + 旧台空闲 + 发布者唯一（当前只读版不申请租约）。
4. **安全传感器新鲜**：`/scan` 与 `/odom` 帧龄 ≤0.35 s；否则无有效避障数据不做动作。
5. **电压允许起步**：`/PowerVoltage` ≥10.80 V（且执行器自身未 latched）；当前 12.15 V。
6. **目标身份与信号可用**：只读版未选目标 ⇒ “未启用”（因此 5/6 通过属于正常）；运动版需有选定 UUID 指纹 + RSSI 新鲜（≤1.0 s）且峰值可判。

### 5.3 安全阈值（初值，必须实车标定）
- 车体旋转安全半径：`spin_min_m ≥ 0.30 m`（底盘网格包络 0.266×0.262 m，留裕量）。
- 前向停车阈值 `stop_distance=0.45 m`；减速阈值 `slow_distance=1.10 m`（在原型/实时页只作示意，运动版启用前需标定）。
- 线速度上限：`0.07 m/s`（执行器在 `braking_verified=false` 下给出的 `available_forward_mps`）；角速度上限 `0.25 rad/s`。
- 目标丢失：1.0 s；命令有效期：0.28 s（旧执行器看门狗）；本地 tick 50 ms。

## 6. 运动控制接入方式（复用旧执行器，不改旧代码）

新运动控制层（尚未实现、尚未部署）必须：
1. 只在通过全部安全门后，由操作员动作触发 `POST http://127.0.0.1:18768/arm`（`mode: normal`，不使用会关闭低电压保护的 `teleop`）；保存 `arm_id`。
2. 以 20 Hz（50 ms）发送 `POST /command`，带 `arm_id`、`plan_at` 与线/角速度；命令值不得超过 `min(用户上限, /health 的 available_forward_mps)` 及 `max_turn_rad_s=0.25`。
3. 每个 tick 重新检查：`GET /health`（active、available_forward_mps、battery latched）、LiDAR/odom 新鲜度、前向/旋转净空、目标新鲜度、旧台 idle；任一不满足立即 `POST /stop` 并把状态置为保持。
4. 操作窗关闭/心跳丢失：立即 `POST /stop` 并释放本地租约；不做自动重启。
5. 不自行创建任何 `/cmd_vel` 发布者或额外 `/arm`；控制权始终表现为旧执行器的单一 lease。若执行器不可达/`active` 已被占用 → 不接管，保持 IDLE 并显示原因。
6. 首次实车测试必须有人值守、线速度从 `≤0.03–0.05 m/s` 开始、先做 `POST /arm`+`/stop` 零速循环验证；**自动绕行（A/B 策略中的“B”）必须留到低速停车/避让验证通过之后**。

## 7. 接口契约

### 7.1 BTF 传感器桥（容器内，127.0.0.1:18812，只读）
- `GET /snapshot` → JSON（v1）：
  - `node:"btf_sensor_bridge_readonly"`, `readonly:true`, `ts_unix`
  - `scan:{available,frame_id,n,finite,angle_min,angle_max,angle_increment,range_min,range_max,front_min_m,front_min_angle_deg,left_min_m,right_min_m,rear_min_m,spin_min_m,rays_deg[360],nearest_m,age_ms,rate_hz}`
  - `odom:{available,frame_id,child_frame_id,x,y,z_raw_field,yaw_rad,vx_mps,vy_mps,wz_rads,age_ms,rate_hz}`
  - `voltage:{available,value_v,age_ms,rate_hz}`
  - `camera:{color,depth:{available,width,height,frame_id,age_ms,rate_hz}}`
  - `cmd_vel:{publishers[],subscribers[],publisher_count,subscriber_count,unique,error}`（通过 `get_publishers_info_by_topic`/`get_subscriptions_info_by_topic`，Humble 用 `node_name` 字段）
  - `warnings:[]`
- `GET /health` → `{ok,node,warnings}`（503 若三路基础传感器未齐）
- 任何 `POST` → 403 `{"error":"read_only_bridge"}`

### 7.2 BTF 观察 Hub（宿主机，127.0.0.1:8772，只读）
- `GET /` → `ui/live.html`（实时观察页）；`GET /demo/` → 交互原型；`/live.css`、`/styles.css`、`/live.js`、`/app.js` 静态文件（`Cache-Control: no-store`，防迭代缓存）。
- `GET /api/state` → JSON（v1）：
  - `mode:"observe_only"`, `motion_enabled:false`, `readonly:true`, `state:"OBSERVE"`, `can_arm:false`, `target_selected:false`, `version:"0.2.0-obs"`
  - `sources:{sensor,actuator,legacy_console:{ok,healthy?,error,latency_ms}}`, `errors[]`
  - `sensor`（原样嵌入桥快照）; `actuator:{reachable,ok,active,available_forward_mps,max_forward_mps,max_turn_rad_s,battery_voltage,battery,stop_reason,manual_limits}`
  - `legacy_console:{reachable,idle,session_id,view_only,version,image_age_s}`
  - `ble:{available,scanning,phase,adapter,error,scan_seconds,idle_seconds,last_scan_started_ts,last_scan_completed_ts,device_count,devices:[{address,name,alias,rssi,age_ms,address_type,paired,connected}]}`
  - `gates:[{key,label,ok,state,detail}]`（`ok` 可为 `true/false/null(未启用/未知)`）, `gate_summary:{passed,total,blocked[]}`, `build_ms`
- `GET /api/health` → `{ok,version,summary:{mode,motion_enabled,state,errors,gates,ble}}`
- `GET /api/readonly` → `{ok:true,mode:"observe_only",motion_enabled:false,writes:["none"],allowed_methods:["GET"]}`
- 其他 `GET` → 404；任何 `POST/PUT/PATCH/DELETE` → 403 `{"error":"observe_only",...}`
- **没有** `/api/arm`、`/api/command`、`/api/stop`；运动相关端点仅存在于本地模拟原型（不发网络）。

## 8. 交互原型与实时页面

- **交互原型**（`ui/index.html`）：独立品牌“蓝牙寻迹/PHONE TRACE”；顶部状态胶囊+演示标识；页面区：01 态势总览（Canvas 周边 + 状态/输出卡 + 目标信号）、02 目标手机（设备列表/身份/置信度）、03 跟随策略（目标距离/最高速度/停车阈值滑杆 + 前向决策阶梯）、04 安全（六道门+日志+故障注入）；操作抽屉：安全预检、按住 1.2 s 接管、寻向并跟随、停车/急停锁存、复位、关闭自动停车。全部数值均为演示模拟，并显著标注。
- **实时观察页**（`ui/live.html`）：独立只读标识“只读 · 不发运动指令”；顶部模式/数据源/更新时间；`/` 实时 LiDAR 画布（真实 `/scan` 分箱）+ 四向净距 + 示意停车阈值；链路健康三行；关键事实四格；传感器读数 8 格 + 相机行；/odom 位姿卡（含“z 是偏航角”说明）；BLE 列表（RSSI/掩码地址/新鲜度）；六道门现状；无任何操作/运动按钮；`/demo/` 链接到原型（标注模拟）。
- 样式：现有的暗色青绿风格、响应式（1440 桌面 / 390 手机）、无外部资源、`prefers-reduced-motion` 支持。

## 9. 部署、运维与回滚

### 9.1 目录与单元
- 新目录：`/home/wheeltec/phone-bt-follow/`（Hub、脚本、UI、unit 模板）+ `/home/wheeltec/ros2_shared_dir/btf_observe/btf_sensor.py`（容器内桥副本）。
- 新 user unit：`btf-observe-sensor.service`（`run_sensor.sh` → `docker exec codex-camera-live ... python3 -u /home/wheeltec/ros2_shared_dir/btf_observe/btf_sensor.py`）、`btf-observe-hub.service`（`python3 btf_hub.py --port 8772`）。
- 控制脚本：`~/phone-bt-follow/observe_ctl.sh {start|stop|restart|enable|disable|status|logs}`（设置 `XDG_RUNTIME_DIR=/run/user/1000`、`DBUS_SESSION_BUS_ADDRESS`）。
- 当前单元**未 enable**；小车重启后需手动 start。2026-12-28 13:50 已手动 start，二者 active。
- 访问：`ssh -N -L 8772:127.0.0.1:8772 wheeltec@192.168.1.246`（或任意本地端口如 18772 → 远端 8772）；打开 `http://127.0.0.1:8772/` 实时页、`/demo/` 原型。

### 9.2 回滚
```bash
# 仅停新观察栈，不动旧系统：
systemctl --user stop btf-observe-hub.service btf-observe-sensor.service
# 彻底移除新单元（可选；保留目录可复查）：
systemctl --user disable btf-observe-hub.service btf-observe-sensor.service 2>/dev/null || true
rm -f ~/.config/systemd/user/btf-observe-{hub,sensor}.service
systemctl --user daemon-reload
# 如确认不再需要，再删除（先确认绝对路径）：
# rm -rf /home/wheeltec/phone-bt-follow /home/wheeltec/ros2_shared_dir/btf_observe
```

## 10. 验证记录与遗留事项

### 10.1 已完成验证
- **界面原型**：`qa/qa-report.json`（PASS）：桌面 1440×1063 + 移动 390×844 无溢出；按住 <1.2 s 不接管，满 1.2 s → ARMED（零速、滑杆/设备锁定）；搜索→跟随出速度 ≤0.07 m/s、≤0.25 rad/s；障碍注入→AVOID_HOLD 并释放、清障不自动恢复、复位回 IDLE；传感器/旧台/低压/目标丢失各阻断预检（旧台占用同时阻断 2 门=4/6 为预期）；急停/复位/关窗自动停车（HOLD）；无 JS 异常/console error/外部资源。
- **车端只读观察版（2026-12-28 13:49–13:54 实测）**：
  - SSH 新地址 `192.168.1.246` 连接成功；旧系统 8769/18769/18768 正常、旧台 idle、旧执行器 active=false。
  - `/api/state` `sources` 全 ok、`errors=[]`；`cmd_vel.unique=true`，publishers `['/codex_follow_actuator']`，subscribers `['/wheeltec_robot']`。
  - LiDAR 9.9–10.0 Hz，年龄 14–67 ms，front≈0.62–0.63 m，left≈1.19 m，right≈0.52 m，rear≈0.45 m，finite 531/540。
  - odom 19.8–20.0 Hz，重启后原点归零、v=ω=0；相机彩色 29.4–29.6 Hz / 深度 29.0 Hz，640×480；电压 12.15–12.17 V、percent 80。
  - BLE available、scanning/cooldown 正常，设备 33–40 个（含 WHEELTEC-IOS 等），无 paired/connected。
  - 安全门 5/6（第 6 项“目标身份与信号可用”为“未启用”），无阻断项。
  - 只读路由：`GET /api/arm|command|stop|start` → 404；`POST/PUT/DELETE /api/state` → 403；实时页无任何控制按钮；`/demo/` 仍正常且标“演示模式”。
  - **实时页面浏览器 QA**：`qa/live-qa-report.json`（PASS），桌面与移动端无溢出、无 JS 异常、无 console error；唯一外部请求为本机隧道 origin；修复了 `#liveCanvas` 缺 CSS 尺寸导致的移动端画布尺寸放大问题并复测通过。
  - 截图：`qa/live-desktop.png`、`qa/live-ble-list.png`、`qa/live-mobile.png`。
- **曾修复的关键 bug**：rclpy `TopicEndpointInfo` 无 `.namespace` → 改用 `node_name`（`cmd_vel.unique` 复测为 true）；容器不挂载宿主 home → 桥副本放 `ros2_shared_dir/btf_observe`；实时画布 CSS 尺寸缺失 → 加 `display:block;width:100%;height:100%` 并在 JS 里限制绘制缓冲上限。
- **网络恢复过程**：2026-12-25 晚电池降到 9.15 V 后失联；2026-12-28 上电重启后 DHCP 地址从 `.4` 变为 `.204`，mDNS `wheeltec.local` 重新可解析；旧的 `.robot-ssh/control.sock` 重建后复用。

### 10.2 未做 / 明确边界
- **未启用运动控制**：实时 Hub 无任何 `/arm`/`/command`/`/stop` 路由；未真实接管执行器，未让底盘运动；实车寻迹/避障跟随仍未实现（只在交互原型里模拟）。
- 目标手机身份配置（UUID 指纹/服务数据）与 RSSI 标定（TxPower/n/距离带/方位扫描时序）尚未实施；当前 BLE 列表地址已做掩码，未选目标。
- 自动绕行（策略 B）未实现，且不应在首轮实车测试中启用。
- 其他已知限制：单天线 RSSI 精度受限；`/odom_combined` 发散不可用；超声无数据；旧 8769 `.4` 地址会随 DHCP 改变（以 mDNS/`hostname -I`/路由器为准）。
- 后续若要做运动版，应按 `CHECKPOINT.md` 与本文 §6 的步骤：先仅复用旧执行器 lease 做零速 arm/stop 循环、再 0.03–0.05 m/s 有人值守低速测试，并保留物理断电手段；任何失败立即停车、不自动恢复。

---

## 11. 2026-12-28 更新：真实控制平台（v0.4.0-ctl，端口 12345）

最终交付为**独立控制平台**，不再仅是只读观察版：

- **端口**：新 Hub `btf_hub.py --port 12345` 只监听 `127.0.0.1:12345`（经 SSH 隧道 `ssh -N -L 12345:127.0.0.1:12345 wheeltec@192.168.1.246` 访问）。旧 8769/18769/18768 保持原样；只读观察页保留在 `/observe/live.html`，模拟原型在 `/demo/`。
- **新模块 `btf_motion.py`**：唯一运动输出路径是旧执行器 HTTP lease。
  - `arm()`：五门预检（执行器 ok+cmd_vel 唯一、旧台空闲/执行器 inactive、传感器新鲜、电压≥10.8V 未锁存、有可见目标）→ 临时暂停旧跟随台（其空闲零流会覆盖 lease）→ `POST /arm {mode:teleop}` → 20 Hz 控制循环保持零速；`stop()/estop()/自动保持/进程退出` 自动恢复旧跟随台。
  - `manual()`：按住式（100 ms）；前进 ≤0.10 m/s、后退 ≤0.05 m/s、转向 ≤0.30 rad/s；逐次过安全门与障碍检查（前/后 0.45 m、旋转 0.20 m）。
  - `start_tracking()` / SEARCH → ALIGN → APPROACH → NEAR：原地 0.6 rad/s 扫描 360° RSSI 峰值（约 10 s）→ 对准 → ≤0.07 m/s 接近（RSSI≥−55 dBm 保持，<−61 再接近；接近中弱 8 dB 重新扫描）；任一安全检查失败进入 holding 并 `/stop`。
  - `reset()`：仅从 estop/holding 回到 idle，不自动接管/运动。
- **传感器鲁棒性**：雷达固定角度（165–177°）0.15–0.18 m 是车身自身回波；`spin_min_stable_m` 用最近 9 帧按角度中位数（忽略 <0.20 m 回波）计算；旋转安全阈值 0.20 m（底盘半对角线约 0.187 m）；前/后停车阈值 0.45 m、减速 0.85 m。
- **前端 `control.html/js/css`**：实时 LiDAR 画布+Ble 目标估计方向、状态卡、目标卡（RSSI/滑杆粗距/峰值方位）、BLE 列表选择、接管/停车/急停/复位、自动追踪与速度设置、按住式手动方向盘、六门与事件日志、遥测区。所有控制操作都是显式按钮；页面关闭/心跳超时自动停车释放。旧台在新平台接管期间临时暂停、释放后自动恢复（`/observe/` 只读页不触发任何控制）。
- **验证摘要**：见 `docs/test-result.md`；真实手动脉冲 +6–8 cm、真实 BLE 360° 扫描（峰值 −44.9 dBm @31°）、ALIGN 对准、前进前 0.33 m < 0.45 m 自动停车；浏览器 QA `qa/control-qa-report.json` PASS。**APPROACH 在开阔环境的实车接近尚未测试，不要把它当作已验收的自主跟随；首次使用时请先小范围手动驾驶测试并保持物理急停可触达。**


## 12. 2026-12-28 14:45 BLE 名称显示改进

- 现象：用户反馈“蓝牙设备名字没显示”。实测：页面能显示的 `WHEELTEC-IOS`、`WOKER-CNV`、`Redmi Smart Band 3 6358`、`LAPTOP-AQT30T86`、`iKF-King S⁺ APP`、`J301_d70635` 等**有广播名称的设备正常显示**；但 40+ 台中约 80% 的 BLE 外设广播包不含 Name（BlueZ `Device1.Name` 空，`Alias` 仅为 MAC 格式），只带 ManufacturerData（Apple 0x004C、Microsoft 0x0006 等）。被动扫描不连接 GATT 无法取得名称（这是 BLE 协议/BlueZ 行为，不是前端 bug）。
- 改进（仅改新平台 `btf_hub.py`+`control.*`）：新增 `display_name`、`vendor`、`has_name`、`name_source` 字段；有名称设备排在前面；未命名设备由厂商数据标注为“Apple 设备（未广播名称）/ Microsoft 设备（未广播名称）/ OPPO设备（未广播名称）”等；前端加“有名称 N · 未命名 M”计数、**搜索框（名称/地址后四位/厂商）**和“**只看有名称**”开关，并提示如何让手机广播名称（在手机蓝牙设置里开启“可被附近设备发现”或打开蓝牙扫描页；不同机型不同）。仍只被动观察，不配对/不连接/不写入。
- 车端验证：`/api/state` 返回 `named_count` / `unnamed_count` 与 `display_name`；Chrome 实测只显示有名称 7 台（勾选“只看有名称”）和搜索 `Apple` 可筛出厂商提示，无 JS 异常；控制页 QA 回归 PASS。

## 14. 2026-12-28 18:45 摄像头 WASD 极速驾驶（并移除建图/导航；端口 12345）

- 移除：`btf_nav.py`/SLAM/`ui/map.*`/已保存地图/`/api/nav/*`/`/map` 路由、sensor 的 `/map`+TF 订阅。旧 8769 原系统未动。
- 摄像头：sensor 桥订阅 `/camera/color/image_raw`（rgb8）→ 480×360 JPEG(q68) → `GET /camera.jpg`（18812）→ Hub `GET /api/camera.jpg`；`/api/state.sensor.camera_stream` 给宽高/帧率/延迟。
- 直驱：`btf_direct_node.py`（容器内 18813，新 `/cmd_vel` 发布者，20 Hz，TTL 0.30 s，零速突发 1.2 s，绝对上限 1.6 m/s/6 rad/s）。MotionController 增 `backend=lease|direct`：`arm_direct()` 停旧台+shim→旧执行器 /stop+等 1.65 s→起节点→校验 `/cmd_vel` 发布者={btf_direct_drive,codex_follow_actuator}、订阅者=[wheeltec_robot]；`direct_manual()` 100 ms 门控（LiDAR/电压/心跳/旧执行器 idle/图拓扑），动态停车线 0.23+0.60v（后 0.29+0.60v），spin 净空；`_actuator_stop` 统一收尾（kill 直驱节点→恢复旧台）。`/api/direct/arm|manual|stop`；limits 增 direct_* 字段。
- 前端 `/drive`（drive.html/js/css）：摄像头实时画面 + WASD/方向键/触屏按住式驾驶、速度档位/滑杆、状态/净距/电压/心跳/日志、接管/停车/复位/急停；首次按键自动进入直驱；1 s 心跳、失焦/隐藏/关闭停车。控制页新增入口。
- 速度上限：直驱 1.00 m/s 前进/后退、2.50 rad/s 行进转向、4.00 rad/s 原地（配置）；实测 odom 峰值 0.84 m/s、加速 ~1.2 s；4 rad/s 原地受底盘饱和约 0.6–0.9 rad/s。
- 实测/限制见 `docs/test-result.md` §9。旧的普通 lease 手动上限仍为 0.25/0.15/0.80。

## 15. 2026-12-28 18:55 手动/直驱 = 纯遥控车（无距离自动停车）

- `direct_manual` 与普通 `manual` 不再根据 `front_min_m/rear_min_m` 或 `spin_ok` 自动 hold；仅保留急停、2.5 s 心跳、电压 ≥10.8 V、LiDAR/odom 新鲜、旧执行器 idle、`/cmd_vel` 拓扑、显式停车。
- 自动 BLE 追踪（`_tick_tracking`）的安全距离/旋转净空保持不变。
- `/drive`、`/control` 文案同步；`limits` 中 stop_distance 等仍返回（供自动追踪与观察页使用），但手动路径不读取。
- 实测：车尾 0.62 m 时 1.0 m/s 后退指令被接受（旧规则会拦），`err=None`、仍 armed/direct。

## 16. 2026-12-28 19:35 仅手动驾驶（删除 BLE 寻迹）

- 移除 BleObserver、`/api/target`、`/api/tracking/*`、`/api/ble`、target 门、`state.ble`/`target_selected`；MotionController 构造改为 `(sensor_url, actuator_url, legacy_url)`，删 `select_target`/`start_tracking`/`_tick_tracking`/nav 死代码与 `self.ble` 依赖；snapshot 去掉 target/tracking/nav。
- UI 仅保留 `drive.html/js/css` + `control.css` + `styles.css`；`/` 与 `/drive` 同为 WASD 手动驾驶页；control/live/demo 页面删除。
- 保留：直驱普通（1.0/2.5/4.0）+ 无上限（32.7/32.7）+ 纯遥控（无距离自动停）+ LAN `0.0.0.0:12345` + 摄像头 JPEG。

## 17. 2026-12-28 20:05 蓝牙直连设计（见 docs/bluetooth-direct-design.md）

- 硬件实测：Cypress BT 5.0 双模（classic+LE），BlueZ 5.66，central+peripheral、LE 5 个广播实例；无配对设备；宿主机无 python-evdev，但 wheeltec 在 input 组，可用标准库读 /dev/input/eventN。
- 延迟拆分：网页路径 = 90 ms 发包间隔（drive.js 每 90 ms 发一次 direct/manual）+ 10–30 ms Hub 校验/本机调用 + Wi-Fi RTT 4–18 ms；底盘自身有 ~1.2 s 加速斜坡。换蓝牙省掉的是 90 ms 节拍与 Wi-Fi/TCP 抖动。
- 方案 A（推荐）：BLE HID 手柄直连小车作 central，读 /dev/input/eventN → 新 btf_bt_gamepad.py → 直接复用 MotionController 的 arm_direct / direct_manual / set_direct_unlimited / stop / estop。断连/心跳/TTL 零速，与网页互斥（先到先得）；LB 长按 1.5 s 开无上限。
- 方案 B：小车做 BLE GATT 外设（ff00/ff01 write-without-response 4 字节 seq,fwd,turn,flags；ff02 notify 状态 5 Hz）；手机走 Web Bluetooth(安卓)/小 App，控制走 BLE、画面仍走 Wi-Fi MJPEG；需先 pair/bond 白名单。
- 不改旧系统，btf_direct_node 不变；蓝牙只是让喂命令更快（来到即发，不等 90 ms 定时）。
- 待确认：A/B 选择、手柄型号、无上限组合键、手机平台；然后按方案实现 btf_bt_gamepad.py / btf_ble_gatt.py。

## 18. 2026-12-29 08:55 Wi‑Fi 手动控制延迟优化

- HTTP/1.1 keep-alive（`Handler.protocol_version`, `timeout=65`）；`direct_manual` 返回 compact 快照（656 B vs 7.4 KB）；快路径复用 20 Hz `_loop` 遥测缓存（≤250 ms）与直驱节点健康缓存（250 ms），常规帧不再额外 4 次本机 HTTP；`_send_direct` TTL 0.30 s；`drive.js` 发帧 90→25 ms 并显示指令 RTT。
- 实测：新连接 POST 17.9→10.8 ms avg（p95 23.1→14.5）；keep-alive 8.4 ms avg（p95 13.8）；页面 RTT 9 ms；响应 7367→656 B。底盘加速/滑行斜坡是物理固有限制，不在本次优化内。

## 19. 2026-12-29 09:10 底层优化：TCP_NODELAY / backlog / 回调解耦 / governor

- Hub/sensor handler `TCP_NODELAY`；listen backlog 5→128（hub）/64（sensor）。
- `btf_sensor` 图片编码从 ROS 回调移到 `btf-cam-encode` 独立线程（1 槽最新帧队列），避免 cv2 阻塞 odom/scan；odom max gap 0.334→0.067 s、std 0.068→0.0078（19.98 Hz）。
- CPU governor ondemand→performance；停掉未接通的 BLE 外设广播，释放 2.4G。
- 阶跃实验确认固定加速度（≈0.16 m/s²）；1.0→0.25 前馈 boost 无收益；瓶颈在下位机固件，不改旧代码/固件无法再快。
- 手动 POST keep-alive：avg 8.4→6.65 ms（p95 13.8→11.7，n=40）。
