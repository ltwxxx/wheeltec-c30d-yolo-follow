# C30D STM32 固件：解除限速版本（unlimited）

来源：`R550_C30D(2.0)_Mini小车STM32源码_GMR编码器_2026.09.21.zip`（WHEELTEC 官方 Keil MDK 工程，STM32F407ZG，FreeRTOS V9，ARMCC 5）。
原版预编译 hex 备份：`backup/WHEELTEC-original.hex`（sha256 见 `backup/SHA256SUMS.txt`）。

- `c30d-stm32-unlimited/`：官方工程原样 + 已打补丁的 `BALANCE/balance.c`
- `backup/`：原厂 `WHEELTEC.hex` 和校验和
- 补丁只改 `BALANCE/balance.c` 一个文件（13 处），其它文件与原版一致。

## 改动内容（BALANCE/balance.c）

| # | 位置 | 原值 | 新值 | 含义 |
|---|---|---|---|---|
| 1 | `Drive_Motor()` `float amplitude=3.5;` | 3.5 m/s | **12.0 m/s** | 车轮目标速度限幅（Vx/Vy/Vz 和三轴逆解后的 MOTOR_x.Target 都按它钳制） |
| 2 | `Limit_Pwm(16700)` | 16700 | **16799** | PWM 限幅（TIM1 ARR=16799，即 100% 占空比） |
| 3 | `Incremental_PI_A/B/C/D` 的 `if(Pwm>±16700)` | ±16700 | **±16799** | 4 个速度环 PI 输出钳制到满量程 |
| 4 | `Turn_Off()` `if(voltage<10 …)` | 10 V | **0 V（等效关闭低压断电）** | 电池低压断电阈值（`EN==0` 和 `Flag_Stop==1` 仍生效） |
| 5 | `Smooth_control()` `step=0.01`（及 PS2 的 0.05） | 0.01/0.05 | **0.6** | 加速斜坡：100 Hz 控制周期下每步 +0.6 m/s → 60 m/s²，等效取消斜坡（原来 1 m/s²；实测 0→0.25 m/s 约 0.29 s 起步） |

## 编译 / 烧录（GCC 构建已成功，见 BUILD.md）

官方工程是 **Keil MDK（ARMCC 5，`__asm` 内联汇编在 `SYSTEM/sys/sys.c`，FreeRTOS 为 RVDS 端口）**。
已用 **Arm GNU Toolchain 16.2.Rel1**（arm-none-eabi-gcc，带 newlib）通过 `gcc_build/build.sh` 构建成功，产物在 `../unlimited-build/WHEELTEC-unlimited-gcc.hex`（详见 `BUILD.md`）。也可用 Keil 打开 `USER/WHEELTEC.uvprojx` → Build。

**✅ 已于 2026-12-29 16:05 远程烧录成功并运行**（见 `docs/test-result.md` §21）：

- 通道：**板子 USB Type‑C 口 = 第二颗 CH9102（serial 5CF0013742，USART3）**，插 Mac 后是 `/dev/cu.usbserial-5CF00137421`；
  它的 **DTR/RTS 就是一键下载电路**：转 DTR/RTS 状态 → 复位 + BOOT0=1 → **76800 8E1 发 `0x7F` 收到 `0x79`**（bootloader 0x31，PID 0x0413）。
- 用 `tools/stm32_isp.py`（纯 pyserial 的 AN3155 客户端）完成：整片读回备份 → 擦 0–4 扇区 → 写 → 读回校验 → `GO 0x08000000`。
- 备份：`backup/C30D-flash-readback-20261229-1555.bin`（1MB，sha256 `09f745c3…deec2`，**与原厂 hex 逐字节一致**）；车端 `/home/wheeltec/btf-backups/stm32-20261229/`。
  参数区在扇区 7（0x08060000，全 FF=默认值），只擦 0–4，未动。
- 写入的固件：`unlimited-build/WHEELTEC-unlimited-gcc.bin`（123684 B，sha256 `59de92a2…5e048`），读回校验一致。
- 修复过启动文件 bug：GCC 的 `Reset_Handler` 原缺 `.data` 拷贝 / `.bss` 清零（第一次刷完 GO 后卡死），已补上。
- 修复过右轮不转：`HARDWARE/motor.c` 的 `TIM1_PWM_Init` 未初始化栈上结构体字段（TIM_RepetitionCounter/TIM_Pulse/OutputNState）→ TIM1（C/D 右轮）输出异常，已显式置 0；重刷后 forward vx 0.274 / back −0.256 / left wz +0.268 / right −0.193 全部正常。
- 烧后状态：idle、can_arm=true、errors=[]、odom ~20Hz、scan ~45ms、cam ~7fps、5 门全过、10.98V。

## 风险

- 取消 10 V 低压断电：电池过放可能损坏电池/掉电复位；仍可用使能开关（EN）和软件失能（Flag_Stop）停车。
- amplitude 12 m/s 是远大于电机实际能力的上限（只是不再由固件提前钳制），真实最高速仍受电机/电池/机械限制；PWM 满量程 16799 也是同一性质。
- 加速度斜坡取消后，指令阶跃会直接变成满 PWM 冲击，可能打滑/过流/保护。
- 原厂 hex 备份：`backup/WHEELTEC-original.hex`；整片读回备份见上。
