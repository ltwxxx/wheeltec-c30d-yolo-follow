# GCC 构建（从 Keil MDK 工程移植）

官方的 C30D STM32 源码是 **Keil MDK（ARMCC 5）** 工程：`SYSTEM/sys/sys.c` 有 `__asm` 内联汇编，
FreeRTOS V9 只带 RVDS 端口，启动文件是 Keil 汇编语法。本目录加了一套 GCC 构建脚本，用
**Arm GNU Toolchain 16.2.Rel1（arm-none-eabi-gcc，带 newlib）** 已实际构建成功：

```
firmware/c30d-stm32-unlimited/gcc_build/
  build.sh          # 一键构建：61 个源文件 + startup_gcc.s -> out/firmware.{elf,hex,bin}
  startup_gcc.s     # 由 CORE/startup_stm32f40_41xxx.s 转写的 GCC 启动文件（向量表 + Reset_Handler）
  linker.ld         # 1 MB FLASH @0x08000000，128 KB RAM @0x20000000
  gcc_compat.h      # __weak/__packed/__align/__nop 宏（用 -include 强制包含）
firmware/c30d-stm32-unlimited/FreeRTOS/portable/GCC/ARM_CM4F/
  port.c portmacro.h   # FreeRTOS V10.4.3 的 GCC ARM_CM4F 端口（替代 RVDS 端口）
firmware/unlimited-build/
  WHEELTEC-unlimited-gcc.hex / .bin / firmware.elf / firmware.map   # GCC 构建产物（含补丁）
```

## 为 GCC 做的移植改动（仅编译适配，不改变功能）

| 文件 | 改动 |
|---|---|
| `SYSTEM/sys/sys.c` | 4 个 Keil `__asm void …` 函数（`WFI_SET`/`INTX_DISABLE`/`INTX_ENABLE`/`MSR_MSP`）改写为 GCC `__asm volatile` 内联汇编 |
| `FreeRTOS/portable/GCC/ARM_CM4F/{port.c,portmacro.h}` | 新增：来自 FreeRTOS-Kernel V10.4.3 的 GCC 端口（原工程只有 RVDS/ARMCC 端口） |
| `FreeRTOSConfig.h` | 已有 `#define xPortPendSVHandler PendSV_Handler` / `vPortSVCHandler SVC_Handler`，GCC 端口沿用 |
| `gcc_build/gcc_compat.h` | 定义 `__weak/__packed/__align/__nop`（Keil 扩展 → GCC attribute/内建） |
| `gcc_build/startup_gcc.s`、`linker.ld` | GCC 启动文件与链接脚本（从 Keil 启动文件的 DCD 向量表逐项转写） |
| `gcc_build/build.sh` | 编译全部 61 个源；`HARDWARE/LED.C` 用 `-x c` 强制按 C 编译（否则 GCC 按 C++ 处理会 name-mangle）；`-include gcc_build/gcc_compat.h` |

结果：`text 121136 / data 2428 / bss 45216`，输出 `WHEELTEC-unlimited-gcc.hex`（在被加入仓库的源码上构建，包含解除限速补丁）。
验证：反汇编 `Drive_Motor` 里的 `vmov.f32 #40 → 0x41400000 = 12.0 / -12.0`、`Smooth_control` 字面量池 `0x8000ebc = 0.6f`。

## 如何重新构建

```bash
# 任何带 newlib 的 arm-none-eabi-gcc 均可，例如 Arm GNU Toolchain 16.2.Rel1
export TC=/path/to/arm-gnu-toolchain/bin
bash firmware/c30d-stm32-unlimited/gcc_build/build.sh
# 产物: firmware/c30d-stm32-unlimited/gcc_build/out/firmware.hex
```

> 注意：GCC 版是重新编译的固件（新 hex），与原厂 Keil 编译的 `backup/WHEELTEC-original.hex` 不是逐字节相同；
> 刷写前整片 Flash 读回备份：`backup/C30D-flash-readback-20261229-1555.bin`（与原厂 hex 一致）。
> **已烧录**（2026-12-29 16:05，通过 Type-C CH9102 的 DTR/RTS 自举 + `tools/stm32_isp.py`），车端现在跑的就是本 GCC 构建。
