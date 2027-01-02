#!/bin/bash
# GCC build for WHEELTEC C30D STM32F407 firmware (ported from Keil MDK project)
set -u
TC="${TC:-/tmp/armtc/expanded/Payload/bin}"
CC="$TC/arm-none-eabi-gcc"
OBJCOPY="$TC/arm-none-eabi-objcopy"
SIZE="$TC/arm-none-eabi-size"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/gcc_build/out"; mkdir -p "$OUT"
CFLAGS="-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -O2 -g -ffunction-sections -fdata-sections -fno-common -DSTM32F40_41xxx -DUSE_STDPERIPH_DRIVER -D__FPU_PRESENT=1 -D__TARGET_FPU_VFP -DARM_MATH_CM4 -DUSE_USB_OTG_FS -DSYSTEM_SUPPORT_OS=1 -Wno-error -Wno-builtin-macro-redefined -include gcc_build/gcc_compat.h"
INC="-I$ROOT/CORE -I$ROOT/SYSTEM/delay -I$ROOT/SYSTEM/sys -I$ROOT/SYSTEM/usart -I$ROOT/USER -I$ROOT/FWLIB/inc -I$ROOT/FreeRTOS/include -I$ROOT/FreeRTOS/portable/GCC/ARM_CM4F -I$ROOT/BALANCE -I$ROOT/HARDWARE -I$ROOT/HARDWARE/MPU6050 -I$ROOT/AutoRecharge -I$ROOT/HARDWARE/ICM20948 -I$ROOT/HARDWARE/USB/STM32_USB_Host_Library/Class/HID/Inc -I$ROOT/HARDWARE/USB/STM32_USB_Host_Library/Core/Inc -I$ROOT/HARDWARE/USB/USB_HOST/App -I$ROOT/HARDWARE/USB/USB_HOST/Target"
cd "$ROOT"
SRCS="USER/main.c USER/stm32f4xx_it.c USER/system_stm32f4xx.c HARDWARE/adc.c HARDWARE/can.c HARDWARE/encoder.c HARDWARE/key.c HARDWARE/LED.C HARDWARE/motor.c HARDWARE/oled.c HARDWARE/pstwo.c HARDWARE/timer.c HARDWARE/usartx.c AutoRecharge/AutoRecharge.c HARDWARE/ICM20948/ICM20948.c HARDWARE/MPU6050/MPU6050.c HARDWARE/I2C.c HARDWARE/bsp_gamepad.c HARDWARE/stmflash.c SYSTEM/delay/delay.c SYSTEM/sys/sys.c SYSTEM/usart/usart.c FWLIB/src/misc.c FWLIB/src/stm32f4xx_gpio.c FWLIB/src/stm32f4xx_rcc.c FWLIB/src/stm32f4xx_syscfg.c FWLIB/src/stm32f4xx_usart.c FWLIB/src/stm32f4xx_adc.c FWLIB/src/stm32f4xx_can.c FWLIB/src/stm32f4xx_tim.c FWLIB/src/stm32f4xx_pwr.c FWLIB/src/stm32f4xx_hal_hcd.c FWLIB/src/stm32f4xx_ll_usb.c FreeRTOS/croutine.c FreeRTOS/event_groups.c FreeRTOS/list.c FreeRTOS/queue.c FreeRTOS/tasks.c FreeRTOS/timers.c FreeRTOS/portable/GCC/ARM_CM4F/port.c FreeRTOS/portable/MemMang/heap_4.c BALANCE/system.c BALANCE/balance.c BALANCE/robot_select_init.c BALANCE/show.c BALANCE/imu_task.c HARDWARE/check.c HARDWARE/USB/STM32_USB_Host_Library/Core/Src/usbh_core.c HARDWARE/USB/STM32_USB_Host_Library/Core/Src/usbh_ctlreq.c HARDWARE/USB/STM32_USB_Host_Library/Core/Src/usbh_ioreq.c HARDWARE/USB/STM32_USB_Host_Library/Core/Src/usbh_pipes.c HARDWARE/USB/STM32_USB_Host_Library/Class/HID/Src/usbh_hid.c HARDWARE/USB/STM32_USB_Host_Library/Class/HID/Src/usbh_hid_keybd.c HARDWARE/USB/STM32_USB_Host_Library/Class/HID/Src/usbh_hid_mouse.c HARDWARE/USB/STM32_USB_Host_Library/Class/HID/Src/usbh_hid_parser.c HARDWARE/USB/USB_HOST/Target/usbh_conf.c HARDWARE/USB/USB_HOST/App/usb_host.c HARDWARE/USB/USB_HOST/App/usbh_os_middleware.c HARDWARE/USB/USB_HOST/App/usbh_hid_GamePad.c HARDWARE/USB/USB_HOST/App/xbox360_gamepad.c HARDWARE/USB/USB_HOST/App/WiredPS2_gamepad.c"
fail=0; n=0
for s in $SRCS; do
  n=$((n+1))
  o="$OUT/$(echo "$s" | tr '/.' '__').o"
  extra=""; case "$s" in *.C) extra="-x c";; esac
  if ! $CC $CFLAGS $INC $extra -c "$s" -o "$o" 2> "$o.log"; then echo "FAIL $s"; head -8 "$o.log" | sed 's/^/    /'; fail=$((fail+1)); fi
done
$CC $CFLAGS $INC -c gcc_build/startup_gcc.s -o "$OUT/startup_gcc.o" 2> "$OUT/startup.log" || { echo FAIL startup; head -10 "$OUT/startup.log"; fail=$((fail+1)); }
echo "compiled $n sources, failures=$fail"
if [ "$fail" = 0 ]; then
  $CC -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Wl,--gc-sections -Wl,-Map="$OUT/firmware.map" -T gcc_build/linker.ld "$OUT"/*.o -o "$OUT/firmware.elf" -lm -lc -lgcc -lnosys 2> "$OUT/link.log" || { echo LINK_FAIL; head -20 "$OUT/link.log"; exit 1; }
  $OBJCOPY -O ihex "$OUT/firmware.elf" "$OUT/firmware.hex"
  $OBJCOPY -O binary "$OUT/firmware.elf" "$OUT/firmware.bin"
  $SIZE "$OUT/firmware.elf"
  echo "BUILD_OK $OUT/firmware.hex"
fi
