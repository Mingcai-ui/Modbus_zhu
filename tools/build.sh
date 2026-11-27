#!/usr/bin/env bash
# ============================================================
#  Modbus_zhu 命令行编译验证脚本（不依赖 EIDE / CubeIDE）
#  用途：改完代码先跑这个，确认"能编能链"，再去 IDE 里烧。
#  用法：bash tools/build.sh
#  说明：
#    - 使用 EIDE 自带的 arm-none-eabi-gcc（路径见下方 GCC 变量，可用环境变量覆盖）
#    - 源文件清单 / 头文件路径 / 宏 与 .eide/eide.yml 保持一致
#    - 输出到 build/makecheck/，不干扰 EIDE 的 build/Debug/
# ============================================================
set -e

GCC="${GCC:-C:/Users/17107/.eide/tools/gcc_arm/bin/arm-none-eabi-gcc.exe}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$ROOT/build/makecheck"
OBJ="$OUT/obj"

if [ ! -f "$GCC" ]; then
  echo "[ERROR] 找不到交叉编译器: $GCC"
  echo "        请确认 EIDE 已安装 GCC 工具链，或用 GCC=/path/to/gcc 指定"
  exit 1
fi

mkdir -p "$OBJ"
cd "$ROOT"

INCS=(
  -ICore/Inc
  -ICore/APP/Core
  -ICore/APP/CRC
  -ICore/APP/Transport
  -ICore/APP/Modbus
  -IDrivers/STM32F1xx_HAL_Driver/Inc
  -IDrivers/STM32F1xx_HAL_Driver/Inc/Legacy
  -IDrivers/CMSIS/Device/ST/STM32F1xx/Include
  -IDrivers/CMSIS/Include
)
DEFS=(-DDEBUG -DUSE_HAL_DRIVER -DSTM32F103xB)
CFLAGS=(
  -mcpu=cortex-m3 -mthumb -Og -Wall -Wextra -g
  -ffunction-sections -fdata-sections -funsigned-char
  --specs=nano.specs --specs=nosys.specs
)

APPS=(
  Core/APP/Core/tick.c
  Core/APP/CRC/CRC16.c
  Core/APP/Transport/frame.c
  Core/APP/Modbus/Mb_port.c
  Core/APP/Modbus/mb_master.c
)

CORES=(
  Core/Src/main.c
  Core/Src/gpio.c
  Core/Src/usart.c
  Core/Src/stm32f1xx_hal_msp.c
  Core/Src/stm32f1xx_it.c
  Core/Src/syscalls.c
  Core/Src/sysmem.c
  Core/Src/system_stm32f1xx.c
)

HALS=(
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal.c
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_cortex.c
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_exti.c
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash.c
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash_ex.c
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio.c
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio_ex.c
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_pwr.c
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc.c
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc_ex.c
  Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_uart.c
)

OBJS=()
for src in "${APPS[@]}" "${CORES[@]}" "${HALS[@]}"; do
  obj="$OBJ/$(basename "${src%.c}").o"
  "$GCC" -c -std=c11 "${INCS[@]}" "${DEFS[@]}" "${CFLAGS[@]}" -o "$obj" "$src"
  OBJS+=("$obj")
done

# 启动汇编文件（含预处理宏）
"$GCC" -c -x assembler-with-cpp "${DEFS[@]}" -mcpu=cortex-m3 -mthumb \
  -o "$OBJ/startup_stm32f103c8tx.o" Core/Startup/startup_stm32f103c8tx.s
OBJS+=("$OBJ/startup_stm32f103c8tx.o")

# 链接
"$GCC" "${CFLAGS[@]}" -T STM32F103C8TX_FLASH.ld -Wl,--gc-sections \
  -o "$OUT/Modbus_zhu.elf" "${OBJS[@]}"

echo "=============================================="
echo "  BUILD OK: $OUT/Modbus_zhu.elf"
arm-none-eabi-size "$OUT/Modbus_zhu.elf" 2>/dev/null || true
echo "=============================================="
