#!/usr/bin/env bash
# Compile-check firmware/App for the Cortex-M3 target against the REAL
# STM32F1 HAL headers, without needing the CubeMX project (used by CI).
#
#   tools/fw_compile_check.sh            # fetches HAL headers into build/fwcheck
#
# Reports warnings as errors and the code size of the application layers.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
WORK="$ROOT/build/fwcheck"
APP="$ROOT/firmware/App"
mkdir -p "$WORK/obj"

for r in stm32f1xx_hal_driver cmsis_device_f1 cmsis_core; do
  [ -d "$WORK/$r" ] || git clone -q --depth 1 "https://github.com/STMicroelectronics/$r.git" "$WORK/$r"
done

# HAL configuration = template with only the modules CubeMX enables for this board
KEEP="HAL_MODULE_ENABLED HAL_ADC_MODULE_ENABLED HAL_CORTEX_MODULE_ENABLED HAL_DMA_MODULE_ENABLED \
HAL_EXTI_MODULE_ENABLED HAL_FLASH_MODULE_ENABLED HAL_GPIO_MODULE_ENABLED HAL_I2C_MODULE_ENABLED \
HAL_IWDG_MODULE_ENABLED HAL_PWR_MODULE_ENABLED HAL_RCC_MODULE_ENABLED HAL_TIM_MODULE_ENABLED HAL_UART_MODULE_ENABLED"
CONF="$WORK/stm32f1xx_hal_conf.h"
cp "$WORK/stm32f1xx_hal_driver/Inc/stm32f1xx_hal_conf_template.h" "$CONF"
for m in $(grep -oE '^#define HAL_[A-Z0-9_]+_MODULE_ENABLED' "$CONF" | awk '{print $2}'); do
  case " $KEEP " in *" $m "*) ;; *) sed -i "s|^#define $m\$|/* #define $m */|" "$CONF" ;; esac
done
sed -i 's|^#define HAL_MODULE_ENABLED.*|#define HAL_MODULE_ENABLED|' "$CONF"
sed -i 's|#define HSE_VALUE    8000000U|#define HSE_VALUE    16000000U|' "$CONF"

CFLAGS=(-mcpu=cortex-m3 -mthumb -Os -std=c11 -g0 -ffunction-sections -fdata-sections
        -DSTM32F103xB -DUSE_HAL_DRIVER
        -Wall -Wextra -Wshadow -Wdouble-promotion -Wfloat-conversion -Wmissing-prototypes -Werror)
INC=(-I"$ROOT/tools/cubemx_stub" -I"$WORK" -I"$WORK/stm32f1xx_hal_driver/Inc"
     -I"$WORK/cmsis_device_f1/Include" -I"$WORK/cmsis_core/Include" -I"$WORK/cmsis_core/CMSIS/Core/Include"
     -I"$APP/config" -I"$APP/bsp" -I"$APP/drivers" -I"$APP/control" -I"$APP/services" -I"$APP/app")

OBJS=()
for src in $(find "$APP" -name '*.c' | sort); do
  obj="$WORK/obj/$(basename "${src%.c}").o"
  arm-none-eabi-gcc "${CFLAGS[@]}" "${INC[@]}" -c "$src" -o "$obj"
  OBJS+=("$obj")
done
echo "compiled ${#OBJS[@]} files for Cortex-M3 with -Werror: OK"
arm-none-eabi-size -t "${OBJS[@]}" | sed "s|$WORK/obj/||"
