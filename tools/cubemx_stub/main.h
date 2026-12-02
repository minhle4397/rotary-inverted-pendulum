/**
 * @file    main.h  (STUB - only for tools/fw_compile_check.sh / CI)
 * @brief   Mimics the main.h that STM32CubeMX generates for this board, so
 *          firmware/App/bsp/bsp_stm32f1.c can be compile-checked against the
 *          real HAL before the CubeMX project exists. NOT used in the real build.
 */
#ifndef MAIN_H
#define MAIN_H

#include "stm32f1xx_hal.h"

void Error_Handler(void);

/* GPIO user labels (Table 3.11) - the names must match the CubeMX labels */
#define LED_STATUS_Pin        GPIO_PIN_13
#define LED_STATUS_GPIO_Port  GPIOC
#define BRIDGE_EN_Pin         GPIO_PIN_0
#define BRIDGE_EN_GPIO_Port   GPIOB
#define ESTOP_SENSE_Pin       GPIO_PIN_1
#define ESTOP_SENSE_GPIO_Port GPIOB
#define BTN_STOP_Pin          GPIO_PIN_12
#define BTN_STOP_GPIO_Port    GPIOB
#define BTN_START_Pin         GPIO_PIN_13
#define BTN_START_GPIO_Port   GPIOB
#define ENC_ARM_Z_Pin         GPIO_PIN_8
#define ENC_ARM_Z_GPIO_Port   GPIOB
#define ENC_PEND_Z_Pin        GPIO_PIN_9
#define ENC_PEND_Z_GPIO_Port  GPIOB

#endif /* MAIN_H */
