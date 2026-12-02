/**
 * @file    bsp_stm32f1.c
 * @brief   BSP implementation for STM32F103C8T6 on top of STM32CubeMX/HAL.
 *
 * Required CubeMX configuration:
 *   TIM1  CH1 PWM (PA8), CH4 PWM (PA11), CH3 PWM no output, ARR 3599 -> 20 kHz
 *   TIM2  encoder PA15/PB3 (pendulum), TIM4 encoder PB6/PB7 (arm)
 *   TIM3  PSC 71, ARR 999 -> 1 kHz update interrupt (control tick)
 *   ADC1  IN2, IN3, scan, ext. trigger TIM1 CC3, DMA circular half-word
 *   USART1 921600 Bd, DMA TX normal + RX circular, global IRQ enabled
 *   I2C2  100 kHz,  HAL time base = SysTick
 *   GPIO labels: BRIDGE_EN (PB0 out), ESTOP_SENSE (PB1 in, no pull),
 *                BTN_STOP (PB12), BTN_START (PB13), LED_STATUS (PC13)
 */
#include "bsp.h"

#include <stddef.h>

#include "board_config.h"
#include "main.h" /* CubeMX: HAL + pin labels */

extern TIM_HandleTypeDef  htim1;
extern TIM_HandleTypeDef  htim2;
extern TIM_HandleTypeDef  htim3;
extern TIM_HandleTypeDef  htim4;
extern ADC_HandleTypeDef  hadc1;
extern UART_HandleTypeDef huart1;
extern I2C_HandleTypeDef  hi2c2;

#if !defined(BRIDGE_EN_Pin) || !defined(ESTOP_SENSE_Pin) || !defined(BTN_START_Pin) || !defined(BTN_STOP_Pin) ||       \
    !defined(LED_STATUS_Pin)
#error "CubeMX GPIO user labels missing: BRIDGE_EN, ESTOP_SENSE, BTN_START, BTN_STOP, LED_STATUS (GUIDE step 8)"
#endif

#define ADC_CHANNELS (2u)
#define ADC_BUF_LEN  (ADC_CHANNELS * BOARD_ADC_SAMPLES_PER_TICK)
#define UART_RX_LEN  (128u)

static volatile uint16_t s_adc_buf[ADC_BUF_LEN];
static uint8_t           s_rx_buf[UART_RX_LEN];
static uint16_t          s_rx_pos;
static bsp_tick_cb_t     s_tick_cb;
static uint32_t          s_cycles_per_us = 72u;

/* ------------------------------------------------------------------ lifecycle */
void bsp_init(void)
{
    bsp_bridge_enable(false);

    /* DWT cycle counter: execution-time measurement of the control tick */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_cycles_per_us = HAL_RCC_GetHCLKFreq() / 1000000u;

    /* Quadrature encoders (x4) */
    (void)HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    (void)HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

    /* PWM: both half-bridges low (motor terminals at GND while INH is high) */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0u);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, 0u);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, BOARD_ADC_TRIG_MIN_CNT);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    (void)HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3); /* no pin: ADC trigger only */

    /* Current sense: ADC triggered by TIM1 CC3 once per PWM period, DMA circular.
     * The DMA interrupts are not needed: the control tick averages the buffer. */
    (void)HAL_ADCEx_Calibration_Start(&hadc1);
    (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(uintptr_t)s_adc_buf, ADC_BUF_LEN);
    __HAL_DMA_DISABLE_IT(hadc1.DMA_Handle, DMA_IT_TC | DMA_IT_HT);

    /* UART RX: circular DMA, polled from the background loop */
    s_rx_pos = 0u;
    (void)HAL_UART_Receive_DMA(&huart1, s_rx_buf, UART_RX_LEN);
    __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_TC | DMA_IT_HT);
}

void bsp_tick_start(bsp_tick_cb_t cb)
{
    s_tick_cb = cb;
    (void)HAL_TIM_Base_Start_IT(&htim3);
}

/* HAL weak callback. CubeMX must use SysTick as HAL time base, otherwise
 * main.c also defines this function (duplicate symbol). */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if ((htim->Instance == TIM3) && (s_tick_cb != NULL)) {
        s_tick_cb();
    }
}

/* Restart RX after a UART error (overrun/noise/framing aborts the DMA in HAL). */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        s_rx_pos = 0u;
        (void)HAL_UART_Receive_DMA(&huart1, s_rx_buf, UART_RX_LEN);
        __HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_TC | DMA_IT_HT);
    }
}

/* ------------------------------------------------------------------ sensors */
uint16_t bsp_enc_arm_raw(void)
{
    return (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
}

uint16_t bsp_enc_pend_raw(void)
{
    return (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
}

void bsp_current_raw(uint16_t *is_a, uint16_t *is_b)
{
    uint32_t s1 = 0u;
    uint32_t s2 = 0u;
    for (uint32_t i = 0u; i < BOARD_ADC_SAMPLES_PER_TICK; i++) {
        s1 += s_adc_buf[(ADC_CHANNELS * i) + 0u]; /* rank 1: IN2 = IS1 */
        s2 += s_adc_buf[(ADC_CHANNELS * i) + 1u]; /* rank 2: IN3 = IS2 */
    }
    /* Raw IS1/IS2 order: BOARD_IS_SWAP is applied by the caller (app.c), not here. */
    *is_a = (uint16_t)(s1 / BOARD_ADC_SAMPLES_PER_TICK);
    *is_b = (uint16_t)(s2 / BOARD_ADC_SAMPLES_PER_TICK);
}

/* ------------------------------------------------------------------ power stage */
uint16_t bsp_pwm_period(void)
{
    return (uint16_t)(__HAL_TIM_GET_AUTORELOAD(&htim1) + 1u);
}

void bsp_pwm_set(uint16_t cmp_a, uint16_t cmp_b)
{
    /* CCR preload is enabled by HAL_TIM_PWM_ConfigChannel: update at next period */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, cmp_a);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, cmp_b);
}

void bsp_adc_trigger_set(uint16_t cmp)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, cmp);
}

void bsp_bridge_enable(bool enable)
{
    HAL_GPIO_WritePin(BRIDGE_EN_GPIO_Port, BRIDGE_EN_Pin, enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool bsp_bridge_inhibit_sense(void)
{
    return HAL_GPIO_ReadPin(ESTOP_SENSE_GPIO_Port, ESTOP_SENSE_Pin) == GPIO_PIN_SET;
}

/* ------------------------------------------------------------------ HMI */
bool bsp_btn_start_raw(void)
{
    return HAL_GPIO_ReadPin(BTN_START_GPIO_Port, BTN_START_Pin) == GPIO_PIN_RESET;
}

bool bsp_btn_stop_raw(void)
{
    return HAL_GPIO_ReadPin(BTN_STOP_GPIO_Port, BTN_STOP_Pin) == GPIO_PIN_RESET;
}

void bsp_led_set(bool on)
{
    /* LED cathode on PC13: active low */
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

bool bsp_i2c_write(uint8_t addr7, const uint8_t *buf, uint16_t len)
{
    return HAL_I2C_Master_Transmit(&hi2c2, (uint16_t)((uint16_t)addr7 << 1), (uint8_t *)(uintptr_t)buf, len, 20u) ==
           HAL_OK;
}

/* ------------------------------------------------------------------ serial */
bool bsp_uart_tx_busy(void)
{
    return huart1.gState != HAL_UART_STATE_READY;
}

bool bsp_uart_tx(const uint8_t *buf, uint16_t len)
{
    if (bsp_uart_tx_busy()) {
        return false;
    }
    return HAL_UART_Transmit_DMA(&huart1, (uint8_t *)(uintptr_t)buf, len) == HAL_OK;
}

uint16_t bsp_uart_rx(uint8_t *buf, uint16_t max)
{
    const uint16_t head = (uint16_t)(UART_RX_LEN - __HAL_DMA_GET_COUNTER(huart1.hdmarx));
    uint16_t       n    = 0u;
    while ((s_rx_pos != head) && (n < max)) {
        buf[n++] = s_rx_buf[s_rx_pos];
        s_rx_pos = (uint16_t)((s_rx_pos + 1u) % UART_RX_LEN);
    }
    return n;
}

/* ------------------------------------------------------------------ time */
uint32_t bsp_millis(void)
{
    return HAL_GetTick();
}

void bsp_delay_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

uint32_t bsp_cycles(void)
{
    return DWT->CYCCNT;
}

uint32_t bsp_cycles_per_us(void)
{
    return s_cycles_per_us;
}

/* ------------------------------------------------------------------ system */
void bsp_watchdog_kick(void)
{
#ifdef HAL_IWDG_MODULE_ENABLED
    extern IWDG_HandleTypeDef hiwdg;
    (void)HAL_IWDG_Refresh(&hiwdg);
#endif
}

uint32_t bsp_irq_lock(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

void bsp_irq_unlock(uint32_t key)
{
    __set_PRIMASK(key);
}
