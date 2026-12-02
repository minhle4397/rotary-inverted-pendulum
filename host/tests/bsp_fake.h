/**
 * @file bsp_fake.h
 * @brief observable fake BSP for unit tests
 */

#ifndef BSP_FAKE_H
#define BSP_FAKE_H

#include <stdbool.h>
#include <stdint.h>

#include "bsp.h"

typedef struct {
    uint16_t pwm_a, pwm_b, adc_trig, period;
    bool     bridge_en;
    uint8_t  i2c_last[128];
    uint16_t i2c_len;
    uint8_t  tx[8192];
    uint32_t tx_len;
    uint8_t  rx[256];
    uint16_t rx_len, rx_pos;
    /* inputs / hooks for application-level tests */
    bsp_tick_cb_t tick_cb;      /**< set by bsp_tick_start, call it to run one control tick */
    uint16_t      enc_arm_raw;  /**< raw TIM4 counter */
    uint16_t      enc_pend_raw; /**< raw TIM2 counter */
    uint16_t      is_a_raw;     /**< IS1 ADC value */
    uint16_t      is_b_raw;     /**< IS2 ADC value */
    bool          estop_open;   /**< true: inhibit sense reads low even with the bridge enabled */
} bsp_fake_t;

extern bsp_fake_t g_fake;

void fake_reset(void);
void fake_rx_inject(const char *s);

#endif /* BSP_FAKE_H */