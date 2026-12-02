/**
 * @file    sim_io.h
 * @brief   Shared state between the simulated BSP (bsp_sim.c) and the SIL
 *          test bench (sil_main.c). Plays the role of the "hardware".
 */
#ifndef SIM_IO_H
#define SIM_IO_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "bsp.h"

typedef struct {
    /* inputs to the firmware (set by the test bench) */
    uint16_t enc_arm_raw;
    uint16_t enc_pend_raw;
    uint16_t is_a_raw;
    uint16_t is_b_raw;
    bool     estop_closed;
    bool     btn_start;
    bool     btn_stop;
    uint32_t millis;
    uint8_t  rx[512];
    uint16_t rx_len;
    uint16_t rx_pos;

    /* outputs of the firmware (read by the test bench) */
    uint16_t pwm_a;
    uint16_t pwm_b;
    uint16_t adc_trig;
    bool     bridge_en;
    bool     led;
    FILE    *uart_out;
    uint32_t uart_bytes;
    char     lcd[2][17];

    bsp_tick_cb_t tick_cb;
} sim_io_t;

extern sim_io_t g_sim;

#define SIM_PWM_PERIOD (3600u)

/** Inject a command line into the simulated UART RX. */
void sim_uart_inject(const char *text);

#endif /* SIM_IO_H */
