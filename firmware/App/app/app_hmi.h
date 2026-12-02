/**
 * @file    app_hmi.h
 * @brief   Local HMI: START/STOP buttons, status LED, 16x2 LCD.
 *
 *   LED  IDLE: 1 Hz blink | ARM/RUN: on | FAULT: 5 Hz blink
 *   LCD  row 0: state, mode, alpha     e.g. "RUN BAL a    0.1"
 *        row 1: theta, voltage         e.g. "t  12.3 V  7.60 "
 *        FAULT: "FAULT 0x02" / "ARM LIMIT  STOP"
 */
#ifndef APP_HMI_H
#define APP_HMI_H

#include <stdint.h>

#include "app.h"

void app_hmi_init(void);
void app_hmi_poll(uint32_t now_ms);

/** Format the two LCD rows from a status (pure, unit-tested). */
void app_hmi_format(const app_status_t *st, char row0[17], char row1[17]);

#endif /* APP_HMI_H */
