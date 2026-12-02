/**
 * @file    app.h
 * @brief   Application entry points, called from the CubeMX main.c:
 *
 *   USER CODE BEGIN 2   ->  app_init();
 *   USER CODE BEGIN 3   ->  app_background();   (inside while(1))
 *
 * Timing model
 *   - 1 kHz TIM3 interrupt: sensors -> estimator -> safety -> FSM -> control -> PWM -> telemetry
 *   - background loop     : UART commands, telemetry DMA, LCD, buttons, LED, watchdog
 */
#ifndef APP_H
#define APP_H

#include <stdbool.h>
#include <stdint.h>

#include "app_fsm.h"
#include "rip_controller.h"

#define APP_MODE_OPENLOOP   (2u)     /* telemetry ctrl_mode value */
#define APP_OPENLOOP_VMAX   (6.0f)   /* V  */
#define APP_OPENLOOP_MAX_MS (3000u)  /* ms */

typedef struct {
    uint32_t    tick;
    app_state_t state;
    rip_mode_t  mode;
    bool        openloop;
    float       theta;
    float       alpha;
    float       dtheta;
    float       dalpha;
    float       voltage;
    float       current;
    float       energy;
    uint32_t    faults;
    uint16_t    exec_us;
    uint16_t    exec_us_max;
} app_status_t;

void app_init(void);
void app_background(void);

/* Requests from the HMI / command interface (background context) */
void app_request_start(void);
void app_request_stop(void);
/** Re-calibrate: arm = 0, pendulum = pi (hanging). Only accepted in IDLE. */
bool app_request_zero(void);
/**
 * Bring-up / system identification: apply a constant voltage for ms
 * milliseconds (|volts| <= 6 V, ms <= 3000), then return to IDLE.
 * Same arming sequence and safety checks as a normal run. IDLE only.
 */
bool app_request_openloop(float volts, uint16_t ms);
/** Consistent copy of the latest control-loop data. */
void app_get_status(app_status_t *out);

#endif /* APP_H */
