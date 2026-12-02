/**
 * @file    app_fsm.h
 * @brief   System state machine (pure logic, unit-tested).
 *
 *            start & allowed            ARMING_TICKS, no fault
 *   IDLE ------------------> ARMING -----------------------> RUN
 *    ^  ^                      |  stop                         | stop
 *    |  +----------------------+-------------------------------+
 *    |  stop (acknowledge)               any fault (from any state)
 *  FAULT <------------------------------------------------------
 *
 * IDLE  : bridge disabled (motor coasts, arm can be moved by hand)
 * ARMING: bridge enabled with 0 V for 10 ms, then the E-stop chain is checked
 * RUN   : controller active (swing-up / balance)
 * FAULT : bridge disabled; STOP clears the latched faults and returns to IDLE
 */
#ifndef APP_FSM_H
#define APP_FSM_H

#include <stdbool.h>
#include <stdint.h>

typedef enum { APP_ST_IDLE = 0, APP_ST_ARMING, APP_ST_RUN, APP_ST_FAULT } app_state_t;

typedef struct {
    bool start_req;
    bool stop_req;
    bool fault;         /**< any latched safety fault */
    bool start_allowed; /**< arm near centre          */
} app_fsm_in_t;

typedef struct {
    bool bridge_enable;
    bool motor_settled; /**< bridge enabled long enough to check the E-stop */
    bool control_active;
    bool reset_controller; /**< entering RUN this tick  */
    bool clear_faults;     /**< leaving FAULT this tick */
} app_fsm_out_t;

typedef struct {
    app_state_t state;
    uint16_t    timer;
    uint16_t    arming_ticks;
} app_fsm_t;

void          app_fsm_init(app_fsm_t *f, uint16_t arming_ticks);
app_fsm_out_t app_fsm_step(app_fsm_t *f, const app_fsm_in_t *in);
const char   *app_state_name(app_state_t s);

#endif /* APP_FSM_H */
