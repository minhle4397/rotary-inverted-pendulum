/**
 * @file    app_fsm.c
 * @brief   System state machine.
 */
#include "app_fsm.h"

void app_fsm_init(app_fsm_t *f, uint16_t arming_ticks)
{
    f->state        = APP_ST_IDLE;
    f->timer        = 0u;
    f->arming_ticks = arming_ticks;
}

app_fsm_out_t app_fsm_step(app_fsm_t *f, const app_fsm_in_t *in)
{
    app_fsm_out_t o = {false, false, false, false, false};

    /* 1. transitions */
    switch (f->state) {
    case APP_ST_IDLE:
        if (in->fault) {
            f->state = APP_ST_FAULT;
        } else if (in->start_req && in->start_allowed) {
            f->state = APP_ST_ARMING;
            f->timer = 0u;
        } else {
            /* stay */
        }
        break;

    case APP_ST_ARMING:
        if (in->fault) {
            f->state = APP_ST_FAULT;
        } else if (in->stop_req) {
            f->state = APP_ST_IDLE;
        } else if (f->timer >= f->arming_ticks) {
            f->state           = APP_ST_RUN;
            o.reset_controller = true;
        } else {
            f->timer++;
        }
        break;

    case APP_ST_RUN:
        if (in->fault) {
            f->state = APP_ST_FAULT;
        } else if (in->stop_req) {
            f->state = APP_ST_IDLE;
        } else {
            /* stay */
        }
        break;

    case APP_ST_FAULT:
    default:
        f->state = APP_ST_FAULT;
        if (in->stop_req) {
            f->state       = APP_ST_IDLE;
            o.clear_faults = true;
        }
        break;
    }

    /* 2. outputs of the (new) state */
    o.bridge_enable  = (f->state == APP_ST_ARMING) || (f->state == APP_ST_RUN);
    o.motor_settled  = (f->state == APP_ST_RUN) || ((f->state == APP_ST_ARMING) && (f->timer >= f->arming_ticks));
    o.control_active = (f->state == APP_ST_RUN);
    return o;
}

const char *app_state_name(app_state_t s)
{
    switch (s) {
    case APP_ST_IDLE:
        return "IDLE";
    case APP_ST_ARMING:
        return "ARM";
    case APP_ST_RUN:
        return "RUN";
    case APP_ST_FAULT:
        return "FAULT";
    default:
        return "?";
    }
}
