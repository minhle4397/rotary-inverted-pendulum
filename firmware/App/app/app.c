/**
 * @file    app.c
 * @brief   Application: wires drivers, services and the controller together.
 */
#include "app.h"

#include <string.h>

#include "app_cmd.h"
#include "app_hmi.h"
#include "app_params.h"
#include "board_config.h"
#include "bsp.h"
#include "cmd.h"
#include "ctrl_math.h"
#include "current_sense.h"
#include "encoder.h"
#include "motor.h"
#include "rip_params_autogen.h"
#include "safety.h"
#include "strfmt.h"
#include "telemetry.h"

/* ------------------------------------------------------------- module state */
static encoder_t       s_enc_arm;
static encoder_t       s_enc_pend;
static motor_t         s_motor;
static current_sense_t s_cs;
static rip_ctrl_t      s_ctrl;
static safety_t        s_safety;
static app_fsm_t       s_fsm;

/* background -> ISR requests: set by the background, read and cleared by the ISR
   (the background cannot run in the middle of the ISR, so no update is lost) */
static volatile bool     s_req_start;
static volatile bool     s_req_stop;
static volatile bool     s_req_zero;
static volatile float    s_ol_volts; /* open-loop test request */
static volatile uint16_t s_ol_ms_req;

/* ISR -> background */
static volatile uint32_t s_tick;
static app_status_t      s_status; /* written in ISR, copied with IRQs locked */
static bool              s_motor_settled;
static uint32_t          s_last_exec_us;
static uint32_t          s_wdg_tick;
static uint16_t          s_ol_left; /* remaining open-loop ticks (ISR) */
static bool              s_ol_done;

/* -------------------------------------------------------------- control tick */
static void app_control_tick(void)
{
    const uint32_t t0 = bsp_cycles();
    s_tick++;

    /* 1. sensors ------------------------------------------------------------ */
    encoder_update(&s_enc_arm, bsp_enc_arm_raw());
    encoder_update(&s_enc_pend, bsp_enc_pend_raw());
    if (s_req_zero) {
        s_req_zero = false;
        if (s_fsm.state == APP_ST_IDLE) {
            encoder_rezero(&s_enc_arm, 0.0f);
            encoder_rezero(&s_enc_pend, CTRL_PI);
            rip_ctrl_reset_estimator(&s_ctrl); /* no velocity spike from the angle jump */
        }
    }

    rip_ctrl_params_t newp;
    if (app_params_fetch(&newp)) {
        rip_ctrl_set_params(&s_ctrl, &newp);
    }
    rip_ctrl_update_state(&s_ctrl, encoder_angle(&s_enc_arm), encoder_angle(&s_enc_pend));
    const rip_state_t *x = rip_ctrl_state(&s_ctrl);

    uint16_t raw_a;
    uint16_t raw_b;
    bsp_current_raw(&raw_a, &raw_b);
#if BOARD_IS_SWAP
    {
        const uint16_t tmp = raw_a; /* IS1 belongs to half-bridge B on this board */
        raw_a              = raw_b;
        raw_b              = tmp;
    }
#endif
    const current_meas_t cm = current_sense_update(&s_cs, raw_a, raw_b, &s_motor);

    /* 2. safety ------------------------------------------------------------- */
    const safety_in_t sin = {
        .motor_active  = s_motor_settled,
        .inh_high      = bsp_bridge_inhibit_sense(),
        .theta         = x->theta,
        .dtheta        = x->dtheta,
        .dalpha        = x->dalpha,
        .current       = cm.amps,
        .current_valid = cm.valid,
        .driver_fault  = cm.driver_fault,
        .exec_us       = s_last_exec_us,
    };
    const uint32_t faults = safety_check(&s_safety, &sin);

    /* 3. state machine ------------------------------------------------------ */
    const app_fsm_in_t fin = {
        .start_req     = s_req_start,
        .stop_req      = s_req_stop || s_ol_done,
        .fault         = (faults != 0u),
        .start_allowed = fabsf(x->theta) < CTRL_DEG2RAD(APP_START_WINDOW_DEG),
    };
    s_req_start            = false;
    s_req_stop             = false;
    s_ol_done              = false;
    const app_fsm_out_t fo = app_fsm_step(&s_fsm, &fin);
    if (fo.clear_faults) {
        safety_clear(&s_safety);
    }
    if (fo.reset_controller) {
        rip_ctrl_reset_mode(&s_ctrl);
        s_ol_left   = s_ol_ms_req; /* 0 = normal swing-up/balance run */
        s_ol_ms_req = 0u;
    }
    if (!fo.control_active) {
        s_ol_left = 0u;
    }
    if (s_fsm.state != APP_ST_ARMING) {
        /* An open-loop request lives only through ARMING: consumed above when entering
           RUN, or dropped when START was refused, STOP was pressed or a fault occurred,
           so that the next normal START is not turned into an open-loop run. */
        s_ol_ms_req = 0u;
    }
    s_motor_settled = fo.motor_settled;

    /* 4. control + actuation ------------------------------------------------ */
    rip_ctrl_out_t co   = {0.0f, 0.0f, 0.0f, rip_ctrl_mode(&s_ctrl), false};
    uint8_t        mode = 0xFFu; /* telemetry: 0 swing-up, 1 balance, 2 open loop, 0xFF off */
    if (fo.control_active && (s_ol_left > 0u)) {
        /* bring-up / identification: constant voltage, all protections active */
        co.voltage = s_ol_volts;
        co.energy  = rip_energy(&s_ctrl.p, x->alpha, x->dalpha);
        mode       = APP_MODE_OPENLOOP;
        if (--s_ol_left == 0u) {
            s_ol_done = true; /* back to IDLE next tick */
        }
    } else if (fo.control_active) {
        co   = rip_ctrl_compute(&s_ctrl);
        mode = (uint8_t)co.mode;
    } else {
        co.energy = rip_energy(&s_ctrl.p, x->alpha, x->dalpha);
    }
    motor_enable(&s_motor, fo.bridge_enable);
    motor_set_voltage(&s_motor, fo.control_active ? co.voltage : 0.0f);

    /* 5. telemetry + status (exec_us = previous tick, measured over the whole tick) */
    const tlm_sample_t smp = {
        .tick      = s_tick,
        .theta     = x->theta,
        .alpha     = x->alpha,
        .dtheta    = x->dtheta,
        .dalpha    = x->dalpha,
        .voltage   = motor_voltage(&s_motor),
        .current   = cm.amps,
        .energy    = co.energy,
        .app_state = (uint8_t)s_fsm.state,
        .ctrl_mode = mode,
        .faults    = (uint16_t)faults,
        .exec_us   = (uint16_t)s_last_exec_us,
    };
    telemetry_push_sample(&smp);

    s_status.tick     = s_tick;
    s_status.state    = s_fsm.state;
    s_status.mode     = co.mode;
    s_status.openloop = (mode == APP_MODE_OPENLOOP);
    s_status.theta    = x->theta;
    s_status.alpha    = x->alpha;
    s_status.dtheta   = x->dtheta;
    s_status.dalpha   = x->dalpha;
    s_status.voltage  = smp.voltage;
    s_status.current  = cm.amps;
    s_status.energy   = co.energy;
    s_status.faults   = faults;
    s_status.exec_us  = (uint16_t)s_last_exec_us;
    if (s_status.exec_us > s_status.exec_us_max) {
        s_status.exec_us_max = s_status.exec_us;
    }

    /* 6. execution time of this whole tick, checked by safety in the next one */
    const uint32_t cyc = bsp_cycles_per_us();
    s_last_exec_us     = (cyc > 0u) ? ((bsp_cycles() - t0) / cyc) : 0u;
}

/* ------------------------------------------------------------------ public */
void app_init(void)
{
    /* module state: explicit, so app_init() fully restarts the application */
    s_req_start     = false;
    s_req_stop      = false;
    s_req_zero      = false;
    s_ol_volts      = 0.0f;
    s_ol_ms_req     = 0u;
    s_ol_left       = 0u;
    s_ol_done       = false;
    s_tick          = 0u;
    s_wdg_tick      = 0u;
    s_motor_settled = false;
    s_last_exec_us  = 0u;
    memset(&s_status, 0, sizeof s_status);

    bsp_init();
    telemetry_init();
    app_params_init();

    /* Power-up calibration: arm at the centre mark, pendulum hanging still. */
    encoder_init(&s_enc_arm, (int8_t)BOARD_ENC_ARM_DIR, RIP_ENC_CPR, 0.0f);
    encoder_init(&s_enc_pend, (int8_t)BOARD_ENC_PEND_DIR, RIP_ENC_CPR, CTRL_PI);

    motor_init(&s_motor, BOARD_VBUS_NOMINAL_V, (int8_t)BOARD_MOTOR_DIR);
    current_sense_init(&s_cs, BOARD_IS_R_OHM, BOARD_IS_KILIS, BOARD_ADC_VREF_V, (uint16_t)BOARD_ADC_FULL_SCALE,
                       (uint16_t)BOARD_IS_FAULT_RAW, BOARD_IS_MIN_DUTY);
    rip_ctrl_init(&s_ctrl, app_params_get());

    const safety_cfg_t scfg = {
        .theta_trip   = RIP_S_THETA_TRIP,
        .i_trip       = SAFETY_I_TRIP_A,
        .i_trip_ticks = (uint16_t)SAFETY_I_TRIP_TICKS,
        .dtheta_max   = SAFETY_DTHETA_MAX,
        .dalpha_max   = SAFETY_DALPHA_MAX,
        .exec_max_us  = SAFETY_EXEC_MAX_US,
    };
    safety_init(&s_safety, &scfg);
    app_fsm_init(&s_fsm, (uint16_t)APP_ARMING_TICKS);

    app_cmd_init();
    app_hmi_init();

    telemetry_send_text("RIP firmware " FW_VERSION_STR ", preset " RIP_PRESET_NAME ". Type 'help'.");
    bsp_tick_start(app_control_tick);
}

void app_background(void)
{
    cmd_poll();
    telemetry_poll();
    app_hmi_poll(bsp_millis());

    /* Kick the watchdog only while the control interrupt is alive. */
    const uint32_t t = s_tick;
    if (t != s_wdg_tick) {
        s_wdg_tick = t;
        bsp_watchdog_kick();
    }
}

void app_request_start(void)
{
    s_req_start = true;
}

void app_request_stop(void)
{
    s_req_stop = true;
}

bool app_request_zero(void)
{
    if (s_fsm.state != APP_ST_IDLE) {
        return false;
    }
    s_req_zero = true;
    return true;
}

bool app_request_openloop(float volts, uint16_t ms)
{
    if ((s_fsm.state != APP_ST_IDLE) || !(fabsf(volts) <= APP_OPENLOOP_VMAX) || (ms == 0u) ||
        (ms > APP_OPENLOOP_MAX_MS)) {
        return false;
    }
    /* all three together: the ISR must never see the start without the duration */
    const uint32_t key = bsp_irq_lock();
    s_ol_volts         = volts;
    s_ol_ms_req        = ms;
    s_req_start        = true;
    bsp_irq_unlock(key);
    return true;
}

void app_get_status(app_status_t *out)
{
    const uint32_t key = bsp_irq_lock();
    *out               = s_status;
    bsp_irq_unlock(key);
}
