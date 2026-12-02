/**
 * @file    test_app.c
 * @brief   Application wiring (app.c) on the fake BSP: open-loop requests, START/STOP,
 *          E-stop check at the end of ARMING, encoder re-zero.
 *
 * The control tick is the callback registered with bsp_tick_start (g_fake.tick_cb).
 */
#include <math.h>

#include "app.h"
#include "board_config.h"
#include "bsp_fake.h"
#include "rip_params_autogen.h"
#include "safety.h"
#include "utest.h"

#define PI_F (3.14159265f)

/* Raw TIM4 counter for an arm angle in degrees (encoder direction applied like the hardware). */
static uint16_t arm_raw(float deg)
{
    const float counts = deg / 360.0f * (float)RIP_ENC_CPR * (float)BOARD_ENC_ARM_DIR;
    return (uint16_t)(int16_t)lroundf(counts);
}

static app_status_t status(void)
{
    app_status_t st;
    app_get_status(&st);
    return st;
}

static void ticks(unsigned n)
{
    for (unsigned i = 0u; i < n; i++) {
        g_fake.tick_cb();
        app_background();
    }
}

/* Run until the given state is reached; returns false after max ticks. */
static bool run_until(app_state_t s, unsigned max)
{
    for (unsigned i = 0u; i < max; i++) {
        ticks(1u);
        if (status().state == s) {
            return true;
        }
    }
    return false;
}

static void boot(void)
{
    fake_reset();
    app_init();
    UT_CHECK(g_fake.tick_cb != NULL);
    ticks(5u); /* encoders primed, everything settled */
}

static void test_boot_idle(void)
{
    boot();
    const app_status_t st = status();
    UT_CHECK(st.state == APP_ST_IDLE);
    UT_CHECK(!g_fake.bridge_en);
    UT_NEAR(st.theta, 0.0f, 1e-6);
    UT_NEAR(fabsf(st.alpha), PI_F, 1e-3); /* hanging at power-up */
}

static void test_normal_start_runs_controller(void)
{
    boot();
    app_request_start();
    UT_CHECK(run_until(APP_ST_RUN, 50u));
    UT_CHECK(g_fake.bridge_en);
    UT_CHECK(!status().openloop);
    app_request_stop();
    ticks(1u);
    UT_CHECK(status().state == APP_ST_IDLE);
    UT_CHECK(!g_fake.bridge_en);
}

static void test_openloop_runs_for_ms(void)
{
    boot();
    UT_CHECK(app_request_openloop(3.0f, 40u));
    UT_CHECK(run_until(APP_ST_RUN, 50u));

    unsigned ol_ticks = 0u;
    for (unsigned i = 0u; i < 200u && status().state == APP_ST_RUN; i++) {
        const app_status_t st = status();
        UT_CHECK(st.openloop);
        UT_NEAR(st.voltage, 3.0f, 0.01);
        ol_ticks++;
        ticks(1u);
    }
    UT_CHECK(ol_ticks == 40u);
    UT_CHECK(status().state == APP_ST_IDLE);
    UT_CHECK(!g_fake.bridge_en);
}

/* Regression: a refused open-loop request must not turn the next START into an open-loop run. */
static void test_refused_openloop_does_not_leak(void)
{
    boot();
    g_fake.enc_arm_raw = arm_raw(20.0f); /* outside the 10 deg start window */
    ticks(50u);
    UT_CHECK(app_request_openloop(3.0f, 500u)); /* accepted in IDLE ...           */
    ticks(5u);
    UT_CHECK(status().state == APP_ST_IDLE); /* ... but START refused by the FSM */

    g_fake.enc_arm_raw = arm_raw(0.0f);
    ticks(50u);
    app_request_start();
    UT_CHECK(run_until(APP_ST_RUN, 50u));
    UT_CHECK(!status().openloop);
    ticks(10u);
    UT_CHECK(!status().openloop);
}

/* Regression: STOP during ARMING drops the open-loop request as well. */
static void test_stopped_openloop_does_not_leak(void)
{
    boot();
    UT_CHECK(app_request_openloop(3.0f, 500u));
    ticks(3u);
    UT_CHECK(status().state == APP_ST_ARMING);
    app_request_stop();
    ticks(1u);
    UT_CHECK(status().state == APP_ST_IDLE);

    app_request_start();
    UT_CHECK(run_until(APP_ST_RUN, 50u));
    UT_CHECK(!status().openloop);
}

static void test_openloop_rejected(void)
{
    boot();
    const float nanv = nanf("");
    UT_CHECK(!app_request_openloop(6.5f, 100u));
    UT_CHECK(!app_request_openloop(-6.5f, 100u));
    UT_CHECK(!app_request_openloop(nanv, 100u));
    UT_CHECK(!app_request_openloop(3.0f, 0u));
    UT_CHECK(!app_request_openloop(3.0f, (uint16_t)(APP_OPENLOOP_MAX_MS + 1u)));
    ticks(20u);
    UT_CHECK(status().state == APP_ST_IDLE);

    app_request_start(); /* not in IDLE any more */
    UT_CHECK(run_until(APP_ST_RUN, 50u));
    UT_CHECK(!app_request_openloop(3.0f, 100u));
}

static void test_estop_open_faults_at_end_of_arming(void)
{
    boot();
    g_fake.estop_open = true;
    app_request_start();
    UT_CHECK(run_until(APP_ST_FAULT, 50u));
    UT_CHECK((status().faults & SAFETY_FAULT_ESTOP) != 0u);
    UT_CHECK(!g_fake.bridge_en);

    g_fake.estop_open = false; /* STOP acknowledges and clears */
    app_request_stop();
    ticks(2u);
    UT_CHECK(status().state == APP_ST_IDLE);
    UT_CHECK(status().faults == 0u);
}

static void test_zero_without_velocity_spike(void)
{
    boot();
    g_fake.enc_arm_raw = arm_raw(5.0f);
    ticks(100u); /* velocity estimate settled back to 0 */
    UT_NEAR(status().theta, 5.0f * PI_F / 180.0f, 1e-3);

    UT_CHECK(app_request_zero());
    float max_rate = 0.0f;
    for (unsigned i = 0u; i < 20u; i++) {
        ticks(1u);
        const app_status_t st = status();
        max_rate              = fmaxf(max_rate, fmaxf(fabsf(st.dtheta), fabsf(st.dalpha)));
    }
    UT_NEAR(status().theta, 0.0f, 1e-6);
    UT_NEAR(fabsf(status().alpha), PI_F, 1e-3);
    UT_CHECK(max_rate < 1e-3f);
}

static void test_zero_refused_outside_idle(void)
{
    boot();
    app_request_start();
    UT_CHECK(run_until(APP_ST_RUN, 50u));
    UT_CHECK(!app_request_zero());
}

int main(void)
{
    UT_RUN(test_boot_idle);
    UT_RUN(test_normal_start_runs_controller);
    UT_RUN(test_openloop_runs_for_ms);
    UT_RUN(test_refused_openloop_does_not_leak);
    UT_RUN(test_stopped_openloop_does_not_leak);
    UT_RUN(test_openloop_rejected);
    UT_RUN(test_estop_open_faults_at_end_of_arming);
    UT_RUN(test_zero_without_velocity_spike);
    UT_RUN(test_zero_refused_outside_idle);
    UT_REPORT();
}
