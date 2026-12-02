/**
 * @file    test_fsm.c
 * @brief   System state machine IDLE / ARMING / RUN / FAULT.
 */
#include "app_fsm.h"
#include "utest.h"

#define ARM_TICKS (10u)

static app_fsm_in_t none(void)
{
    const app_fsm_in_t in = {.start_req = false, .stop_req = false, .fault = false, .start_allowed = true};
    return in;
}

static app_fsm_in_t start(void)
{
    app_fsm_in_t in = none();
    in.start_req    = true;
    return in;
}

static app_fsm_in_t stop(void)
{
    app_fsm_in_t in = none();
    in.stop_req     = true;
    return in;
}

static app_fsm_in_t fault(void)
{
    app_fsm_in_t in = none();
    in.fault        = true;
    return in;
}

/* Drive the FSM from IDLE to RUN; returns the number of ticks spent in ARMING. */
static unsigned go_to_run(app_fsm_t *f)
{
    const app_fsm_in_t s = start();
    const app_fsm_in_t n = none();
    (void)app_fsm_step(f, &s);
    unsigned ticks = 0u;
    while (f->state == APP_ST_ARMING && ticks < 1000u) {
        (void)app_fsm_step(f, &n);
        ticks++;
    }
    return ticks;
}

static void test_init_idle(void)
{
    app_fsm_t f;
    app_fsm_init(&f, ARM_TICKS);
    const app_fsm_in_t  n = none();
    const app_fsm_out_t o = app_fsm_step(&f, &n);
    UT_CHECK(f.state == APP_ST_IDLE);
    UT_CHECK(!o.bridge_enable);
    UT_CHECK(!o.control_active);
    UT_CHECK(!o.motor_settled);
}

static void test_idle_arming_run(void)
{
    app_fsm_t f;
    app_fsm_init(&f, ARM_TICKS);
    const app_fsm_in_t s = start();
    const app_fsm_in_t n = none();

    app_fsm_out_t o = app_fsm_step(&f, &s);
    UT_CHECK(f.state == APP_ST_ARMING);
    UT_CHECK(o.bridge_enable);
    UT_CHECK(!o.control_active);
    UT_CHECK(!o.motor_settled);

    unsigned resets  = 0u;
    unsigned settled = 0u;
    unsigned ticks   = 0u;
    while (f.state == APP_ST_ARMING && ticks < 1000u) {
        o = app_fsm_step(&f, &n);
        ticks++;
        resets += o.reset_controller ? 1u : 0u;
        settled += (o.motor_settled && f.state == APP_ST_ARMING) ? 1u : 0u;
        UT_CHECK(o.bridge_enable);
    }
    UT_CHECK(f.state == APP_ST_RUN);
    UT_CHECK(ticks == ARM_TICKS + 1u);
    UT_CHECK(resets == 1u);
    UT_CHECK(settled == 1u); /* E-stop check window: last ARMING tick */
    UT_CHECK(o.control_active);
    UT_CHECK(o.motor_settled);

    /* stays in RUN, reset_controller not repeated */
    o = app_fsm_step(&f, &n);
    UT_CHECK(f.state == APP_ST_RUN);
    UT_CHECK(!o.reset_controller);
}

static void test_arming_zero_ticks(void)
{
    app_fsm_t f;
    app_fsm_init(&f, 0u);
    UT_CHECK(go_to_run(&f) == 1u);
    UT_CHECK(f.state == APP_ST_RUN);
}

static void test_start_not_allowed(void)
{
    app_fsm_t f;
    app_fsm_init(&f, ARM_TICKS);
    app_fsm_in_t s        = start();
    s.start_allowed       = false;
    const app_fsm_out_t o = app_fsm_step(&f, &s);
    UT_CHECK(f.state == APP_ST_IDLE);
    UT_CHECK(!o.bridge_enable);
}

static void test_stop_from_arming_and_run(void)
{
    app_fsm_t f;
    app_fsm_init(&f, ARM_TICKS);
    const app_fsm_in_t s = start();
    const app_fsm_in_t p = stop();

    (void)app_fsm_step(&f, &s);
    app_fsm_out_t o = app_fsm_step(&f, &p);
    UT_CHECK(f.state == APP_ST_IDLE);
    UT_CHECK(!o.bridge_enable);

    (void)go_to_run(&f);
    o = app_fsm_step(&f, &p);
    UT_CHECK(f.state == APP_ST_IDLE);
    UT_CHECK(!o.bridge_enable);
    UT_CHECK(!o.control_active);
    UT_CHECK(!o.clear_faults);
}

static void test_fault_from_every_state(void)
{
    const app_fsm_in_t fl = fault();
    const app_fsm_in_t s  = start();
    app_fsm_t          f;
    app_fsm_out_t      o;

    app_fsm_init(&f, ARM_TICKS); /* IDLE */
    o = app_fsm_step(&f, &fl);
    UT_CHECK(f.state == APP_ST_FAULT);
    UT_CHECK(!o.bridge_enable);

    app_fsm_init(&f, ARM_TICKS); /* ARMING */
    (void)app_fsm_step(&f, &s);
    o = app_fsm_step(&f, &fl);
    UT_CHECK(f.state == APP_ST_FAULT);
    UT_CHECK(!o.bridge_enable); /* bridge off in the same tick */

    app_fsm_init(&f, ARM_TICKS); /* RUN */
    (void)go_to_run(&f);
    o = app_fsm_step(&f, &fl);
    UT_CHECK(f.state == APP_ST_FAULT);
    UT_CHECK(!o.bridge_enable);
    UT_CHECK(!o.control_active);
}

static void test_fault_beats_stop(void)
{
    app_fsm_t f;
    app_fsm_init(&f, ARM_TICKS);
    (void)go_to_run(&f);
    app_fsm_in_t in = fault();
    in.stop_req     = true;
    (void)app_fsm_step(&f, &in);
    UT_CHECK(f.state == APP_ST_FAULT);
}

static void test_fault_latched_until_stop(void)
{
    app_fsm_t f;
    app_fsm_init(&f, ARM_TICKS);
    const app_fsm_in_t fl = fault();
    const app_fsm_in_t n  = none();
    const app_fsm_in_t s  = start();
    const app_fsm_in_t p  = stop();
    (void)app_fsm_step(&f, &fl);

    /* fault input gone, START pressed: still FAULT, bridge off */
    app_fsm_out_t o = app_fsm_step(&f, &n);
    UT_CHECK(f.state == APP_ST_FAULT);
    o = app_fsm_step(&f, &s);
    UT_CHECK(f.state == APP_ST_FAULT);
    UT_CHECK(!o.bridge_enable);
    UT_CHECK(!o.clear_faults);

    /* STOP acknowledges: back to IDLE, clear_faults for one tick */
    o = app_fsm_step(&f, &p);
    UT_CHECK(f.state == APP_ST_IDLE);
    UT_CHECK(o.clear_faults);
    UT_CHECK(!o.bridge_enable);
    o = app_fsm_step(&f, &n);
    UT_CHECK(!o.clear_faults);
}

static void test_invalid_state_goes_fault(void)
{
    app_fsm_t f;
    app_fsm_init(&f, ARM_TICKS);
    f.state               = (app_state_t)99;
    const app_fsm_in_t  n = none();
    const app_fsm_out_t o = app_fsm_step(&f, &n);
    UT_CHECK(f.state == APP_ST_FAULT);
    UT_CHECK(!o.bridge_enable);
}

static void test_state_names(void)
{
    UT_CHECK(app_state_name(APP_ST_IDLE)[0] == 'I');
    UT_CHECK(app_state_name(APP_ST_ARMING)[0] == 'A');
    UT_CHECK(app_state_name(APP_ST_RUN)[0] == 'R');
    UT_CHECK(app_state_name(APP_ST_FAULT)[0] == 'F');
    UT_CHECK(app_state_name((app_state_t)99)[0] == '?');
}

int main(void)
{
    UT_RUN(test_init_idle);
    UT_RUN(test_idle_arming_run);
    UT_RUN(test_arming_zero_ticks);
    UT_RUN(test_start_not_allowed);
    UT_RUN(test_stop_from_arming_and_run);
    UT_RUN(test_fault_from_every_state);
    UT_RUN(test_fault_beats_stop);
    UT_RUN(test_fault_latched_until_stop);
    UT_RUN(test_invalid_state_goes_fault);
    UT_RUN(test_state_names);
    UT_REPORT();
}
