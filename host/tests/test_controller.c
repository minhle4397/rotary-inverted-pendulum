/**
 * @file    test_controller.c
 * @brief   Energy swing-up + LQR balance controller (rip_controller).
 */
#include "ctrl_math.h"
#include "rip_controller.h"
#include "utest.h"

static rip_ctrl_params_t params(void)
{
    const rip_ctrl_params_t p = {
        .jp0           = 0.002f,
        .mgl           = 0.1f,
        .mll           = 0.005f,
        .jeq           = 0.004f,
        .kv            = 0.05f,
        .be            = 0.001f,
        .ts            = 0.001f,
        .fc_hz         = 50.0f,
        .er            = 0.0f,
        .ke            = 100.0f,
        .amax          = 50.0f,
        .ktheta        = 2.0f,
        .komega        = 1.0f,
        .theta_lim     = 1.5f,
        .pfl           = false,
        .k             = {-1.0f, 20.0f, -1.5f, 2.0f},
        .alpha_catch   = 0.35f, /* 20 deg */
        .alpha_release = 0.52f, /* 30 deg */
        .vmax          = 12.0f,
        .vdz           = 0.5f,
        .eps           = 0.1f,
    };
    return p;
}

static rip_state_t state(float th, float al, float dth, float dal)
{
    const rip_state_t x = {th, al, dth, dal};
    return x;
}

static void test_energy(void)
{
    const rip_ctrl_params_t p = params();
    UT_NEAR(rip_energy(&p, 0.0f, 0.0f), 0.0f, 1e-6);     /* upright at rest */
    UT_NEAR(rip_energy(&p, CTRL_PI, 0.0f), -0.2f, 1e-5); /* hanging = -2 mgl */
    UT_NEAR(rip_energy(&p, 0.0f, 10.0f), 0.1f, 1e-5);    /* 0.5*0.002*100 */
}

static void test_swingup_pumps_and_clamps(void)
{
    const rip_ctrl_params_t p   = params();
    bool                    brk = true;
    /* hanging, dalpha*cos(alpha) < 0 -> acc = ke*(0 - (-0.2))*(-1) = -20 */
    rip_state_t x = state(0.0f, CTRL_PI, 0.0f, 1.0f);
    UT_NEAR(rip_swingup_accel(&p, &x, -0.2f, &brk), -20.0f, 1e-4);
    UT_CHECK(!brk);
    /* larger energy deficit saturates at amax */
    x = state(0.0f, CTRL_PI, 0.0f, -1.0f);
    UT_NEAR(rip_swingup_accel(&p, &x, -2.0f, NULL), 50.0f, 1e-4);
    /* at the reference energy only the arm centring PD acts */
    x = state(0.5f, 1.0f, 0.2f, 1.0f);
    UT_NEAR(rip_swingup_accel(&p, &x, 0.0f, NULL), -2.0f * 0.5f - 0.2f, 1e-5);
}

static void test_swingup_braking(void)
{
    const rip_ctrl_params_t p   = params();
    bool                    brk = false;
    /* theta=1.4, dtheta=5: 1.4 + 25/100 = 1.65 >= 1.5 -> brake */
    rip_state_t x = state(1.4f, CTRL_PI, 5.0f, 0.0f);
    UT_NEAR(rip_swingup_accel(&p, &x, 0.0f, &brk), -50.0f, 1e-5);
    UT_CHECK(brk);
    /* moving back towards centre: no braking */
    x = state(1.4f, CTRL_PI, -5.0f, 0.0f);
    (void)rip_swingup_accel(&p, &x, 0.0f, &brk);
    UT_CHECK(!brk);
}

static void test_swingup_voltage(void)
{
    rip_ctrl_params_t p = params();
    const rip_state_t x = state(0.0f, 0.0f, 10.0f, 0.0f);
    /* (jeq*a + be*dth)/kv = (0.004*10 + 0.001*10)/0.05 = 1.0 */
    UT_NEAR(rip_swingup_voltage(&p, &x, 10.0f), 1.0f, 1e-5);
    /* PFL at alpha = 0, dalpha = 0: tau = (jeq - mll^2/jp0)*a */
    p.pfl           = true;
    const float tau = (0.004f - 0.005f * 0.005f / 0.002f) * 10.0f;
    UT_NEAR(rip_swingup_voltage(&p, &x, 10.0f), (tau + 0.01f) / 0.05f, 1e-4);
}

static void test_lqr(void)
{
    const rip_ctrl_params_t p = params();
    const rip_state_t       x = state(0.1f, 0.05f, -0.2f, 0.3f);
    /* -(-0.1 + 1.0 + 0.3 + 0.6) = -1.8 */
    UT_NEAR(rip_lqr_voltage(&p, &x), -1.8f, 1e-5);
}

static void test_output_shape(void)
{
    const rip_ctrl_params_t p = params();
    UT_NEAR(rip_output_shape(&p, 0.05f), 0.0f, 1e-6);   /* inside dead band */
    UT_NEAR(rip_output_shape(&p, 2.0f), 2.5f, 1e-6);    /* + vdz */
    UT_NEAR(rip_output_shape(&p, -2.0f), -2.5f, 1e-6);  /* - vdz */
    UT_NEAR(rip_output_shape(&p, 100.0f), 12.0f, 1e-6); /* saturation */
    UT_NEAR(rip_output_shape(&p, -100.0f), -12.0f, 1e-6);
}

static void test_state_update(void)
{
    const rip_ctrl_params_t p = params();
    rip_ctrl_t              c;
    rip_ctrl_init(&c, &p);
    rip_ctrl_update_state(&c, 0.0f, 3.0f);
    UT_NEAR(rip_ctrl_state(&c)->dalpha, 0.0f, 1e-6); /* first update primes */
    /* alpha unwrapped crosses +pi: wrapped angle jumps, velocity stays positive */
    for (int i = 1; i <= 300; i++) {
        rip_ctrl_update_state(&c, 0.0f, 3.0f + 0.001f * (float)i);
    }
    const rip_state_t *x = rip_ctrl_state(&c);
    UT_CHECK(x->alpha < 0.0f); /* 3.3 rad wraps to about -2.98 */
    UT_NEAR(x->dalpha, 1.0f, 0.01);
}

static void test_mode_hysteresis(void)
{
    const rip_ctrl_params_t p = params();
    rip_ctrl_t              c;
    rip_ctrl_init(&c, &p);
    UT_CHECK(rip_ctrl_mode(&c) == RIP_MODE_SWINGUP);

    c.x = state(0.0f, 0.4f, 0.0f, 0.0f); /* 23 deg: still swing-up */
    UT_CHECK(rip_ctrl_compute(&c).mode == RIP_MODE_SWINGUP);
    c.x                = state(0.0f, 0.3f, 0.0f, 0.0f); /* 17 deg: catch */
    rip_ctrl_out_t out = rip_ctrl_compute(&c);
    UT_CHECK(out.mode == RIP_MODE_BALANCE);
    UT_NEAR(out.accel_ref, 0.0f, 1e-6);
    c.x = state(0.0f, 0.4f, 0.0f, 0.0f); /* 23 deg: hysteresis keeps LQR */
    UT_CHECK(rip_ctrl_compute(&c).mode == RIP_MODE_BALANCE);
    c.x = state(0.0f, -0.6f, 0.0f, 0.0f); /* 34 deg: release */
    UT_CHECK(rip_ctrl_compute(&c).mode == RIP_MODE_SWINGUP);

    c.x = state(0.0f, 0.1f, 0.0f, 0.0f);
    (void)rip_ctrl_compute(&c);
    rip_ctrl_reset_mode(&c);
    UT_CHECK(rip_ctrl_mode(&c) == RIP_MODE_SWINGUP);
}

static void test_compute_balance_output(void)
{
    const rip_ctrl_params_t p = params();
    rip_ctrl_t              c;
    rip_ctrl_init(&c, &p);
    c.x                      = state(0.1f, 0.05f, -0.2f, 0.3f);
    const rip_ctrl_out_t out = rip_ctrl_compute(&c);
    UT_NEAR(out.voltage, -1.8f - 0.5f, 1e-5); /* LQR + dead-zone comp */
    UT_CHECK(!out.braking);
}

int main(void)
{
    UT_RUN(test_energy);
    UT_RUN(test_swingup_pumps_and_clamps);
    UT_RUN(test_swingup_braking);
    UT_RUN(test_swingup_voltage);
    UT_RUN(test_lqr);
    UT_RUN(test_output_shape);
    UT_RUN(test_state_update);
    UT_RUN(test_mode_hysteresis);
    UT_RUN(test_compute_balance_output);
    UT_REPORT();
}
