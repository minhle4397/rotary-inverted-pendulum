/**
 * @file    rip_controller.c
 * @brief   Energy swing-up + LQR balance
 *
 * Keep this file in sync with sim/rip_sim/controller.py; the SIL test
 * (sim/04_sil_compare.py) fails if the two implementations diverge.
 */

#include "rip_controller.h"

#include <stddef.h>

#include "ctrl_math.h"

float rip_energy(const rip_ctrl_params_t *p, float alpha, float dalpha)
{
    return 0.5f * p->jp0 * dalpha * dalpha + p->mgl * (cosf(alpha) - 1.0f);
}

float rip_swingup_accel(const rip_ctrl_params_t *p, const rip_state_t *x, float energy, bool *braking)
{
    const float th  = x->theta;
    const float dth = x->dtheta;
    float acc = p->ke * (p->er - energy) * ctrl_sign1f(x->dalpha * cosf(x->alpha)) - p->ktheta * th - p->komega * dth;
    acc       = ctrl_clampf(acc, -p->amax, p->amax);

    bool brk = false;
    // arm moving away from centre and stopping distance reaches theta_lim
    if ((th * dth > 0.0f) && ((fabsf(th) + dth * dth / (2.0f * p->amax)) >= p->theta_lim)) {
        acc = -p->amax * ctrl_sign1f(th);
        brk = true;
    }
    if (braking != NULL) {
        *braking = brk;
    }
    return acc;
}

float rip_swingup_voltage(const rip_ctrl_params_t *p, const rip_state_t *x, float accel)
{
    if (!p->pfl) {
        return (p->jeq * accel + p->be * x->dtheta) / p->kv;
    }
    /* Collocated partial feedback linearisation:
     * the arm really follows 'accel' even with large pendulum reaction torque. */
    const float s   = sinf(x->alpha);
    const float c   = cosf(x->alpha);
    const float m11 = p->jeq + p->jp0 * s * s;
    const float m12 = -p->mll * c;
    const float h1  = 2.0f * p->jp0 * s * c * x->dtheta * x->dalpha + p->mll * s * x->dalpha * x->dalpha;
    const float h2  = -p->jp0 * s * c * x->dtheta * x->dtheta - p->mgl * s;
    const float tau = (m11 - m12 * m12 / p->jp0) * accel + h1 - m12 * h2 / p->jp0;
    return (tau + p->be * x->dtheta) / p->kv;
}

float rip_lqr_voltage(const rip_ctrl_params_t *p, const rip_state_t *x)
{
    return -(p->k[0] * x->theta + p->k[1] * x->alpha + p->k[2] * x->dtheta + p->k[3] * x->dalpha);
}

float rip_output_shape(const rip_ctrl_params_t *p, float v)
{
    float out = 0.0f;
    if (fabsf(v) > p->eps) {
        out = v + p->vdz * ctrl_sign1f(v);
    }
    return ctrl_clampf(out, -p->vmax, p->vmax);
}

// API
void rip_ctrl_init(rip_ctrl_t *c, const rip_ctrl_params_t *p)
{
    c->p = *p;
    ctrl_diff_init(&c->d_theta, p->fc_hz, p->ts);
    ctrl_diff_init(&c->d_alpha, p->fc_hz, p->ts);
    c->x.theta  = 0.0f;
    c->x.alpha  = 0.0f;
    c->x.dtheta = 0.0f;
    c->x.dalpha = 0.0f;
    c->mode     = RIP_MODE_SWINGUP;
}

void rip_ctrl_set_params(rip_ctrl_t *c, const rip_ctrl_params_t *p)
{
    c->p = *p;
    ctrl_diff_retune(&c->d_theta, p->fc_hz, p->ts);
    ctrl_diff_retune(&c->d_alpha, p->fc_hz, p->ts);
}

void rip_ctrl_update_state(rip_ctrl_t *c, float theta, float alpha_unwrapped)
{
    c->x.dtheta = ctrl_diff_update(&c->d_theta, theta);
    /* differentiate the UNWRAPPED angle: no jump at +-pi */
    c->x.dalpha = ctrl_diff_update(&c->d_alpha, alpha_unwrapped);
    c->x.theta  = theta;
    c->x.alpha  = ctrl_wrap_pi(alpha_unwrapped);
}

void rip_ctrl_reset_mode(rip_ctrl_t *c)
{
    c->mode = RIP_MODE_SWINGUP;
}

void rip_ctrl_reset_estimator(rip_ctrl_t *c)
{
    ctrl_diff_init(&c->d_theta, c->p.fc_hz, c->p.ts);
    ctrl_diff_init(&c->d_alpha, c->p.fc_hz, c->p.ts);
}

rip_ctrl_out_t rip_ctrl_compute(rip_ctrl_t *c)
{
    const rip_ctrl_params_t *p     = &c->p;
    const rip_state_t       *x     = &c->x;
    const float              a_abs = fabsf(x->alpha);

    /* Mode switching with hysteresis (3.3.2 c) */
    if ((c->mode == RIP_MODE_SWINGUP) && (a_abs < p->alpha_catch)) {
        c->mode = RIP_MODE_BALANCE;
    } else if ((c->mode == RIP_MODE_BALANCE) && (a_abs > p->alpha_release)) {
        c->mode = RIP_MODE_SWINGUP;
    } else {
        /* keep mode */
    }

    rip_ctrl_out_t out;
    out.energy    = rip_energy(p, x->alpha, x->dalpha);
    out.accel_ref = 0.0f;
    out.braking   = false;
    out.mode      = c->mode;

    float v;
    if (c->mode == RIP_MODE_BALANCE) {
        v = rip_lqr_voltage(p, x);
    } else {
        out.accel_ref = rip_swingup_accel(p, x, out.energy, &out.braking);
        v             = rip_swingup_voltage(p, x, out.accel_ref);
    }
    out.voltage = rip_output_shape(p, v);
    return out;
}

const rip_state_t *rip_ctrl_state(const rip_ctrl_t *c)
{
    return &c->x;
}

rip_mode_t rip_ctrl_mode(const rip_ctrl_t *c)
{
    return c->mode;
}