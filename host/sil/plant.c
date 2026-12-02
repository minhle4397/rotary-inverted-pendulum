/**
 * @file    plant.c
 * @brief   Nonlinear plant (RK4) for the SIL test bench.
 */
#include "plant.h"

#include <math.h>

#include "sil_plant_autogen.h"

void plant_default_params(plant_params_t *p)
{
    p->Lr        = SIL_P_LR;
    p->lp        = SIL_P_LP;
    p->mp        = SIL_P_MP;
    p->Jp0       = SIL_P_JP0;
    p->Jr        = SIL_P_JR;
    p->g         = SIL_P_G;
    p->Rm        = SIL_P_RM;
    p->ke        = SIL_P_KE;
    p->u         = SIL_P_U;
    p->kv        = SIL_P_KV;
    p->be        = SIL_P_BE;
    p->Br        = SIL_P_BR;
    p->Bp        = SIL_P_BP;
    p->clamp_arm = false;
}

static void deriv(const plant_params_t *p, const double x[4], double tau, double tau_ext, double dx[4])
{
    const double s = sin(x[1]), c = cos(x[1]);
    const double mlL = p->mp * p->lp * p->Lr;
    const double mgl = p->mp * p->g * p->lp;
    const double m11 = p->Jr + p->mp * p->Lr * p->Lr + p->Jp0 * s * s;
    const double m12 = -mlL * c;
    const double m22 = p->Jp0;
    const double r1  = tau - p->Br * x[2] - 2.0 * p->Jp0 * s * c * x[2] * x[3] - mlL * s * x[3] * x[3];
    const double r2  = p->Jp0 * s * c * x[2] * x[2] + mgl * s - p->Bp * x[3] + tau_ext;
    if (p->clamp_arm) { /* arm fixed: physical pendulum only */
        dx[0] = 0.0;
        dx[1] = x[3];
        dx[2] = 0.0;
        dx[3] = (mgl * s - p->Bp * x[3] + tau_ext) / p->Jp0;
        return;
    }
    const double det = m11 * m22 - m12 * m12;
    dx[0]            = x[2];
    dx[1]            = x[3];
    dx[2]            = (r1 * m22 - m12 * r2) / det;
    dx[3]            = (m11 * r2 - m12 * r1) / det;
}

void plant_step(const plant_params_t *p, plant_state_t *st, double volts, bool motor_on, double tau_ext, double dt)
{
    double x[4] = {st->theta, st->alpha, st->dtheta, st->dalpha};
    double k[4][4], t[4];
    for (int stage = 0; stage < 4; stage++) {
        const double h = (stage == 0) ? 0.0 : (stage == 3 ? dt : 0.5 * dt);
        for (int i = 0; i < 4; i++) {
            t[i] = (stage == 0) ? x[i] : x[i] + h * k[stage - 1][i];
        }
        const double tau = motor_on ? (p->kv * volts - p->be * t[2]) : 0.0;
        deriv(p, t, tau, tau_ext, k[stage]);
    }
    for (int i = 0; i < 4; i++) {
        x[i] += dt / 6.0 * (k[0][i] + 2.0 * k[1][i] + 2.0 * k[2][i] + k[3][i]);
    }
    st->theta  = x[0];
    st->alpha  = x[1];
    st->dtheta = x[2];
    st->dalpha = x[3];
}

double plant_current(const plant_params_t *p, const plant_state_t *x, double volts, bool motor_on)
{
    return motor_on ? (volts - p->ke * p->u * x->dtheta) / p->Rm : 0.0;
}
