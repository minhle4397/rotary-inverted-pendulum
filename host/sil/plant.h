/**
 * @file    plant.h
 * @brief   Nonlinear rotary inverted pendulum model for SIL (double precision).
 *          Same equations as sim/rip_sim/model.py
 */
#ifndef PLANT_H
#define PLANT_H

#include <stdbool.h>

typedef struct {
    double Lr, lp, mp, Jp0, Jr, g, Rm, ke, u, kv, be, Br, Bp;
    bool   clamp_arm; /**< arm mechanically clamped (identification test, thesis 4.2.2) */
} plant_params_t;

typedef struct {
    double theta, alpha, dtheta, dalpha;
} plant_state_t;

void plant_default_params(plant_params_t *p);
/** Integrate dt with RK4. motor_on = false: terminals open, no motor torque. */
void plant_step(const plant_params_t *p, plant_state_t *x, double volts, bool motor_on, double tau_pend_ext, double dt);
double plant_current(const plant_params_t *p, const plant_state_t *x, double volts, bool motor_on);

#endif /* PLANT_H */
