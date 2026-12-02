/**
 * @file    rip_controller.h
 * @brief   Rotary inverted pendulum controller: energy swing-up + LQR balance.
 *
 * Implements:
 *   (3.53) velocity estimation        -> ctrl_filter
 *   (3.54) pendulum energy            -> rip_energy()
 *   (3.56) energy swing-up law        -> rip_swingup_accel()
 *   (3.57) look-ahead arm braking     -> rip_swingup_accel()
 *   (3.58) acceleration -> voltage    -> rip_swingup_voltage()   (+ optional PFL)
 *   (3.61) LQR state feedback         -> rip_lqr_voltage()
 *   (3.62) dead-zone compensation     -> rip_output_shape()
 *   mode switching 20 deg / 30 deg    -> rip_ctrl_compute()
 * Usage (every Ts):
 *   rip_ctrl_update_state(&c, theta, alpha_unwrapped);   // always
 *   if (running) { out = rip_ctrl_compute(&c); }         // only when motor is on
 */

#ifndef RIP_CONTROLLER_H
#define RIP_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>

#include "ctrl_filter.h"

typedef enum { RIP_MODE_SWINGUP = 0, RIP_MODE_BALANCE = 1 } rip_mode_t;

// All tunable parameters (defaults generated from sim/rip_sim/params.py)
typedef struct {
    // model
    float jp0; // Jp0 [kg m^2]
    float mgl; // mp*g*l [Nm]
    float mll; // mp*lp*Lr [kg m^2]
    float jeq; // Jr + mp*Lr^2 [kg m^2]
    float kv;  // torque per volt [Nm/V]
    float be;  // back EMF damping [Nms/rad]
    // estimator
    float ts;    // control loop period [s]
    float fc_hz; // velocity filter cut-off [Hz]
    // swing-up
    float er;        // reference energy [J]
    float ke;        // energy gain [rad/s^2/J]
    float amax;      // acceleration limit [rad/s^2]
    float ktheta;    // arm centring P gain [1/s^2]
    float komega;    // arm centring D gain [1/s]
    float theta_lim; // braking look-ahead limit [rad]
    bool  pfl;
    // balance
    float k[4]; // LQR gain, V = -K x
    // mode switching
    float alpha_catch;   // swing-up -> LQR when |alpha| <  [rad]
    float alpha_release; // LQR -> swing-up when |alpha| >  [rad]
    // output
    float vmax; // saturation voltage [V]
    float vdz;  // dead-zone compensation [V]
    float eps;  // dead-zone threshold [V]
} rip_ctrl_params_t;

// Estimated state x = [theta alpha dtheta dalpha], alpha wrapped to [-pi, pi)
typedef struct {
    float theta;
    float alpha;
    float dtheta;
    float dalpha;
} rip_state_t;

typedef struct {
    float      voltage;   // motor voltage command [V] (after shaping)
    float      accel_ref; // swing-up acceleration reference [rad/s^2]
    float      energy;    // pendulum energy [J]
    rip_mode_t mode;
    bool       braking; // braking active
} rip_ctrl_out_t;

typedef struct {
    rip_ctrl_params_t p;
    ctrl_diff_t       d_theta;
    ctrl_diff_t       d_alpha;
    rip_state_t       x;
    rip_mode_t        mode;
} rip_ctrl_t;

// API
void rip_ctrl_init(rip_ctrl_t *c, const rip_ctrl_params_t *p);
// Update parameters on-line (filter state is kept)
void rip_ctrl_set_params(rip_ctrl_t *c, const rip_ctrl_params_t *p);
// Feed new angle measurements (call every Ts). alpha must be unwrapped
void rip_ctrl_update_state(rip_ctrl_t *c, float theta, float alpha_unwrapped);
// Return to swing-up mode (call when the motor is (re)started)
void rip_ctrl_reset_mode(rip_ctrl_t *c);
// Restart the velocity filters (call after an angle jump, e.g. encoder re-zero);
// the next rip_ctrl_update_state() primes them and reports zero rates.
void rip_ctrl_reset_estimator(rip_ctrl_t *c);
// Compute one control step from the current state estimate
rip_ctrl_out_t     rip_ctrl_compute(rip_ctrl_t *c);
const rip_state_t *rip_ctrl_state(const rip_ctrl_t *c);
rip_mode_t         rip_ctrl_mode(const rip_ctrl_t *c);

// Building blocks (unit-tested)
float rip_energy(const rip_ctrl_params_t *p, float alpha, float dalpha);
float rip_swingup_accel(const rip_ctrl_params_t *p, const rip_state_t *x, float energy, bool *braking);
float rip_swingup_voltage(const rip_ctrl_params_t *p, const rip_state_t *x, float accel);
float rip_lqr_voltage(const rip_ctrl_params_t *p, const rip_state_t *x);
float rip_output_shape(const rip_ctrl_params_t *p, float v);

#endif