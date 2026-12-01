/**
 * @file    app_params.h
 * @brief   Controller parameter set: defaults + on-line tuning over UART.
 *
 * Defaults come from config/rip_params_autogen.h (generated from
 * sim/rip_sim/params.py). Changes are made in a staging copy by the
 * background loop and picked up atomically by the control ISR.
 * Angles are shown/entered in degrees, stored in radians.
 *
 * Layer   : APP
 */
#ifndef APP_PARAMS_H
#define APP_PARAMS_H

#include <stdbool.h>
#include <stddef.h>

#include "rip_controller.h"

void                     app_params_defaults(rip_ctrl_params_t *p);
void                     app_params_init(void);
/** Background: restore the generated defaults (picked up by the ISR). */
void                     app_params_reset(void);
const rip_ctrl_params_t *app_params_get(void);
/** Background: set by name (UI units). Returns false if unknown/out of range. */
bool                     app_params_set(const char *name, float value_ui);
size_t                   app_params_count(void);
const char              *app_params_name(size_t i);
float                    app_params_value_ui(size_t i);
/** ISR: copy the staging set into dst if it changed since the last call. */
bool                     app_params_fetch(rip_ctrl_params_t *dst);

#endif /* APP_PARAMS_H */
