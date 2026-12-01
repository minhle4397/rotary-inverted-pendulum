/**
 * @file    app_params.c
 * @brief   Parameter table, defaults and thread-safe hand-over to the control ISR.
 */
#include "app_params.h"

#include <string.h>

#include "ctrl_math.h"
#include "rip_params_autogen.h"

typedef enum {
    PT_F32 = 0,
    PT_BOOL
} ptype_t;

typedef struct {
    const char *name;
    ptype_t     type;
    size_t      offset;
    float       ui_scale; /**< ui = stored * ui_scale */
    float       min_ui;
    float       max_ui;
} pdesc_t;

#define RAD2DEG (180.0f / CTRL_PI)
#define F(field) offsetof(rip_ctrl_params_t, field)

static const pdesc_t k_table[] = {
    /* model */
    {"jp0", PT_F32, F(jp0), 1.0f, 1e-4f, 1e-1f},
    {"mgl", PT_F32, F(mgl), 1.0f, 1e-3f, 10.0f},
    {"mll", PT_F32, F(mll), 1.0f, 1e-4f, 1e-1f},
    {"jeq", PT_F32, F(jeq), 1.0f, 1e-4f, 1.0f},
    {"kv", PT_F32, F(kv), 1.0f, 1e-3f, 10.0f},
    {"be", PT_F32, F(be), 1.0f, 0.0f, 10.0f},
    /* estimator */
    {"fc", PT_F32, F(fc_hz), 1.0f, 1.0f, 400.0f},
    /* swing-up */
    {"er", PT_F32, F(er), 1.0f, -0.1f, 0.1f},
    {"ke", PT_F32, F(ke), 1.0f, 0.0f, 1e5f},
    {"amax", PT_F32, F(amax), 1.0f, 0.5f, 60.0f},
    {"ktheta", PT_F32, F(ktheta), 1.0f, 0.0f, 500.0f},
    {"komega", PT_F32, F(komega), 1.0f, 0.0f, 100.0f},
    {"theta_lim_deg", PT_F32, F(theta_lim), RAD2DEG, 5.0f, 40.0f},
    {"pfl", PT_BOOL, F(pfl), 1.0f, 0.0f, 1.0f},
    /* LQR */
    {"k0", PT_F32, F(k[0]), 1.0f, -1e3f, 1e3f},
    {"k1", PT_F32, F(k[1]), 1.0f, -1e3f, 1e3f},
    {"k2", PT_F32, F(k[2]), 1.0f, -1e3f, 1e3f},
    {"k3", PT_F32, F(k[3]), 1.0f, -1e3f, 1e3f},
    /* switching */
    {"catch_deg", PT_F32, F(alpha_catch), RAD2DEG, 2.0f, 40.0f},
    {"release_deg", PT_F32, F(alpha_release), RAD2DEG, 5.0f, 60.0f},
    /* output */
    {"vmax", PT_F32, F(vmax), 1.0f, 0.0f, 12.0f},
    {"vdz", PT_F32, F(vdz), 1.0f, 0.0f, 3.0f},
    {"eps", PT_F32, F(eps), 1.0f, 0.0f, 1.0f},
};

#define N_PARAMS (sizeof(k_table) / sizeof(k_table[0]))

static rip_ctrl_params_t s_staging;
static volatile bool     s_dirty;

void app_params_defaults(rip_ctrl_params_t *p)
{
    p->jp0           = RIP_P_JP0;
    p->mgl           = RIP_P_MGL;
    p->mll           = RIP_P_MLL;
    p->jeq           = RIP_P_JEQ;
    p->kv            = RIP_P_KV;
    p->be            = RIP_P_BE;
    p->ts            = RIP_C_TS;
    p->fc_hz         = RIP_C_FC_HZ;
    p->er            = RIP_C_ER;
    p->ke            = RIP_C_KE;
    p->amax          = RIP_C_AMAX;
    p->ktheta        = RIP_C_KTHETA;
    p->komega        = RIP_C_KOMEGA;
    p->theta_lim     = RIP_C_THETA_LIM;
    p->pfl           = (RIP_C_PFL != 0);
    p->k[0]          = RIP_C_K0;
    p->k[1]          = RIP_C_K1;
    p->k[2]          = RIP_C_K2;
    p->k[3]          = RIP_C_K3;
    p->alpha_catch   = RIP_C_ALPHA_CATCH;
    p->alpha_release = RIP_C_ALPHA_REL;
    p->vmax          = RIP_C_VMAX;
    p->vdz           = RIP_C_VDZ;
    p->eps           = RIP_C_EPS;
}

void app_params_init(void)
{
    app_params_defaults(&s_staging);
    s_dirty = false;
}

void app_params_reset(void)
{
    rip_ctrl_params_t d;
    app_params_defaults(&d);
    s_dirty   = false; /* ISR must not copy a half-written set */
    s_staging = d;
    s_dirty   = true;
}

const rip_ctrl_params_t *app_params_get(void)
{
    return &s_staging;
}

static void *field_ptr(size_t i)
{
    return (uint8_t *)&s_staging + k_table[i].offset;
}

bool app_params_set(const char *name, float value_ui)
{
    for (size_t i = 0u; i < N_PARAMS; i++) {
        const pdesc_t *d = &k_table[i];
        if (strcmp(name, d->name) != 0) {
            continue;
        }
        if ((value_ui < d->min_ui) || (value_ui > d->max_ui)) {
            return false;
        }
        if (d->type == PT_BOOL) {
            *(bool *)field_ptr(i) = (value_ui >= 0.5f);
        } else {
            *(float *)field_ptr(i) = value_ui / d->ui_scale;
        }
        if (s_staging.alpha_release <= s_staging.alpha_catch) { /* keep hysteresis valid */
            s_staging.alpha_release = s_staging.alpha_catch + CTRL_DEG2RAD(5.0f);
        }
        s_dirty = true; /* publish after the write */
        return true;
    }
    return false;
}

size_t app_params_count(void)
{
    return N_PARAMS;
}

const char *app_params_name(size_t i)
{
    return (i < N_PARAMS) ? k_table[i].name : "";
}

float app_params_value_ui(size_t i)
{
    if (i >= N_PARAMS) {
        return 0.0f;
    }
    if (k_table[i].type == PT_BOOL) {
        return *(const bool *)field_ptr(i) ? 1.0f : 0.0f;
    }
    return *(const float *)field_ptr(i) * k_table[i].ui_scale;
}

bool app_params_fetch(rip_ctrl_params_t *dst)
{
    if (!s_dirty) {
        return false;
    }
    /* Runs in the ISR: the background loop cannot interrupt this copy. */
    *dst    = s_staging;
    s_dirty = false;
    return true;
}
