/**
 * @file    app_cmd.c
 * @brief   UART commands.
 *
 *   start | stop | zero | status | version
 *   get [name]            list all parameters or one
 *   set <name> <value>    change a parameter (UI units, angles in degrees)
 *   defaults              restore generated defaults
 *   tlm <n>               telemetry every n ticks (0 = off)
 *   openloop <V> <ms>     constant voltage test (bring-up, identification)
 */
#include "app_cmd.h"

#include <string.h>

#include "app.h"
#include "app_params.h"
#include "board_config.h"
#include "cmd.h"
#include "ctrl_math.h"
#include "rip_params_autogen.h"
#include "safety.h"
#include "telemetry.h"

static void c_start(int argc, char *argv[], sbuf_t *r)
{
    (void)argc;
    (void)argv;
    app_request_start();
    sb_str(r, "OK start requested");
}

static void c_stop(int argc, char *argv[], sbuf_t *r)
{
    (void)argc;
    (void)argv;
    app_request_stop();
    sb_str(r, "OK stop");
}

static void c_zero(int argc, char *argv[], sbuf_t *r)
{
    (void)argc;
    (void)argv;
    sb_str(r, app_request_zero() ? "OK zero: arm=0, pendulum=180 deg" : "ERR zero only in IDLE");
}

static void c_version(int argc, char *argv[], sbuf_t *r)
{
    (void)argc;
    (void)argv;
    sb_str(r, "RIP firmware " FW_VERSION_STR " preset " RIP_PRESET_NAME " built " __DATE__);
}

static void c_status(int argc, char *argv[], sbuf_t *r)
{
    (void)argc;
    (void)argv;
    app_status_t st;
    app_get_status(&st);
    sb_str(r, "state=");
    sb_str(r, app_state_name(st.state));
    sb_str(r, " mode=");
    sb_str(r, st.openloop ? "OPENLOOP" : ((st.mode == RIP_MODE_BALANCE) ? "BAL" : "SWING"));
    sb_str(r, " theta=");
    sb_f32(r, CTRL_RAD2DEG(st.theta), 2u, 0u);
    sb_str(r, " alpha=");
    sb_f32(r, CTRL_RAD2DEG(st.alpha), 2u, 0u);
    sb_str(r, " V=");
    sb_f32(r, st.voltage, 2u, 0u);
    sb_str(r, " I=");
    sb_f32(r, st.current, 2u, 0u);
    sb_str(r, " faults=0x");
    sb_hex(r, st.faults, 2u);
    sb_str(r, "(");
    sb_str(r, safety_fault_name(st.faults));
    sb_str(r, ") exec=");
    sb_i32(r, st.exec_us, 0u);
    sb_str(r, "us max=");
    sb_i32(r, st.exec_us_max, 0u);
    sb_str(r, "us drop=");
    sb_i32(r, (int32_t)telemetry_dropped(), 0u);
}

static void print_param(sbuf_t *r, size_t i)
{
    sb_str(r, app_params_name(i));
    sb_char(r, '=');
    sb_f32(r, app_params_value_ui(i), 5u, 0u);
}

/* signature fixed by cmd_fn_t */
// cppcheck-suppress constParameter
static void c_get(int argc, char *argv[], sbuf_t *r)
{
    for (size_t i = 0u; i < app_params_count(); i++) {
        if ((argc < 2) || (strcmp(argv[1], app_params_name(i)) == 0)) {
            print_param(r, i);
            sb_char(r, (argc < 2) ? '\n' : ' ');
        }
    }
    if (r->len == 0u) {
        sb_str(r, "ERR unknown parameter");
    }
}

static void c_set(int argc, char *argv[], sbuf_t *r)
{
    float v;
    if ((argc != 3) || !str_to_f32(argv[2], &v)) {
        sb_str(r, "ERR usage: set <name> <value>");
        return;
    }
    if (!app_params_set(argv[1], v)) {
        sb_str(r, "ERR unknown parameter or out of range");
        return;
    }
    sb_str(r, "OK ");
    for (size_t i = 0u; i < app_params_count(); i++) {
        if (strcmp(argv[1], app_params_name(i)) == 0) {
            print_param(r, i);
        }
    }
}

static void c_defaults(int argc, char *argv[], sbuf_t *r)
{
    (void)argc;
    (void)argv;
    app_params_reset();
    sb_str(r, "OK defaults restored");
}

static void c_tlm(int argc, char *argv[], sbuf_t *r)
{
    float v;
    if ((argc != 2) || !str_to_f32(argv[1], &v) || (v < 0.0f) || (v > 1000.0f)) {
        sb_str(r, "ERR usage: tlm <decimation 0..1000>");
        return;
    }
    telemetry_set_decimation((uint16_t)v);
    sb_str(r, "OK tlm ");
    sb_i32(r, (int32_t)v, 0u);
}

static void c_openloop(int argc, char *argv[], sbuf_t *r)
{
    float v;
    float ms;
    if ((argc != 3) || !str_to_f32(argv[1], &v) || !str_to_f32(argv[2], &ms) || (ms < 1.0f) ||
        (ms > (float)APP_OPENLOOP_MAX_MS)) {
        sb_str(r, "ERR usage: openloop <volts -6..6> <ms 1..3000>");
        return;
    }
    if (!app_request_openloop(v, (uint16_t)ms)) {
        sb_str(r, "ERR openloop: only in IDLE, |V| <= 6");
        return;
    }
    sb_str(r, "OK openloop ");
    sb_f32(r, v, 2u, 0u);
    sb_str(r, " V for ");
    sb_i32(r, (int32_t)ms, 0u);
    sb_str(r, " ms");
}

static const cmd_entry_t k_cmds[] = {
    {"start", "start swing-up/balance", c_start},
    {"stop", "stop motor / acknowledge fault", c_stop},
    {"zero", "re-calibrate encoders (IDLE only)", c_zero},
    {"status", "state, angles, voltage, faults, timing", c_status},
    {"get", "get [name] - list parameters", c_get},
    {"set", "set <name> <value> - change a parameter", c_set},
    {"defaults", "restore default parameters", c_defaults},
    {"tlm", "tlm <n> - telemetry every n ms (0=off)", c_tlm},
    {"openloop", "openloop <V> <ms> - constant voltage test", c_openloop},
    {"version", "firmware version", c_version},
};

void app_cmd_init(void)
{
    cmd_init(k_cmds, sizeof(k_cmds) / sizeof(k_cmds[0]));
}
