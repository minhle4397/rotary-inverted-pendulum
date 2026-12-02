/**
 * @file    test_params_cmd.c
 * @brief   Application UART commands (app_cmd + app_params) and LCD status pages (app_hmi_format).
 *
 * app.c is not linked: the app_* request/status functions are stubbed here and
 * record what the commands asked for.
 */
#include <string.h>

#include "app.h"
#include "app_cmd.h"
#include "app_hmi.h"
#include "app_params.h"
#include "board_config.h"
#include "bsp_fake.h"
#include "cmd.h"
#include "rip_params_autogen.h"
#include "telemetry.h"
#include "utest.h"

/* ------------------------------------------------------------------ app stubs */
static int          g_start;
static int          g_stop;
static bool         g_zero_ok;
static float        g_ol_v;
static uint16_t     g_ol_ms;
static int          g_ol_calls;
static app_status_t g_status;

void app_request_start(void)
{
    g_start++;
}

void app_request_stop(void)
{
    g_stop++;
}

bool app_request_zero(void)
{
    return g_zero_ok;
}

bool app_request_openloop(float volts, uint16_t ms)
{
    g_ol_calls++;
    g_ol_v  = volts;
    g_ol_ms = ms;
    return (volts <= APP_OPENLOOP_VMAX) && (volts >= -APP_OPENLOOP_VMAX);
}

void app_get_status(app_status_t *out)
{
    *out = g_status;
}

/* ------------------------------------------------------------------ helpers */
static char g_reply[640];

static void reset(void)
{
    fake_reset();
    telemetry_init();
    app_params_init();
    app_cmd_init();
    g_start    = 0;
    g_stop     = 0;
    g_zero_ok  = true;
    g_ol_calls = 0;
    g_ol_v     = 0.0f;
    g_ol_ms    = 0u;
    memset(&g_status, 0, sizeof g_status);
}

/* Execute one command line, return the reply text. */
static const char *run(const char *line)
{
    char   buf[CMD_MAX_LINE + 1u];
    sbuf_t r;
    strncpy(buf, line, sizeof buf - 1u);
    buf[sizeof buf - 1u] = '\0';
    sb_init(&r, g_reply, sizeof g_reply);
    cmd_execute(buf, &r);
    return g_reply;
}

static bool starts(const char *s, const char *prefix)
{
    return strncmp(s, prefix, strlen(prefix)) == 0;
}

static bool contains(const char *s, const char *sub)
{
    return strstr(s, sub) != NULL;
}

static float param_ui(const char *name)
{
    for (size_t i = 0u; i < app_params_count(); i++) {
        if (strcmp(app_params_name(i), name) == 0) {
            return app_params_value_ui(i);
        }
    }
    return -12345.0f;
}

/* ------------------------------------------------------------------ UART commands */
static void test_start_stop(void)
{
    reset();
    UT_CHECK(starts(run("start"), "OK"));
    UT_CHECK(g_start == 1);
    UT_CHECK(starts(run("stop"), "OK"));
    UT_CHECK(g_stop == 1);
    UT_CHECK(g_start == 1);
}

static void test_zero(void)
{
    reset();
    UT_CHECK(starts(run("zero"), "OK"));
    g_zero_ok = false;
    UT_CHECK(starts(run("zero"), "ERR"));
}

static void test_version(void)
{
    reset();
    const char *r = run("version");
    UT_CHECK(contains(r, FW_VERSION_STR));
    UT_CHECK(contains(r, RIP_PRESET_NAME));
}

static void test_unknown_command(void)
{
    reset();
    UT_CHECK(starts(run("fly"), "ERR"));
}

static void test_get_all(void)
{
    reset();
    const char *r = run("get");
    /* one line per parameter, every name present */
    size_t lines = 0u;
    for (const char *p = r; *p != '\0'; p++) {
        lines += (*p == '\n') ? 1u : 0u;
    }
    UT_CHECK(lines == app_params_count());
    for (size_t i = 0u; i < app_params_count(); i++) {
        UT_CHECK(contains(r, app_params_name(i)));
    }
    UT_CHECK(strlen(r) < sizeof g_reply - 1u); /* not truncated */
}

static void test_get_one(void)
{
    reset();
    UT_CHECK(starts(run("get ke"), "ke=1500.0"));
    UT_CHECK(starts(run("get nope"), "ERR"));
}

static void test_set_ok(void)
{
    reset();
    UT_CHECK(starts(run("set ke 1200"), "OK ke=1200.0"));
    UT_NEAR(param_ui("ke"), 1200.0f, 1e-3);
    /* angles are entered in degrees */
    UT_CHECK(starts(run("set catch_deg 15"), "OK catch_deg=15.0"));
    UT_NEAR(param_ui("catch_deg"), 15.0f, 1e-3);
    UT_NEAR(app_params_get()->alpha_catch, 15.0f * 3.14159265f / 180.0f, 1e-5);
}

static void test_set_rejected(void)
{
    reset();
    const float ke0 = param_ui("ke");
    UT_CHECK(starts(run("set ke abc"), "ERR"));   /* not a number      */
    UT_CHECK(starts(run("set ke 12x"), "ERR"));   /* trailing junk     */
    UT_CHECK(starts(run("set ke"), "ERR"));       /* missing value     */
    UT_CHECK(starts(run("set nope 1"), "ERR"));   /* unknown name      */
    UT_CHECK(starts(run("set vmax 13"), "ERR"));  /* above 12 V limit  */
    UT_CHECK(starts(run("set amax 0.1"), "ERR")); /* below range       */
    UT_NEAR(param_ui("ke"), ke0, 1e-6);
    UT_NEAR(param_ui("vmax"), 12.0f, 1e-6);
}

static void test_defaults(void)
{
    reset();
    (void)run("set ke 1200");
    UT_CHECK(starts(run("defaults"), "OK"));
    UT_NEAR(param_ui("ke"), 1500.0f, 1e-3);
}

static void test_tlm(void)
{
    reset();
    UT_CHECK(starts(run("tlm 10"), "OK tlm 10"));
    UT_CHECK(telemetry_decimation() == 10u);
    UT_CHECK(starts(run("tlm 0"), "OK"));
    UT_CHECK(telemetry_decimation() == 0u);
    UT_CHECK(starts(run("tlm -1"), "ERR"));
    UT_CHECK(starts(run("tlm 1001"), "ERR"));
    UT_CHECK(starts(run("tlm"), "ERR"));
    UT_CHECK(telemetry_decimation() == 0u);
}

static void test_openloop(void)
{
    reset();
    UT_CHECK(starts(run("openloop 3 500"), "OK"));
    UT_CHECK(g_ol_calls == 1);
    UT_NEAR(g_ol_v, 3.0f, 1e-6);
    UT_CHECK(g_ol_ms == 500u);

    /* ms range is checked by the command, never reaches the app */
    UT_CHECK(starts(run("openloop 3 0"), "ERR"));
    UT_CHECK(starts(run("openloop 3 3001"), "ERR"));
    UT_CHECK(starts(run("openloop 3 1e9"), "ERR"));
    UT_CHECK(starts(run("openloop x 100"), "ERR"));
    UT_CHECK(starts(run("openloop 3"), "ERR"));
    UT_CHECK(g_ol_calls == 1);

    /* voltage limit is the app's decision */
    UT_CHECK(starts(run("openloop 7 100"), "ERR"));
    UT_CHECK(g_ol_calls == 2);
}

static void test_status(void)
{
    reset();
    g_status.state   = APP_ST_RUN;
    g_status.mode    = RIP_MODE_BALANCE;
    g_status.faults  = 0u;
    g_status.voltage = 1.5f;
    const char *r    = run("status");
    UT_CHECK(contains(r, "state=RUN"));
    UT_CHECK(contains(r, "mode=BAL"));
    UT_CHECK(contains(r, "V=1.50"));
    UT_CHECK(contains(r, "faults=0x00(OK)"));
}

/* ------------------------------------------------------------------ LCD pages */
static app_status_t st_run(void)
{
    app_status_t s;
    memset(&s, 0, sizeof s);
    s.state   = APP_ST_RUN;
    s.mode    = RIP_MODE_BALANCE;
    s.alpha   = 0.0017f; /* 0.1 deg  */
    s.theta   = 0.2147f; /* 12.3 deg */
    s.voltage = 7.6f;
    return s;
}

static void lcd(const app_status_t *s, char r0[17], char r1[17])
{
    memset(r0, 'X', 17);
    memset(r1, 'X', 17);
    app_hmi_format(s, r0, r1);
}

static void test_lcd_run_balance(void)
{
    char               r0[17];
    char               r1[17];
    const app_status_t s = st_run();
    lcd(&s, r0, r1);
    UT_CHECK(strcmp(r0, "RUN BAL a    0.1") == 0);
    UT_CHECK(strcmp(r1, "t  12.3 V  7.60 ") == 0);
}

static void test_lcd_modes(void)
{
    char         r0[17];
    char         r1[17];
    app_status_t s = st_run();
    s.mode         = RIP_MODE_SWINGUP;
    lcd(&s, r0, r1);
    UT_CHECK(starts(r0, "RUN SWG "));
    s.openloop = true;
    lcd(&s, r0, r1);
    UT_CHECK(starts(r0, "RUN OL  "));
    s.state = APP_ST_IDLE; /* mode only shown in RUN */
    lcd(&s, r0, r1);
    UT_CHECK(starts(r0, "IDLE    a"));
}

static void test_lcd_fault(void)
{
    char         r0[17];
    char         r1[17];
    app_status_t s = st_run();
    s.state        = APP_ST_FAULT;
    s.faults       = 0x04u;
    lcd(&s, r0, r1);
    UT_CHECK(strcmp(r0, "FAULT 0x04      ") == 0);
    UT_CHECK(strcmp(r1, "OVERCURRENT STOP") == 0);
}

static void test_lcd_always_16_chars(void)
{
    char              r0[17];
    char              r1[17];
    const app_state_t states[] = {APP_ST_IDLE, APP_ST_ARMING, APP_ST_RUN, APP_ST_FAULT};
    const float       vals[]   = {0.0f, -0.7f, 3.1f, -3.1f, 12.0f, -12.0f, 1e6f};
    app_status_t      s        = st_run();
    for (size_t i = 0u; i < sizeof states / sizeof states[0]; i++) {
        for (size_t k = 0u; k < sizeof vals / sizeof vals[0]; k++) {
            s.state   = states[i];
            s.alpha   = vals[k];
            s.theta   = vals[k];
            s.voltage = vals[k];
            s.faults  = 0xFFu;
            lcd(&s, r0, r1);
            UT_CHECK(strlen(r0) == 16u);
            UT_CHECK(strlen(r1) == 16u);
        }
    }
}

int main(void)
{
    UT_RUN(test_start_stop);
    UT_RUN(test_zero);
    UT_RUN(test_version);
    UT_RUN(test_unknown_command);
    UT_RUN(test_get_all);
    UT_RUN(test_get_one);
    UT_RUN(test_set_ok);
    UT_RUN(test_set_rejected);
    UT_RUN(test_defaults);
    UT_RUN(test_tlm);
    UT_RUN(test_openloop);
    UT_RUN(test_status);
    UT_RUN(test_lcd_run_balance);
    UT_RUN(test_lcd_modes);
    UT_RUN(test_lcd_fault);
    UT_RUN(test_lcd_always_16_chars);
    UT_REPORT();
}
