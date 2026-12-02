/**
 * @file    sil_main.c
 * @brief   Software-in-the-loop test bench.
 *
 * Runs the UNMODIFIED firmware (app_init / control ISR / app_background)
 * against the nonlinear plant model. Every 1 ms:
 *   plant state -> encoder counts + IS ADC values -> control ISR -> background
 *   loop -> PWM compare values -> motor voltage -> plant integration (5 x RK4 0.2 ms)
 *
 * Usage:
 *   rip_sil [--t-end 10] [--start 0.5] [--uart out.bin] [--truth out.csv]
 *           [--cmd "0.1:tlm 1"]... [--tap 6.0:0.02:0.02] [--scale kv=0.9]...
 *           [--estop-open 3.0] [--press-stop 8.0] [--clamp-arm 1] [--bp 1e-4]
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app.h"
#include "board_config.h"
#include "plant.h"
#include "rip_params_autogen.h"
#include "sim_io.h"

#define MAX_CMDS 16

typedef struct {
    double t;
    char   text[96];
    int    done;
} sched_cmd_t;

static double wrap_pi(double a)
{
    a = fmod(a + M_PI, 2.0 * M_PI);
    if (a < 0) {
        a += 2.0 * M_PI;
    }
    return a - M_PI;
}

static int scale_param(plant_params_t *p, const char *arg)
{
    char   name[16];
    double f;
    if (sscanf(arg, "%15[^=]=%lf", name, &f) != 2) {
        return -1;
    }
#define S(n)                                                                                                           \
    if (strcmp(name, #n) == 0) {                                                                                       \
        p->n *= f;                                                                                                     \
        return 0;                                                                                                      \
    }
    S(Jr)
    S(Jp0)
    S(mp) S(lp) S(kv) S(be) S(Lr) S(Rm)
#undef S
        return -1;
}

int main(int argc, char **argv)
{
    double         t_end = 10.0, t_start = 0.5, t_estop = -1.0, t_stop = -1.0;
    double         tap_t = -1.0, tap_dur = 0.0, tap_tq = 0.0;
    const char    *uart_path = "sil_uart.bin", *truth_path = "sil_truth.csv";
    sched_cmd_t    cmds[MAX_CMDS];
    int            ncmd = 0;
    plant_params_t pp;
    plant_default_params(&pp);

    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        const char *v = (i + 1 < argc) ? argv[i + 1] : NULL;
        if (!v) {
            fprintf(stderr, "missing value for %s\n", a);
            return 2;
        }
        if (!strcmp(a, "--t-end"))
            t_end = atof(v);
        else if (!strcmp(a, "--start"))
            t_start = atof(v);
        else if (!strcmp(a, "--uart"))
            uart_path = v;
        else if (!strcmp(a, "--truth"))
            truth_path = v;
        else if (!strcmp(a, "--estop-open"))
            t_estop = atof(v);
        else if (!strcmp(a, "--press-stop"))
            t_stop = atof(v);
        else if (!strcmp(a, "--clamp-arm"))
            pp.clamp_arm = atoi(v) != 0;
        else if (!strcmp(a, "--bp"))
            pp.Bp = atof(v);
        else if (!strcmp(a, "--tap")) {
            if (sscanf(v, "%lf:%lf:%lf", &tap_t, &tap_dur, &tap_tq) != 3) {
                fprintf(stderr, "bad --tap\n");
                return 2;
            }
        } else if (!strcmp(a, "--scale")) {
            if (scale_param(&pp, v)) {
                fprintf(stderr, "bad --scale %s\n", v);
                return 2;
            }
        } else if (!strcmp(a, "--cmd")) {
            if (ncmd >= MAX_CMDS) {
                fprintf(stderr, "too many --cmd\n");
                return 2;
            }
            const char *colon = strchr(v, ':');
            if (!colon) {
                fprintf(stderr, "bad --cmd (t:text)\n");
                return 2;
            }
            cmds[ncmd].t = atof(v);
            snprintf(cmds[ncmd].text, sizeof cmds[ncmd].text, "%s\n", colon + 1);
            cmds[ncmd].done = 0;
            ncmd++;
        } else {
            fprintf(stderr, "unknown option %s\n", a);
            return 2;
        }
        i++;
    }

    FILE *fu = fopen(uart_path, "wb");
    FILE *ft = fopen(truth_path, "w");
    if (!fu || !ft) {
        perror("open output");
        return 1;
    }
    fprintf(ft, "t,theta,alpha,dtheta,dalpha,V,i,bridge\n");

    memset(&g_sim, 0, sizeof g_sim);
    g_sim.uart_out     = fu;
    g_sim.estop_closed = true;

    plant_state_t x        = {0.0, M_PI, 0.0, 0.0}; /* hanging at rest */
    const double  x0_theta = x.theta, x0_alpha = x.alpha;
    const double  res         = 2.0 * M_PI / (double)RIP_ENC_CPR;
    const double  is_lsb_amps = (BOARD_ADC_VREF_V / (double)BOARD_ADC_FULL_SCALE) / BOARD_IS_R_OHM * BOARD_IS_KILIS;
    double        v_applied   = 0.0;
    int           bridge      = 0;

    app_init(); /* the firmware boots */

    const long n_steps = lround(t_end / 1e-3);
    for (long k = 0; k < n_steps; k++) {
        const double t = (double)k * 1e-3;
        g_sim.millis   = (uint32_t)k;

        /* ---- sensors: encoder counts relative to power-up, wiring direction applied */
        const long ca      = lround((x.theta - x0_theta) / res);
        const long cp      = lround((x.alpha - x0_alpha) / res);
        g_sim.enc_arm_raw  = (uint16_t)(int32_t)(BOARD_ENC_ARM_DIR * ca);
        g_sim.enc_pend_raw = (uint16_t)(int32_t)(BOARD_ENC_PEND_DIR * cp);

        /* ---- BTN8982 IS: only the PWM-ing half-bridge reports the current */
        const double i_now = plant_current(&pp, &x, v_applied, bridge);
        const double raw   = fmin(fabs(i_now) / is_lsb_amps, (double)BOARD_ADC_FULL_SCALE);
        g_sim.is_a_raw     = (g_sim.pwm_a > 0) ? (uint16_t)lround(raw) : 0;
        g_sim.is_b_raw     = (g_sim.pwm_b > 0) ? (uint16_t)lround(raw) : 0;

        /* ---- test script: buttons, E-stop, UART commands */
        g_sim.btn_start    = (t >= t_start) && (t < t_start + 0.1);
        g_sim.btn_stop     = (t_stop >= 0) && (t >= t_stop) && (t < t_stop + 0.1);
        g_sim.estop_closed = !((t_estop >= 0) && (t >= t_estop));
        for (int c = 0; c < ncmd; c++) {
            if (!cmds[c].done && t >= cmds[c].t) {
                sim_uart_inject(cmds[c].text);
                cmds[c].done = 1;
            }
        }

        /* ---- firmware: 1 kHz interrupt, then one pass of the main loop */
        g_sim.tick_cb();
        app_background();

        /* ---- actuator: PWM -> motor voltage (hardware polarity applied) */
        bridge    = g_sim.bridge_en && g_sim.estop_closed;
        v_applied = bridge ? ((double)g_sim.pwm_a - (double)g_sim.pwm_b) / SIM_PWM_PERIOD * BOARD_VBUS_NOMINAL_V *
                                 BOARD_MOTOR_DIR
                           : 0.0;

        fprintf(ft, "%.4f,%.7f,%.7f,%.6f,%.6f,%.5f,%.5f,%d\n", t, x.theta, wrap_pi(x.alpha), x.dtheta, x.dalpha,
                v_applied, plant_current(&pp, &x, v_applied, bridge), bridge);

        /* ---- plant: 1 ms = 5 x RK4 0.2 ms (thesis 3.3.2 c) */
        const double tau_ext = (tap_t >= 0 && t >= tap_t && t < tap_t + tap_dur) ? tap_tq : 0.0;
        for (int s = 0; s < 5; s++) {
            plant_step(&pp, &x, v_applied, bridge, tau_ext, 2e-4);
        }
    }

    fclose(fu);
    fclose(ft);
    app_status_t st;
    app_get_status(&st);
    printf("SIL done: %.1f s simulated, %u UART bytes\n", t_end, (unsigned)g_sim.uart_bytes);
    printf("final state=%s mode=%s theta=%.2f deg alpha=%.3f deg faults=0x%02X\n", app_state_name(st.state),
           st.mode == RIP_MODE_BALANCE ? "BALANCE" : "SWINGUP", st.theta * 180.0 / M_PI, st.alpha * 180.0 / M_PI,
           (unsigned)st.faults);
    printf("LCD  +----------------+\n     |%s|\n     |%s|\n     +----------------+\n", g_sim.lcd[0], g_sim.lcd[1]);
    return 0;
}
