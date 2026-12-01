/**
 * @file    ctrl_replay.c
 * @brief   Back-to-back test harness: feeds the firmware controller
 *          (rip_controller.c) with a recorded measurement sequence and prints
 *          its outputs, so they can be compared sample by sample with the
 *          Python reference (sim/04_sil_compare.py).
 *
 * stdin : one line per tick  "theta,alpha_unwrapped,enabled"
 * stdout: one line per tick  "voltage,mode,energy"
 * argv  : optional overrides "name=value" (pfl=1, amax=14, ...) via app_params_set
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app_params.h"
#include "rip_controller.h"

int main(int argc, char **argv)
{
    app_params_init();
    for (int i = 1; i < argc; i++) {
        char  name[32];
        float v;
        if (sscanf(argv[i], "%31[^=]=%f", name, &v) != 2 || !app_params_set(name, v)) {
            fprintf(stderr, "bad override %s\n", argv[i]);
            return 2;
        }
    }
    rip_ctrl_t c;
    rip_ctrl_init(&c, app_params_get());

    char line[128];
    int  prev_en = 0;
    while (fgets(line, sizeof line, stdin)) {
        float theta, alpha;
        int   en;
        if (sscanf(line, "%f,%f,%d", &theta, &alpha, &en) != 3) {
            continue;
        }
        rip_ctrl_update_state(&c, theta, alpha);
        rip_ctrl_out_t o = {0.0f, 0.0f, 0.0f, RIP_MODE_SWINGUP, false};
        if (en) {
            if (!prev_en) {
                rip_ctrl_reset_mode(&c);
            }
            o = rip_ctrl_compute(&c);
        } else {
            o.energy = rip_energy(&c.p, rip_ctrl_state(&c)->alpha, rip_ctrl_state(&c)->dalpha);
        }
        prev_en = en;
        printf("%.7g,%d,%.7g\n", (double)o.voltage, en ? (int)o.mode : -1, (double)o.energy);
    }
    return 0;
}
