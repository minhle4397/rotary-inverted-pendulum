/**
 * @file    app_hmi.c
 * @brief   Buttons, LED and LCD (background loop).
 */
#include "app_hmi.h"

#include "app.h"
#include "board_config.h"
#include "bsp.h"
#include "button.h"
#include "ctrl_math.h"
#include "lcd1602.h"
#include "safety.h"
#include "strfmt.h"

#define BTN_PERIOD_MS (10u)
#define LCD_PERIOD_MS (200u)

static button_t  s_btn_start;
static button_t  s_btn_stop;
static lcd1602_t s_lcd;
static uint32_t  s_t_btn;
static uint32_t  s_t_lcd;

void app_hmi_init(void)
{
    button_init(&s_btn_start, (uint8_t)BOARD_BTN_DEBOUNCE_SAMPLES);
    button_init(&s_btn_stop, (uint8_t)BOARD_BTN_DEBOUNCE_SAMPLES);
    (void)lcd1602_init(&s_lcd, (uint8_t)BOARD_LCD_I2C_ADDR); /* missing LCD is not fatal */
    s_t_btn = 0u;
    s_t_lcd = 0u;
}

void app_hmi_format(const app_status_t *st, char row0[17], char row1[17])
{
    sbuf_t a;
    sbuf_t b;
    sb_init(&a, row0, 17u);
    sb_init(&b, row1, 17u);

    if (st->state == APP_ST_FAULT) {
        sb_str(&a, "FAULT 0x");
        sb_hex(&a, st->faults, 2u);
        sb_str(&b, safety_fault_name(st->faults));
        sb_pad(&b, 12u);
        sb_str(&b, "STOP");
    } else {
        sb_str(&a, app_state_name(st->state));
        sb_pad(&a, 4u);
        if (st->state == APP_ST_RUN) {
            sb_str(&a, st->openloop ? "OL" : ((st->mode == RIP_MODE_BALANCE) ? "BAL" : "SWG"));
        }
        sb_pad(&a, 8u);
        sb_str(&a, "a");
        sb_f32(&a, CTRL_RAD2DEG(st->alpha), 1u, 7u);
        sb_str(&b, "t");
        sb_f32(&b, CTRL_RAD2DEG(st->theta), 1u, 6u);
        sb_str(&b, " V");
        sb_f32(&b, st->voltage, 2u, 6u);
    }
    sb_pad(&a, 16u);
    sb_pad(&b, 16u);
}

static void update_led(app_state_t st, uint32_t now)
{
    bool on;
    switch (st) {
    case APP_ST_RUN:
    case APP_ST_ARMING:
        on = true;
        break;
    case APP_ST_FAULT:
        on = ((now / 100u) % 2u) == 0u;
        break;
    case APP_ST_IDLE:
    default:
        on = ((now / 500u) % 2u) == 0u;
        break;
    }
    bsp_led_set(on);
}

void app_hmi_poll(uint32_t now_ms)
{
    if ((now_ms - s_t_btn) >= BTN_PERIOD_MS) {
        s_t_btn = now_ms;
        if (button_update(&s_btn_stop, bsp_btn_stop_raw()) == BUTTON_EV_PRESSED) {
            app_request_stop();
        }
        if (button_update(&s_btn_start, bsp_btn_start_raw()) == BUTTON_EV_PRESSED) {
            app_request_start();
        }
    }

    app_status_t st;
    app_get_status(&st);
    update_led(st.state, now_ms);

    if ((now_ms - s_t_lcd) >= LCD_PERIOD_MS) {
        s_t_lcd = now_ms;
        char r0[17];
        char r1[17];
        app_hmi_format(&st, r0, r1);
        (void)lcd1602_write_row(&s_lcd, 0u, r0);
        (void)lcd1602_write_row(&s_lcd, 1u, r1);
    }
}
