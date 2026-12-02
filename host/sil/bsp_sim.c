/**
 * @file    bsp_sim.c
 * @brief   Simulated BSP for software-in-the-loop: implements bsp.h on a PC.
 *
 * The UART TX bytes are written to a file and decoded by the same Python
 * code that decodes the real serial port. The I2C bytes are decoded as a
 * PCF8574/HD44780 so the final LCD content can be printed.
 */
#include <string.h>

#include "bsp.h"
#include "sim_io.h"

sim_io_t g_sim;

void sim_uart_inject(const char *text)
{
    const size_t n = strlen(text);
    for (size_t i = 0; i < n && g_sim.rx_len < sizeof g_sim.rx; i++) {
        g_sim.rx[g_sim.rx_len++] = (uint8_t)text[i];
    }
}

void bsp_init(void)
{
    g_sim.bridge_en = false;
    memset(g_sim.lcd, ' ', sizeof g_sim.lcd);
    g_sim.lcd[0][16] = '\0';
    g_sim.lcd[1][16] = '\0';
}

void bsp_tick_start(bsp_tick_cb_t cb)
{
    g_sim.tick_cb = cb;
}

uint16_t bsp_enc_arm_raw(void)
{
    return g_sim.enc_arm_raw;
}
uint16_t bsp_enc_pend_raw(void)
{
    return g_sim.enc_pend_raw;
}

void bsp_current_raw(uint16_t *is_a, uint16_t *is_b)
{
    *is_a = g_sim.is_a_raw;
    *is_b = g_sim.is_b_raw;
}

uint16_t bsp_pwm_period(void)
{
    return SIM_PWM_PERIOD;
}

void bsp_pwm_set(uint16_t cmp_a, uint16_t cmp_b)
{
    g_sim.pwm_a = cmp_a;
    g_sim.pwm_b = cmp_b;
}

void bsp_adc_trigger_set(uint16_t cmp)
{
    g_sim.adc_trig = cmp;
}
void bsp_bridge_enable(bool enable)
{
    g_sim.bridge_en = enable;
}
bool bsp_bridge_inhibit_sense(void)
{
    return g_sim.bridge_en && g_sim.estop_closed;
}

bool bsp_btn_start_raw(void)
{
    return g_sim.btn_start;
}
bool bsp_btn_stop_raw(void)
{
    return g_sim.btn_stop;
}
void bsp_led_set(bool on)
{
    g_sim.led = on;
}

/* --- HD44780 over PCF8574 decoder: latch a nibble on the falling edge of EN */
bool bsp_i2c_write(uint8_t addr7, const uint8_t *buf, uint16_t len)
{
    static uint8_t prev = 0;
    static int     half = 0;
    static uint8_t hi   = 0;
    static int     row  = 0;
    static int     col  = 0;
    (void)addr7;
    for (uint16_t i = 0; i < len; i++) {
        const uint8_t b = buf[i];
        if ((prev & 0x04u) && !(b & 0x04u)) { /* EN falling edge */
            const uint8_t nib = (uint8_t)(b >> 4);
            if (half == 0) {
                hi   = nib;
                half = 1;
            } else {
                const uint8_t v = (uint8_t)((hi << 4) | nib);
                half            = 0;
                if (b & 0x01u) { /* RS = data */
                    if (row < 2 && col < 16) {
                        g_sim.lcd[row][col] = (char)v;
                    }
                    col++;
                } else if (v & 0x80u) { /* set DDRAM address */
                    row = (v & 0x40u) ? 1 : 0;
                    col = v & 0x0F;
                } else if (v == 0x01u) { /* clear */
                    memset(g_sim.lcd, ' ', sizeof g_sim.lcd);
                    g_sim.lcd[0][16] = '\0';
                    g_sim.lcd[1][16] = '\0';
                } else if (v == 0x02u || v == 0x28u || v == 0x0Cu || v == 0x06u) {
                    /* init / mode commands */
                } else {
                    /* other commands ignored */
                }
            }
        }
        prev = b;
    }
    return true;
}

bool bsp_uart_tx_busy(void)
{
    return false;
} /* "DMA" completes instantly */

bool bsp_uart_tx(const uint8_t *buf, uint16_t len)
{
    if (g_sim.uart_out != NULL) {
        fwrite(buf, 1, len, g_sim.uart_out);
    }
    g_sim.uart_bytes += len;
    return true;
}

uint16_t bsp_uart_rx(uint8_t *buf, uint16_t max)
{
    uint16_t n = 0;
    while (g_sim.rx_pos < g_sim.rx_len && n < max) {
        buf[n++] = g_sim.rx[g_sim.rx_pos++];
    }
    if (g_sim.rx_pos == g_sim.rx_len) {
        g_sim.rx_pos = 0;
        g_sim.rx_len = 0;
    }
    return n;
}

uint32_t bsp_millis(void)
{
    return g_sim.millis;
}
void bsp_delay_ms(uint32_t ms)
{
    (void)ms;
}
uint32_t bsp_cycles(void)
{
    return 0u;
}
uint32_t bsp_cycles_per_us(void)
{
    return 72u;
}
void bsp_watchdog_kick(void)
{
}
uint32_t bsp_irq_lock(void)
{
    return 0u;
}
void bsp_irq_unlock(uint32_t key)
{
    (void)key;
}
