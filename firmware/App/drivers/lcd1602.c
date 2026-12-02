/**
 * @file    lcd1602.c
 * @brief   HD44780 over PCF8574.
 */
#include "lcd1602.h"

#include <stddef.h>

#include "bsp.h"

#define PIN_RS (0x01u)
#define PIN_EN (0x04u)
#define PIN_BL (0x08u)

/* Append the two I2C bytes that clock one nibble (EN high then low). */
static size_t put_nibble(uint8_t *buf, size_t n, uint8_t nibble, uint8_t ctrl)
{
    const uint8_t d = (uint8_t)((nibble << 4) | ctrl | PIN_BL);
    buf[n++]        = (uint8_t)(d | PIN_EN);
    buf[n++]        = d;
    return n;
}

static size_t put_byte(uint8_t *buf, size_t n, uint8_t value, uint8_t ctrl)
{
    n = put_nibble(buf, n, (uint8_t)(value >> 4), ctrl);
    return put_nibble(buf, n, (uint8_t)(value & 0x0Fu), ctrl);
}

static bool command(const lcd1602_t *lcd, uint8_t cmd)
{
    uint8_t      buf[4];
    const size_t n = put_byte(buf, 0u, cmd, 0u);
    return bsp_i2c_write(lcd->addr, buf, (uint16_t)n);
}

bool lcd1602_init(lcd1602_t *lcd, uint8_t addr7)
{
    lcd->addr = addr7;
    uint8_t buf[2];
    bool    ok = true;

    bsp_delay_ms(50u); /* > 40 ms after Vcc rises */
    /* HD44780 "initialisation by instruction" -> 4-bit mode */
    for (uint32_t i = 0u; i < 3u; i++) {
        ok = ok && bsp_i2c_write(addr7, buf, (uint16_t)put_nibble(buf, 0u, 0x03u, 0u));
        bsp_delay_ms(5u);
    }
    ok = ok && bsp_i2c_write(addr7, buf, (uint16_t)put_nibble(buf, 0u, 0x02u, 0u));
    bsp_delay_ms(1u);

    ok = ok && command(lcd, 0x28u); /* 4-bit, 2 lines, 5x8 */
    ok = ok && command(lcd, 0x0Cu); /* display on, cursor off */
    ok = ok && command(lcd, 0x06u); /* entry mode: increment */
    ok = ok && command(lcd, 0x01u); /* clear */
    bsp_delay_ms(2u);
    lcd->ok = ok;
    return ok;
}

bool lcd1602_write_row(const lcd1602_t *lcd, uint8_t row, const char *text)
{
    if (!lcd->ok) {
        return false;
    }
    /* 1 command + 16 characters, 4 bytes each */
    uint8_t buf[4u * (1u + LCD1602_COLS)];
    size_t  n = put_byte(buf, 0u, (uint8_t)(0x80u | ((row != 0u) ? 0x40u : 0x00u)), 0u);

    bool ended = false;
    for (uint32_t i = 0u; i < LCD1602_COLS; i++) {
        char c = ' ';
        if (!ended && (text[i] != '\0')) {
            c = text[i];
        } else {
            ended = true;
        }
        n = put_byte(buf, n, (uint8_t)c, PIN_RS);
    }
    return bsp_i2c_write(lcd->addr, buf, (uint16_t)n);
}
