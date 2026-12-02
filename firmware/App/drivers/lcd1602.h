/**
 * @file    lcd1602.h
 * @brief   HD44780 16x2 LCD through a PCF8574 I2C backpack (4-bit mode).
 *
 * PCF8574 bit mapping (common backpack):
 *   P0 RS, P1 RW, P2 EN, P3 backlight, P4..P7 = D4..D7
 * One I2C transaction per line (4 bytes per character), so a full refresh
 * takes ~2 x 6 ms at 100 kHz. Call only from the background loop.
 */
#ifndef LCD1602_H
#define LCD1602_H

#include <stdbool.h>
#include <stdint.h>

#define LCD1602_COLS (16u)

typedef struct {
    uint8_t addr;
    bool    ok;
} lcd1602_t;

/** Power-on initialisation (~60 ms, blocking). Returns false if no ACK. */
bool lcd1602_init(lcd1602_t *lcd, uint8_t addr7);
/** Write one full row (text is padded/truncated to 16 characters). */
bool lcd1602_write_row(const lcd1602_t *lcd, uint8_t row, const char *text);

#endif /* LCD1602_H */
