/**
 * @file    cmd.h
 * @brief   Line-based command interpreter on the UART ("set ke 1200\n").
 *
 * The command table is provided by the application layer, so this service
 * does not depend on anything above it. Replies are sent as TEXT telemetry
 * frames. Built-in command: "help".
 */
#ifndef CMD_H
#define CMD_H

#include <stddef.h>

#include "strfmt.h"

#define CMD_MAX_LINE (80u)
#define CMD_MAX_ARGS (4u)

typedef void (*cmd_fn_t)(int argc, char *argv[], sbuf_t *reply);

typedef struct {
    const char *name;
    const char *help;
    cmd_fn_t    fn;
} cmd_entry_t;

void cmd_init(const cmd_entry_t *table, size_t count);
/** Background: read UART bytes, execute complete lines. */
void cmd_poll(void);
/** Execute one line (modified in place). Exposed for unit tests. */
void cmd_execute(char *line, sbuf_t *reply);

#endif /* CMD_H */
