/**
 * @file    cmd.c
 * @brief   Line-based command interpreter.
 */
#include "cmd.h"

#include <string.h>

#include "bsp.h"
#include "telemetry.h"

static const cmd_entry_t *s_table;
static size_t             s_count;
static char               s_line[CMD_MAX_LINE + 1u];
static size_t             s_len;
static bool               s_overflow;

void cmd_init(const cmd_entry_t *table, size_t count)
{
    s_table    = table;
    s_count    = count;
    s_len      = 0u;
    s_overflow = false;
}

static int tokenize(char *line, char *argv[])
{
    int   argc = 0;
    char *p    = line;
    while ((*p != '\0') && (argc < (int)CMD_MAX_ARGS)) {
        while ((*p == ' ') || (*p == '\t')) {
            *p++ = '\0';
        }
        if (*p == '\0') {
            break;
        }
        argv[argc++] = p;
        while ((*p != '\0') && (*p != ' ') && (*p != '\t')) {
            p++;
        }
    }
    return argc;
}

void cmd_execute(char *line, sbuf_t *reply)
{
    char     *argv[CMD_MAX_ARGS];
    const int argc = tokenize(line, argv);
    if (argc == 0) {
        return;
    }
    if (strcmp(argv[0], "help") == 0) {
        for (size_t i = 0u; i < s_count; i++) {
            sb_str(reply, s_table[i].name);
            sb_str(reply, " - ");
            sb_str(reply, s_table[i].help);
            sb_char(reply, '\n');
        }
        return;
    }
    for (size_t i = 0u; i < s_count; i++) {
        if (strcmp(argv[0], s_table[i].name) == 0) {
            s_table[i].fn(argc, argv, reply);
            return;
        }
    }
    sb_str(reply, "ERR unknown command '");
    sb_str(reply, argv[0]);
    sb_str(reply, "' (try help)");
}

void cmd_poll(void)
{
    uint8_t  rx[32];
    uint16_t n;
    while ((n = bsp_uart_rx(rx, (uint16_t)sizeof rx)) > 0u) {
        for (uint16_t i = 0u; i < n; i++) {
            const char c = (char)rx[i];
            if ((c == '\n') || (c == '\r')) {
                if (s_overflow) {
                    telemetry_send_text("ERR line too long");
                } else if (s_len > 0u) {
                    static char reply_buf[640];
                    sbuf_t      reply;
                    s_line[s_len] = '\0';
                    sb_init(&reply, reply_buf, sizeof reply_buf);
                    cmd_execute(s_line, &reply);
                    if (reply.len > 0u) {
                        telemetry_send_text(reply_buf);
                    }
                } else {
                    /* empty line */
                }
                s_len      = 0u;
                s_overflow = false;
            } else if (s_len < CMD_MAX_LINE) {
                s_line[s_len++] = c;
            } else {
                s_overflow = true;
            }
        }
    }
}
