/**
 * @file    test_cmd.c
 * @brief   Command interpreter: tokenizing, dispatch, help, line assembly over UART (uses bsp_fake).
 */
#include <string.h>

#include "bsp_fake.h"
#include "cmd.h"
#include "telemetry.h"
#include "utest.h"

static int  g_calls;
static int  g_argc;
static char g_argv[CMD_MAX_ARGS][16];

static void fn_set(int argc, char *argv[], sbuf_t *reply)
{
    g_calls++;
    g_argc = argc;
    for (int i = 0; i < argc; i++) {
        strncpy(g_argv[i], argv[i], sizeof g_argv[i] - 1u);
        g_argv[i][sizeof g_argv[i] - 1u] = '\0';
    }
    sb_str(reply, "OK");
}

static void fn_quiet(int argc, char *argv[], sbuf_t *reply)
{
    (void)argc;
    (void)argv;
    (void)reply;
    g_calls++;
}

static const cmd_entry_t k_table[] = {
    {"set", "set <name> <value>", fn_set},
    {"quiet", "no reply", fn_quiet},
};

static char   g_buf[256];
static sbuf_t g_reply;

static void setup(void)
{
    fake_reset();
    telemetry_init();
    cmd_init(k_table, sizeof k_table / sizeof k_table[0]);
    sb_init(&g_reply, g_buf, sizeof g_buf);
    g_calls = 0;
    g_argc  = 0;
    memset(g_argv, 0, sizeof g_argv);
}

/* Text payload of the frame at offset `off` in g_fake.tx, NUL-terminated into out. */
static size_t frame_text(size_t off, char *out)
{
    const uint8_t len = g_fake.tx[off + 2u];
    memcpy(out, &g_fake.tx[off + 4u], len);
    out[len] = '\0';
    return (size_t)len + TLM_FRAME_OVERHEAD;
}

static void test_dispatch_and_args(void)
{
    char line[] = "set ke 1200";
    setup();
    cmd_execute(line, &g_reply);
    UT_CHECK(g_calls == 1);
    UT_CHECK(g_argc == 3);
    UT_CHECK(strcmp(g_argv[0], "set") == 0);
    UT_CHECK(strcmp(g_argv[1], "ke") == 0);
    UT_CHECK(strcmp(g_argv[2], "1200") == 0);
    UT_CHECK(strcmp(g_buf, "OK") == 0);
}

static void test_extra_whitespace(void)
{
    char line[] = "  set\t ke   1  ";
    setup();
    cmd_execute(line, &g_reply);
    UT_CHECK(g_argc == 3);
    UT_CHECK(strcmp(g_argv[1], "ke") == 0);
    UT_CHECK(strcmp(g_argv[2], "1") == 0);
}

static void test_max_args(void)
{
    char line[] = "set a b c";
    setup();
    cmd_execute(line, &g_reply);
    UT_CHECK(g_argc == 4);
    UT_CHECK(strcmp(g_argv[3], "c") == 0);
}

static void test_blank_line_does_nothing(void)
{
    char line[] = "   ";
    setup();
    cmd_execute(line, &g_reply);
    UT_CHECK(g_calls == 0);
    UT_CHECK(g_reply.len == 0u);
}

static void test_unknown_command(void)
{
    char line[] = "foo 1";
    setup();
    cmd_execute(line, &g_reply);
    UT_CHECK(g_calls == 0);
    UT_CHECK(strncmp(g_buf, "ERR unknown command 'foo'", 25u) == 0);
}

static void test_help_lists_table(void)
{
    char line[] = "help";
    setup();
    cmd_execute(line, &g_reply);
    UT_CHECK(strcmp(g_buf, "set - set <name> <value>\nquiet - no reply\n") == 0);
}

static void test_prefix_is_not_a_match(void)
{
    char line[] = "se 1";
    setup();
    cmd_execute(line, &g_reply);
    UT_CHECK(g_calls == 0);
}

static void test_poll_reply_as_text_frame(void)
{
    char text[TLM_MAX_PAYLOAD + 1u];
    setup();
    fake_rx_inject("set ke 5\r\n");
    cmd_poll();
    telemetry_poll();
    UT_CHECK(g_calls == 1);
    UT_CHECK(g_fake.tx[3] == TLM_TYPE_TEXT);
    UT_CHECK(frame_text(0u, text) == g_fake.tx_len); /* exactly one frame: "\n" after "\r" is ignored */
    UT_CHECK(strcmp(text, "OK") == 0);
}

static void test_poll_no_reply_no_frame(void)
{
    setup();
    fake_rx_inject("quiet\n");
    cmd_poll();
    telemetry_poll();
    UT_CHECK(g_calls == 1);
    UT_CHECK(g_fake.tx_len == 0u);
}

static void test_poll_partial_line_waits(void)
{
    setup();
    fake_rx_inject("set ke");
    cmd_poll();
    UT_CHECK(g_calls == 0);
    fake_rx_inject(" 7\n");
    cmd_poll();
    UT_CHECK(g_calls == 1);
    UT_CHECK(strcmp(g_argv[2], "7") == 0);
}

static void test_poll_two_lines(void)
{
    setup();
    fake_rx_inject("quiet\nquiet\n");
    cmd_poll();
    UT_CHECK(g_calls == 2);
}

static void test_poll_line_too_long(void)
{
    char long_line[CMD_MAX_LINE + 12u];
    char text[TLM_MAX_PAYLOAD + 1u];
    memset(long_line, 'x', CMD_MAX_LINE + 10u);
    long_line[CMD_MAX_LINE + 10u] = '\n';
    long_line[CMD_MAX_LINE + 11u] = '\0';
    setup();
    fake_rx_inject(long_line);
    cmd_poll();
    telemetry_poll();
    (void)frame_text(0u, text);
    UT_CHECK(strcmp(text, "ERR line too long") == 0);
    /* the interpreter recovers on the next line */
    g_fake.tx_len = 0u;
    fake_rx_inject("quiet\n");
    cmd_poll();
    UT_CHECK(g_calls == 1);
}

int main(void)
{
    UT_RUN(test_dispatch_and_args);
    UT_RUN(test_extra_whitespace);
    UT_RUN(test_max_args);
    UT_RUN(test_blank_line_does_nothing);
    UT_RUN(test_unknown_command);
    UT_RUN(test_help_lists_table);
    UT_RUN(test_prefix_is_not_a_match);
    UT_RUN(test_poll_reply_as_text_frame);
    UT_RUN(test_poll_no_reply_no_frame);
    UT_RUN(test_poll_partial_line_waits);
    UT_RUN(test_poll_two_lines);
    UT_RUN(test_poll_line_too_long);
    UT_REPORT();
}
