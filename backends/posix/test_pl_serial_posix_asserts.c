/**
 * @file  test_pl_serial_posix_asserts.c
 * @brief Assertion tests of the Linux backend.
 *
 * Usage: <program> <case>. Each case violates one precondition and is expected to abort.
 */
#include "test_posix_port.h"

static posix_port_t p;

/* The port is configured, the reopened device is not. */
static void start_reopened_device(void)
{
    set_up(&p);
    PL_CHECK_EQ(pl_serial_configure(&p.port, &config_8n1), PL_SERIAL_OK);
    pl_serial_posix_close(&p.ctx);
    (void)close(p.peer);
    open_device(&p);
    (void)pl_serial_start(&p.port);
}

static void open_null_ctx(void)
{
    (void)pl_serial_posix_open(NULL, "/dev/null");
}

static void open_null_path(void)
{
    (void)pl_serial_posix_open(&p.ctx, NULL);
}

static void close_null_ctx(void)
{
    pl_serial_posix_close(NULL);
}

static const struct {
    const char *name;
    void (*run)(void);
} cases[] = {
    {"start_reopened_device", start_reopened_device},
    {"open_null_ctx", open_null_ctx},
    {"open_null_path", open_null_path},
    {"close_null_ctx", close_null_ctx},
};

int main(int argc, char **argv)
{
    pl_check_expect_assert();
    for (size_t i = 0; argc == 2 && i < sizeof cases / sizeof cases[0]; ++i) {
        if (strcmp(argv[1], cases[i].name) == 0) {
            cases[i].run();
        }
    }
    return 1; /* unknown case or missing assertion */
}
