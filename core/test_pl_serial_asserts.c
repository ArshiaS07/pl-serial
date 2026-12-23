/**
 * @file  test_pl_serial_asserts.c
 * @brief Assertion tests of the core.
 *
 * Usage: <program> <case>. Each case violates one precondition and is expected to abort.
 */
#include "pl_check.h"
#include "pl_serial.h"
#include "test_fake_backend.h"

static fake_backend_t   fake;
static pl_serial_port_t port;
static uint16_t         storage[2][4];

static const pl_serial_buffers_t buffers = {
    .rx = (uint8_t *)storage[0],
    .rx_size = sizeof storage[0],
    .tx = (uint8_t *)storage[1],
    .tx_size = sizeof storage[1],
};

static const pl_serial_config_t config_8n1 = {.baud = 115200u, .data_bits = 8u};
static const pl_serial_config_t nine_bits = {.baud = 115200u, .data_bits = 9u};

static void init_null_port(void)
{
    pl_serial_init(NULL, &fake_backend, &fake, &buffers);
}

static void init_null_backend(void)
{
    pl_serial_init(&port, NULL, &fake, &buffers);
}

static void init_null_buffers(void)
{
    pl_serial_init(&port, &fake_backend, &fake, NULL);
}

static void init_rx_size_6(void)
{
    pl_serial_buffers_t b = buffers;
    b.rx_size = 6u;
    pl_serial_init(&port, &fake_backend, &fake, &b);
}

static void init_tx_size_6(void)
{
    pl_serial_buffers_t b = buffers;
    b.tx_size = 6u;
    pl_serial_init(&port, &fake_backend, &fake, &b);
}

static void configure_null_port(void)
{
    (void)pl_serial_configure(NULL, &config_8n1);
}

static void configure_null_config(void)
{
    (void)pl_serial_configure(&port, NULL);
}

static void configure_running(void)
{
    (void)pl_serial_configure(&port, &config_8n1);
    (void)pl_serial_start(&port);
    (void)pl_serial_configure(&port, &config_8n1);
}

/* Requests 9 data bits with the given ring storage. */
static void configure_9_bits_on(const pl_serial_buffers_t *b)
{
    pl_serial_init(&port, &fake_backend, &fake, b);
    (void)pl_serial_configure(&port, &nine_bits);
}

static void configure_9_bits_rx_unaligned(void)
{
    pl_serial_buffers_t b = buffers;
    b.rx += 1;
    b.rx_size = 4u;
    configure_9_bits_on(&b);
}

static void configure_9_bits_tx_unaligned(void)
{
    pl_serial_buffers_t b = buffers;
    b.tx += 1;
    b.tx_size = 4u;
    configure_9_bits_on(&b);
}

static void configure_9_bits_rx_size_1(void)
{
    pl_serial_buffers_t b = buffers;
    b.rx_size = 1u;
    configure_9_bits_on(&b);
}

static void configure_9_bits_tx_size_1(void)
{
    pl_serial_buffers_t b = buffers;
    b.tx_size = 1u;
    configure_9_bits_on(&b);
}

static void start_unconfigured(void)
{
    (void)pl_serial_start(&port);
}

static void start_after_unsupported_config(void)
{
    (void)pl_serial_configure(&port, &config_8n1);
    fake.configure_result = PL_SERIAL_ERR_UNSUPPORTED;
    (void)pl_serial_configure(&port, &config_8n1);
    (void)pl_serial_start(&port);
}

static void start_after_invalid_config(void)
{
    const pl_serial_config_t no_baud = {.data_bits = 8u};

    (void)pl_serial_configure(&port, &config_8n1);
    (void)pl_serial_configure(&port, &no_baud);
    (void)pl_serial_start(&port);
}

static void start_null_port(void)
{
    (void)pl_serial_start(NULL);
}

static void start_running(void)
{
    (void)pl_serial_configure(&port, &config_8n1);
    (void)pl_serial_start(&port);
    (void)pl_serial_start(&port);
}

static void write_null_port(void)
{
    (void)pl_serial_write(NULL, "a", 1u);
}

static void write_stopped(void)
{
    (void)pl_serial_configure(&port, &config_8n1);
    (void)pl_serial_write(&port, "a", 1u);
}

static void write_null_src(void)
{
    (void)pl_serial_configure(&port, &config_8n1);
    (void)pl_serial_start(&port);
    (void)pl_serial_write(&port, NULL, 1u);
}

static void write_all_null_port(void)
{
    (void)pl_serial_write_all(NULL, "a", 1u);
}

static void write_all_stopped(void)
{
    (void)pl_serial_configure(&port, &config_8n1);
    (void)pl_serial_write_all(&port, "a", 1u);
}

static void read_null_port(void)
{
    uint8_t byte;

    (void)pl_serial_read(NULL, &byte, 1u);
}

static void read_null_dst(void)
{
    (void)pl_serial_read(&port, NULL, 1u);
}

static void rx_count_null_port(void)
{
    (void)pl_serial_rx_count(NULL);
}

static void tx_space_null_port(void)
{
    (void)pl_serial_tx_space(NULL);
}

static void tx_idle_null_port(void)
{
    (void)pl_serial_tx_idle(NULL);
}

static void tx_idle_stopped(void)
{
    (void)pl_serial_configure(&port, &config_8n1);
    (void)pl_serial_tx_idle(&port);
}

static void caps_null_port(void)
{
    (void)pl_serial_caps(NULL);
}

static void callback_set_null_port(void)
{
    pl_serial_callback_set(NULL, 0u, NULL, NULL);
}

static void callback_set_running(void)
{
    (void)pl_serial_configure(&port, &config_8n1);
    (void)pl_serial_start(&port);
    pl_serial_callback_set(&port, 0u, NULL, NULL);
}

static void ignore_events(void *ctx, uint32_t events)
{
    (void)ctx;
    (void)events;
}

static void callback_set_no_events(void)
{
    pl_serial_callback_set(&port, 0u, ignore_events, NULL);
}

static void stats_null_port(void)
{
    pl_serial_stats_t stats;

    pl_serial_stats(NULL, &stats);
}

static void stats_null_stats(void)
{
    pl_serial_stats(&port, NULL);
}

static void fault_null_port(void)
{
    (void)pl_serial_fault(NULL);
}

static void count_null_port(void)
{
    pl_serial_backend_count(NULL, PL_SERIAL_COUNT_BREAK, 1u);
}

static void count_kind_out_of_range(void)
{
    pl_serial_backend_count(&port, PL_SERIAL_COUNTS, 1u);
}

static void notify_null_port(void)
{
    pl_serial_backend_notify(NULL, PL_SERIAL_EVENT_RX);
}

static void backend_fault_null_port(void)
{
    pl_serial_backend_fault(NULL);
}

static void lines_available_null_port(void)
{
    (void)pl_serial_lines_available(NULL);
}

static void lines_get_null_port(void)
{
    uint32_t lines;

    (void)pl_serial_lines_get(NULL, &lines);
}

static void lines_get_null_lines(void)
{
    (void)pl_serial_lines_get(&port, NULL);
}

static void lines_set_null_port(void)
{
    (void)pl_serial_lines_set(NULL, 0u, 0u);
}

static void start_after_line_error(void)
{
    fake.caps = PL_SERIAL_CAP_LINES;
    fake.lines_available = PL_SERIAL_LINE_DTR;
    fake.lines_result = PL_SERIAL_ERR_IO;
    (void)pl_serial_configure(&port, &config_8n1);
    (void)pl_serial_start(&port);
}

static void rs485_set_null_port(void)
{
    const pl_serial_rs485_t off = {.enabled = false};

    (void)pl_serial_rs485_set(NULL, &off);
}

static void rs485_set_null_config(void)
{
    (void)pl_serial_rs485_set(&port, NULL);
}

static void rs485_set_running(void)
{
    const pl_serial_rs485_t off = {.enabled = false};

    (void)pl_serial_configure(&port, &config_8n1);
    (void)pl_serial_start(&port);
    (void)pl_serial_rs485_set(&port, &off);
}

static void break_set_null_port(void)
{
    (void)pl_serial_break_set(NULL, true);
}

static void break_set_stopped(void)
{
    (void)pl_serial_break_set(&port, true);
}

static void rx_discard_null_port(void)
{
    pl_serial_rx_discard(NULL);
}

static void tx_discard_null_port(void)
{
    pl_serial_tx_discard(NULL);
}

static void tx_discard_stopped(void)
{
    (void)pl_serial_configure(&port, &config_8n1);
    pl_serial_tx_discard(&port);
}

static void tx_drop_null_port(void)
{
    pl_serial_backend_tx_clear(NULL);
}

static void stop_null_port(void)
{
    pl_serial_stop(NULL);
}

static void stop_stopped(void)
{
    pl_serial_stop(&port);
}

static void running_null_port(void)
{
    (void)pl_serial_running(NULL);
}

#define CASE(name) {#name, name}

static const struct {
    const char *name;
    void (*run)(void);
} cases[] = {
    CASE(init_null_port),
    CASE(init_null_backend),
    CASE(init_null_buffers),
    CASE(init_rx_size_6),
    CASE(init_tx_size_6),
    CASE(configure_null_port),
    CASE(configure_null_config),
    CASE(configure_running),
    CASE(configure_9_bits_rx_unaligned),
    CASE(configure_9_bits_tx_unaligned),
    CASE(configure_9_bits_rx_size_1),
    CASE(configure_9_bits_tx_size_1),
    CASE(start_null_port),
    CASE(start_unconfigured),
    CASE(start_after_unsupported_config),
    CASE(start_after_invalid_config),
    CASE(start_running),
    CASE(stop_null_port),
    CASE(stop_stopped),
    CASE(running_null_port),
    CASE(write_null_port),
    CASE(write_stopped),
    CASE(write_null_src),
    CASE(write_all_null_port),
    CASE(write_all_stopped),
    CASE(read_null_port),
    CASE(read_null_dst),
    CASE(rx_count_null_port),
    CASE(tx_space_null_port),
    CASE(tx_idle_null_port),
    CASE(tx_idle_stopped),
    CASE(caps_null_port),
    CASE(callback_set_null_port),
    CASE(callback_set_running),
    CASE(callback_set_no_events),
    CASE(stats_null_port),
    CASE(stats_null_stats),
    CASE(fault_null_port),
    CASE(count_null_port),
    CASE(count_kind_out_of_range),
    CASE(notify_null_port),
    CASE(backend_fault_null_port),
    CASE(lines_available_null_port),
    CASE(lines_get_null_port),
    CASE(lines_get_null_lines),
    CASE(lines_set_null_port),
    CASE(start_after_line_error),
    CASE(rs485_set_null_port),
    CASE(rs485_set_null_config),
    CASE(rs485_set_running),
    CASE(break_set_null_port),
    CASE(break_set_stopped),
    CASE(rx_discard_null_port),
    CASE(tx_discard_null_port),
    CASE(tx_discard_stopped),
    CASE(tx_drop_null_port),
};

int main(int argc, char **argv)
{
    pl_check_expect_assert();
    pl_serial_init(&port, &fake_backend, &fake, &buffers);
    for (size_t i = 0; argc == 2 && i < sizeof cases / sizeof cases[0]; ++i) {
        if (strcmp(argv[1], cases[i].name) == 0) {
            cases[i].run();
        }
    }
    return 1; /* unknown case or missing assertion */
}
