/**
 * @file  test_fake_backend.c
 * @brief Backend stub for the core tests.
 */
#include "test_fake_backend.h"

static uint32_t fake_caps(void *ctx)
{
    const fake_backend_t *fake = ctx;

    return fake->caps;
}

static pl_serial_status_t fake_configure(void *ctx, const pl_serial_config_t *config)
{
    fake_backend_t *fake = ctx;

    ++fake->configure_calls;
    fake->config = *config;
    return fake->configure_result;
}

static void fake_rx_poll(void *ctx)
{
    fake_backend_t *fake = ctx;

    (void)pl_ringbuf_write(&fake->port->rx, fake->held, fake->held_bytes);
    fake->held_bytes = 0u;
}

static pl_serial_status_t fake_start(void *ctx, pl_serial_port_t *port)
{
    fake_backend_t *fake = ctx;

    ++fake->start_calls;
    fake->port = port;
    if (fake->start_events != 0u) {
        fake_rx_poll(fake); /* no characters are added during the callback */
        pl_serial_backend_notify(port, fake->start_events);
    }
    return fake->start_result;
}

static void fake_stop(void *ctx)
{
    fake_backend_t *fake = ctx;

    ++fake->stop_calls;
}

static void fake_tx_start(void *ctx)
{
    fake_backend_t *fake = ctx;

    ++fake->tx_starts;
}

static bool fake_tx_idle(void *ctx)
{
    const fake_backend_t *fake = ctx;

    return !fake->in_flight;
}

static void fake_rx_consumed(void *ctx)
{
    fake_backend_t *fake = ctx;

    ++fake->rx_consumed;
    fake->rx_left = pl_ringbuf_count(&fake->port->rx);
}

static uint32_t fake_lines_available(void *ctx)
{
    const fake_backend_t *fake = ctx;

    return fake->lines_available;
}

static pl_serial_status_t fake_lines_get(void *ctx, uint32_t *lines)
{
    const fake_backend_t *fake = ctx;

    *lines = fake->lines;
    return fake->lines_result;
}

static pl_serial_status_t fake_lines_set(void *ctx, uint32_t mask, uint32_t values)
{
    fake_backend_t *fake = ctx;

    ++fake->lines_set_calls;
    fake->lines_mask = mask;
    if (fake->lines_result == PL_SERIAL_OK) {
        fake->lines = (fake->lines & ~mask) | values;
    }
    return fake->lines_result;
}

static pl_serial_status_t fake_rs485_set(void *ctx, const pl_serial_rs485_t *rs485)
{
    fake_backend_t *fake = ctx;

    ++fake->rs485_calls;
    fake->rs485 = *rs485;
    return fake->rs485_result;
}

static pl_serial_status_t fake_break_set(void *ctx, bool on)
{
    fake_backend_t *fake = ctx;

    ++fake->break_calls;
    if (fake->break_result == PL_SERIAL_OK) {
        fake->break_active = on;
    }
    return fake->break_result;
}

static void fake_tx_discard(void *ctx)
{
    fake_backend_t *fake = ctx;

    ++fake->tx_discards;
    pl_serial_backend_tx_clear(fake->port);
}

static void fake_rx_discard(void *ctx)
{
    fake_backend_t *fake = ctx;

    ++fake->rx_discards;
}

const pl_serial_backend_t fake_backend = {
    .caps = fake_caps,
    .configure = fake_configure,
    .start = fake_start,
    .stop = fake_stop,
    .tx_start = fake_tx_start,
    .tx_idle = fake_tx_idle,
    .rx_poll = fake_rx_poll,
    .rx_consumed = fake_rx_consumed,
    .lines_available = fake_lines_available,
    .lines_get = fake_lines_get,
    .lines_set = fake_lines_set,
    .rs485_set = fake_rs485_set,
    .rs485_line = PL_SERIAL_LINE_RTS,
    .break_set = fake_break_set,
    .tx_discard = fake_tx_discard,
    .rx_discard = fake_rx_discard,
};
