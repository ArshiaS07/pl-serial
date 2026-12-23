/**
 * @file  pl_serial.c
 * @brief Portable core of pl_serial: port state, configuration and ring access.
 */
#include "pl_serial.h"
#include "pl_serial_backend.h"

#include <assert.h>
#include <stdatomic.h>

/** Clears both rings. The port must be stopped. */
static void rings_reset(pl_serial_port_t *port)
{
    pl_ringbuf_init(&port->rx, port->buffers.rx, port->buffers.rx_size);
    pl_ringbuf_init(&port->tx, port->buffers.tx, port->buffers.tx_size);
}

void pl_serial_init(pl_serial_port_t *port, const pl_serial_backend_t *backend, void *backend_ctx,
                    const pl_serial_buffers_t *buffers)
{
    assert(port != NULL);
    assert(backend != NULL);
    assert(buffers != NULL);

    port->buffers = *buffers;
    port->backend = backend;
    port->backend_ctx = backend_ctx;
    port->char_size = 0u;
    port->lines_out = PL_SERIAL_LINE_OUTPUTS;
    port->flow_line = 0u;
    port->rs485_line = 0u;
    port->running = false;
    port->break_active = false;
    port->events = 0u;
    port->callback = NULL;
    port->callback_ctx = NULL;
    for (size_t i = 0; i < PL_SERIAL_COUNTS; ++i) {
        atomic_init(&port->counts[i], 0u);
    }
    atomic_init(&port->faulted, false);
    rings_reset(port);
}

/** Returns true if all values are in range. Enumerators are contiguous and start at 0. */
static bool config_valid(const pl_serial_config_t *config)
{
    return config->baud != 0u && config->data_bits >= 5u && config->data_bits <= 9u &&
           (unsigned)config->parity <= (unsigned)PL_SERIAL_PARITY_SPACE &&
           (unsigned)config->stop_bits <= (unsigned)PL_SERIAL_STOP_BITS_2 &&
           (unsigned)config->flow_tx <= (unsigned)PL_SERIAL_FLOW_XON_XOFF &&
           (unsigned)config->flow_rx <= (unsigned)PL_SERIAL_FLOW_XON_XOFF;
}

/** Returns true if the storage is aligned and large enough for uint16_t characters. */
static bool holds_uint16(const uint8_t *storage, size_t size)
{
    return size >= sizeof(uint16_t) && (uintptr_t)storage % _Alignof(uint16_t) == 0u;
}

/** Returns the output used to pause the peer, 0 if the method does not use one. */
static uint32_t flow_output(pl_serial_flow_t flow)
{
    switch (flow) {
    case PL_SERIAL_FLOW_RTS_CTS:
        return PL_SERIAL_LINE_RTS;
    case PL_SERIAL_FLOW_DTR_DSR:
        return PL_SERIAL_LINE_DTR;
    case PL_SERIAL_FLOW_NONE:
    case PL_SERIAL_FLOW_XON_XOFF:
    default:
        return 0u;
    }
}

/** Returns the outputs controlled by the port configuration. */
static uint32_t lines_driven(const pl_serial_port_t *port)
{
    return port->flow_line | port->rs485_line;
}

/** Applies the requested levels to all outputs controlled by the application. */
static pl_serial_status_t lines_apply(pl_serial_port_t *port)
{
    const uint32_t mask =
        pl_serial_lines_available(port) & PL_SERIAL_LINE_OUTPUTS & ~lines_driven(port);

    return mask == 0u ? PL_SERIAL_OK
                      : port->backend->lines_set(port->backend_ctx, mask, port->lines_out & mask);
}

pl_serial_status_t pl_serial_configure(pl_serial_port_t *port, const pl_serial_config_t *config)
{
    assert(port != NULL);
    assert(config != NULL);
    assert(!port->running);

    port->char_size = 0u;
    rings_reset(port);
    if (!config_valid(config)) {
        return PL_SERIAL_ERR_INVALID;
    }
    const uint32_t flow_line = flow_output(config->flow_rx);

    if ((flow_line & port->rs485_line) != 0u) {
        return PL_SERIAL_ERR_BUSY;
    }
    const uint8_t char_size = config->data_bits > 8u ? sizeof(uint16_t) : sizeof(uint8_t);

    const bool rings_fit =
        char_size == 1u || (holds_uint16(port->buffers.rx, port->buffers.rx_size) &&
                            holds_uint16(port->buffers.tx, port->buffers.tx_size));

    assert(rings_fit);
    (void)rings_fit; /* unused if NDEBUG is defined */

    pl_serial_status_t status = port->backend->configure(port->backend_ctx, config);

    if (status == PL_SERIAL_OK) {
        port->flow_line = flow_line;
        status = lines_apply(port);
    }
    if (status == PL_SERIAL_OK) {
        port->char_size = char_size;
    }
    return status;
}

pl_serial_status_t pl_serial_rs485_set(pl_serial_port_t *port, const pl_serial_rs485_t *rs485)
{
    assert(port != NULL);
    assert(rs485 != NULL);
    assert(!port->running);

    if ((pl_serial_caps(port) & PL_SERIAL_CAP_RS485) == 0u) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    const uint32_t line = rs485->enabled ? port->backend->rs485_line : 0u;

    if ((line & port->flow_line) != 0u) {
        return PL_SERIAL_ERR_BUSY;
    }
    const pl_serial_status_t status = port->backend->rs485_set(port->backend_ctx, rs485);

    port->rs485_line = status == PL_SERIAL_OK ? line : 0u;
    /* If RS-485 mode is off, the line is returned to the application. */
    const pl_serial_status_t lines_status = lines_apply(port);

    return status != PL_SERIAL_OK ? status : lines_status;
}

uint32_t pl_serial_caps(const pl_serial_port_t *port)
{
    assert(port != NULL);

    return port->backend->caps(port->backend_ctx);
}

void pl_serial_callback_set(pl_serial_port_t *port, uint32_t events, pl_serial_callback_t callback,
                            void *ctx)
{
    assert(port != NULL);
    assert(!port->running);
    assert(callback == NULL || events != 0u);

    port->events = callback != NULL ? events : 0u;
    port->callback = callback;
    port->callback_ctx = ctx;
}

pl_serial_status_t pl_serial_start(pl_serial_port_t *port)
{
    assert(port != NULL);
    assert(!port->running);
    assert(port->char_size != 0u);

    /* Relaxed: the backend context does not exist yet and is ordered by start(). */
    for (size_t i = 0; i < PL_SERIAL_COUNTS; ++i) {
        atomic_store_explicit(&port->counts[i], 0u, memory_order_relaxed);
    }
    atomic_store_explicit(&port->faulted, false, memory_order_relaxed);
    rings_reset(port);

    /* Set first: the callback may be called, and may read, before start() returns. */
    port->running = true;
    const pl_serial_status_t status = port->backend->start(port->backend_ctx, port);

    if (status != PL_SERIAL_OK) {
        port->running = false;
    }
    return status;
}

void pl_serial_stop(pl_serial_port_t *port)
{
    assert(port != NULL);
    assert(port->running);

    port->backend->stop(port->backend_ctx);
    port->running = false;
    port->break_active = false;
}

bool pl_serial_running(const pl_serial_port_t *port)
{
    assert(port != NULL);

    return port->running;
}

/** Converts a number of characters to bytes. */
static size_t to_bytes(const pl_serial_port_t *port, size_t count)
{
    return port->char_size == sizeof(uint16_t) ? count * sizeof(uint16_t) : count;
}

/** Converts a number of bytes to characters. */
static size_t to_chars(const pl_serial_port_t *port, size_t bytes)
{
    return port->char_size == sizeof(uint16_t) ? bytes / sizeof(uint16_t) : bytes;
}

/** Returns true if no characters can be queued: during a break, or because they are never sent. */
static bool tx_blocked(const pl_serial_port_t *port)
{
    return port->break_active || pl_serial_fault(port) != PL_SERIAL_OK;
}

size_t pl_serial_write(pl_serial_port_t *port, const void *src, size_t count)
{
    assert(port != NULL);
    assert(port->running);

    if (tx_blocked(port)) {
        return 0u;
    }
    /* Never splits a character: capacity and all transfers are multiples of the character size. */
    const size_t n = pl_ringbuf_write(&port->tx, src, to_bytes(port, count));

    if (n != 0u) {
        port->backend->tx_start(port->backend_ctx);
    }
    return to_chars(port, n);
}

bool pl_serial_write_all(pl_serial_port_t *port, const void *src, size_t count)
{
    assert(port != NULL);
    assert(port->running);

    if (count == 0u) {
        return true;
    }
    if (tx_blocked(port) || !pl_ringbuf_write_all(&port->tx, src, to_bytes(port, count))) {
        return false;
    }
    port->backend->tx_start(port->backend_ctx);
    return true;
}

/** Commits characters held by the hardware to the receive ring. */
static void rx_poll(pl_serial_port_t *port)
{
    if (port->running && port->backend->rx_poll != NULL) {
        port->backend->rx_poll(port->backend_ctx);
    }
}

/** Reports to the backend that characters were removed from the receive ring. */
static void rx_consumed(pl_serial_port_t *port)
{
    if (port->running && port->backend->rx_consumed != NULL) {
        port->backend->rx_consumed(port->backend_ctx);
    }
}

size_t pl_serial_read(pl_serial_port_t *port, void *dst, size_t count)
{
    assert(port != NULL);

    rx_poll(port);
    const size_t n = pl_ringbuf_read(&port->rx, dst, to_bytes(port, count));

    if (n != 0u) {
        rx_consumed(port);
    }
    return to_chars(port, n);
}

size_t pl_serial_rx_count(pl_serial_port_t *port)
{
    assert(port != NULL);

    rx_poll(port);
    return to_chars(port, pl_ringbuf_count(&port->rx));
}

size_t pl_serial_tx_space(const pl_serial_port_t *port)
{
    assert(port != NULL);

    return tx_blocked(port) ? 0u : to_chars(port, pl_ringbuf_space(&port->tx));
}

/** Discards the current contents of a ring. Consumer context only. */
static void drop(pl_ringbuf_t *rb)
{
    /* The count is sampled once, so a concurrent producer cannot prolong the loop. */
    size_t left = pl_ringbuf_count(rb);

    while (left != 0u) {
        const uint8_t *src = NULL;
        const size_t   run = pl_ringbuf_peek(rb, &src);
        const size_t   n = run < left ? run : left;

        pl_ringbuf_consume(rb, n);
        left -= n;
    }
}

void pl_serial_rx_discard(pl_serial_port_t *port)
{
    assert(port != NULL);

    if (port->running && port->backend->rx_discard != NULL) {
        port->backend->rx_discard(port->backend_ctx);
    }
    rx_poll(port);
    drop(&port->rx);
    rx_consumed(port);
}

void pl_serial_tx_discard(pl_serial_port_t *port)
{
    assert(port != NULL);
    assert(port->running);

    port->backend->tx_discard(port->backend_ctx);
    assert(pl_ringbuf_count(&port->tx) == 0u);
}

void pl_serial_backend_tx_clear(pl_serial_port_t *port)
{
    assert(port != NULL);

    drop(&port->tx);
}

bool pl_serial_tx_idle(const pl_serial_port_t *port)
{
    assert(port != NULL);
    assert(port->running);

    /* Only this context produces into the ring, so an empty ring remains empty here. */
    return pl_ringbuf_count(&port->tx) == 0u && port->backend->tx_idle(port->backend_ctx);
}

pl_serial_status_t pl_serial_break_set(pl_serial_port_t *port, bool on)
{
    assert(port != NULL);
    assert(port->running);

    if ((pl_serial_caps(port) & PL_SERIAL_CAP_BREAK) == 0u) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    if (on == port->break_active) {
        return PL_SERIAL_OK;
    }
    if (on && !pl_serial_tx_idle(port)) {
        return PL_SERIAL_ERR_BUSY;
    }
    const pl_serial_status_t status = port->backend->break_set(port->backend_ctx, on);

    if (status == PL_SERIAL_OK) {
        port->break_active = on;
    }
    return status;
}

void pl_serial_stats(const pl_serial_port_t *port, pl_serial_stats_t *stats)
{
    assert(port != NULL);
    assert(stats != NULL);

    /* Relaxed: ordered by the acquire load of the receive ring. */
    for (size_t i = 0; i < PL_SERIAL_COUNTS; ++i) {
        stats->count[i] = atomic_load_explicit(&port->counts[i], memory_order_relaxed);
    }
}

pl_serial_status_t pl_serial_fault(const pl_serial_port_t *port)
{
    assert(port != NULL);

    /* Pairs with the release store in pl_serial_backend_fault(), which publishes the error code. */
    return atomic_load_explicit(&port->faulted, memory_order_acquire) ? PL_SERIAL_ERR_IO
                                                                      : PL_SERIAL_OK;
}

uint32_t pl_serial_lines_available(const pl_serial_port_t *port)
{
    assert(port != NULL);

    return (pl_serial_caps(port) & PL_SERIAL_CAP_LINES) != 0u
               ? port->backend->lines_available(port->backend_ctx)
               : 0u;
}

pl_serial_status_t pl_serial_lines_get(pl_serial_port_t *port, uint32_t *lines)
{
    assert(port != NULL);
    assert(lines != NULL);

    return (pl_serial_caps(port) & PL_SERIAL_CAP_LINES) != 0u
               ? port->backend->lines_get(port->backend_ctx, lines)
               : PL_SERIAL_ERR_UNSUPPORTED;
}

pl_serial_status_t pl_serial_lines_set(pl_serial_port_t *port, uint32_t mask, uint32_t values)
{
    assert(port != NULL);

    if ((mask & ~PL_SERIAL_LINE_OUTPUTS) != 0u) {
        return PL_SERIAL_ERR_INVALID;
    }
    if ((mask & ~pl_serial_lines_available(port)) != 0u) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    if ((mask & lines_driven(port)) != 0u) {
        return PL_SERIAL_ERR_BUSY;
    }
    if (mask == 0u) {
        return PL_SERIAL_OK;
    }
    const pl_serial_status_t status =
        port->backend->lines_set(port->backend_ctx, mask, values & mask);

    if (status == PL_SERIAL_OK) {
        port->lines_out = (port->lines_out & ~mask) | (values & mask);
    }
    return status;
}

void pl_serial_backend_count(pl_serial_port_t *port, pl_serial_count_t kind, uint16_t n)
{
    assert(port != NULL);
    assert((unsigned)kind < (unsigned)PL_SERIAL_COUNTS);

    /* Single writer: no atomic read-modify-write required. */
    const uint16_t count = atomic_load_explicit(&port->counts[kind], memory_order_relaxed);

    atomic_store_explicit(&port->counts[kind], (uint16_t)(count + n), memory_order_relaxed);
}

void pl_serial_backend_notify(pl_serial_port_t *port, uint32_t events)
{
    assert(port != NULL);

    const uint32_t requested = events & port->events;

    if (requested != 0u) {
        port->callback(port->callback_ctx, requested);
    }
}

void pl_serial_backend_fault(pl_serial_port_t *port)
{
    assert(port != NULL);

    if (!atomic_load_explicit(&port->faulted, memory_order_relaxed)) {
        atomic_store_explicit(&port->faulted, true, memory_order_release);
        pl_serial_backend_notify(port, PL_SERIAL_EVENT_FAULT);
    }
}
