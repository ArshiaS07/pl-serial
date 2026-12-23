/**
 * @file  test_pl_serial.c
 * @brief Core tests with a backend stub.
 */
#include "pl_check.h"
#include "pl_serial.h"
#include "test_fake_backend.h"

enum { RX_SIZE = 16, TX_SIZE = 8 };

/* Port with backend stub and ring storage. */
typedef struct {
    fake_backend_t   fake;
    pl_serial_port_t port;
    uint16_t         rx[RX_SIZE / sizeof(uint16_t)]; /* aligned for 9-bit characters */
    uint16_t         tx[TX_SIZE / sizeof(uint16_t)];
} fixture_t;

static const pl_serial_config_t config_8n1 = {.baud = 115200u, .data_bits = 8u};

/* Initializes a port without configuration. */
static void set_up_unconfigured(fixture_t *f)
{
    const pl_serial_buffers_t buffers = {
        .rx = (uint8_t *)f->rx,
        .rx_size = sizeof f->rx,
        .tx = (uint8_t *)f->tx,
        .tx_size = sizeof f->tx,
    };

    memset(&f->fake, 0, sizeof f->fake);
    memset(&f->port, 0xA5, sizeof f->port); /* all fields must be initialized */
    pl_serial_init(&f->port, &fake_backend, &f->fake, &buffers);
}

static void set_up(fixture_t *f)
{
    set_up_unconfigured(f);
    PL_CHECK_EQ(pl_serial_configure(&f->port, &config_8n1), PL_SERIAL_OK);
}

/* Initializes, configures and starts a port. */
static void set_up_running(fixture_t *f, uint8_t data_bits)
{
    pl_serial_config_t c = config_8n1;

    c.data_bits = data_bits;
    set_up_unconfigured(f);
    PL_CHECK_EQ(pl_serial_configure(&f->port, &c), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_start(&f->port), PL_SERIAL_OK);
}

static void test_init(void)
{
    fixture_t f;
    set_up_unconfigured(&f);

    PL_CHECK(!pl_serial_running(&f.port));
    PL_CHECK_EQ(f.fake.configure_calls, 0);
    PL_CHECK_EQ(f.fake.start_calls, 0);
    PL_CHECK_EQ(pl_ringbuf_capacity(&f.port.rx), RX_SIZE);
    PL_CHECK_EQ(pl_ringbuf_capacity(&f.port.tx), TX_SIZE);
    PL_CHECK(pl_ringbuf_put(&f.port.rx, 0x11u));
    PL_CHECK(pl_ringbuf_put(&f.port.tx, 0x22u));
    PL_CHECK_EQ(*(const uint8_t *)f.rx, 0x11);
    PL_CHECK_EQ(*(const uint8_t *)f.tx, 0x22);
}

static void test_start_stop(void)
{
    fixture_t f;
    set_up(&f);

    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    PL_CHECK(pl_serial_running(&f.port));
    PL_CHECK_EQ(f.fake.start_calls, 1);
    PL_CHECK(f.fake.port == &f.port);

    pl_serial_stop(&f.port);
    PL_CHECK(!pl_serial_running(&f.port));
    PL_CHECK_EQ(f.fake.stop_calls, 1);
}

static void test_start_failure(void)
{
    fixture_t f;
    set_up(&f);

    f.fake.start_result = PL_SERIAL_ERR_IO;
    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_ERR_IO);
    PL_CHECK(!pl_serial_running(&f.port));

    f.fake.start_result = PL_SERIAL_OK;
    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    PL_CHECK(pl_serial_running(&f.port));
}

static void test_start_clears_rings(void)
{
    fixture_t f;
    set_up(&f);

    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    PL_CHECK(pl_ringbuf_put(&f.port.rx, 1u));
    PL_CHECK(pl_ringbuf_put(&f.port.tx, 2u));
    pl_serial_stop(&f.port);
    PL_CHECK_EQ(pl_ringbuf_count(&f.port.rx), 1); /* readable after stop */

    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_ringbuf_count(&f.port.rx), 0);
    PL_CHECK_EQ(pl_ringbuf_count(&f.port.tx), 0);
}

/* Returns true if the configuration is accepted and passed to the backend unchanged. */
static bool config_accepted(const pl_serial_config_t *c)
{
    fixture_t f;
    set_up_unconfigured(&f);

    return pl_serial_configure(&f.port, c) == PL_SERIAL_OK && f.fake.configure_calls == 1u &&
           f.fake.config.baud == c->baud && f.fake.config.data_bits == c->data_bits &&
           f.fake.config.parity == c->parity && f.fake.config.stop_bits == c->stop_bits &&
           f.fake.config.flow_tx == c->flow_tx && f.fake.config.flow_rx == c->flow_rx;
}

/* Returns true if the configuration is rejected without calling the backend. */
static bool config_rejected(const pl_serial_config_t *c)
{
    fixture_t f;
    set_up_unconfigured(&f);

    return pl_serial_configure(&f.port, c) == PL_SERIAL_ERR_INVALID && f.fake.configure_calls == 0u;
}

static void test_configure_ranges(void)
{
    pl_serial_config_t c = config_8n1;

    c.baud = 1u;
    PL_CHECK(config_accepted(&c));
    c.baud = UINT32_MAX;
    PL_CHECK(config_accepted(&c));
    c.baud = 0u;
    PL_CHECK(config_rejected(&c));

    for (unsigned bits = 0u; bits <= UINT8_MAX; ++bits) {
        c = config_8n1;
        c.data_bits = (uint8_t)bits;
        PL_CHECK(bits >= 5u && bits <= 9u ? config_accepted(&c) : config_rejected(&c));
    }
    /* 7 is representable by all enumeration types tested here (C11 6.7.2.2). */
    for (int v = 0; v <= 7; ++v) {
        c = config_8n1;
        c.parity = (pl_serial_parity_t)v;
        PL_CHECK(v <= PL_SERIAL_PARITY_SPACE ? config_accepted(&c) : config_rejected(&c));
        c = config_8n1;
        c.stop_bits = (pl_serial_stop_bits_t)v;
        PL_CHECK(v <= PL_SERIAL_STOP_BITS_2 ? config_accepted(&c) : config_rejected(&c));
        c = config_8n1;
        c.flow_tx = (pl_serial_flow_t)v;
        PL_CHECK(v <= PL_SERIAL_FLOW_XON_XOFF ? config_accepted(&c) : config_rejected(&c));
        c = config_8n1;
        c.flow_rx = (pl_serial_flow_t)v;
        PL_CHECK(v <= PL_SERIAL_FLOW_XON_XOFF ? config_accepted(&c) : config_rejected(&c));
    }
}

static void test_configure_8_bit_storage(void)
{
    static uint16_t           storage[2];
    const pl_serial_buffers_t buffers = {
        .rx = (uint8_t *)storage + 1, /* not aligned to uint16_t */
        .rx_size = 1u,
        .tx = (uint8_t *)storage + 3,
        .tx_size = 1u,
    };
    fixture_t f;
    set_up_unconfigured(&f);
    pl_serial_init(&f.port, &fake_backend, &f.fake, &buffers);

    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_OK);
}

static void test_configure_unsupported(void)
{
    fixture_t f;
    set_up_unconfigured(&f);

    f.fake.configure_result = PL_SERIAL_ERR_UNSUPPORTED;
    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_ERR_UNSUPPORTED);
    f.fake.configure_result = PL_SERIAL_ERR_IO;
    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_ERR_IO);

    f.fake.configure_result = PL_SERIAL_OK;
    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
}

static void test_restart_keeps_configuration(void)
{
    fixture_t f;
    set_up(&f);

    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    pl_serial_stop(&f.port);
    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.configure_calls, 1);
}

static void test_configure_clears_rings(void)
{
    fixture_t f;
    set_up(&f);

    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    PL_CHECK(pl_ringbuf_put(&f.port.rx, 1u));
    PL_CHECK(pl_ringbuf_put(&f.port.tx, 2u));
    pl_serial_stop(&f.port);
    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_ringbuf_count(&f.port.rx), 0);
    PL_CHECK_EQ(pl_ringbuf_count(&f.port.tx), 0);
}

static void test_write(void)
{
    static const uint8_t data[TX_SIZE + 2] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    uint8_t              sent[TX_SIZE];
    fixture_t            f;
    set_up_running(&f, 8u);

    PL_CHECK_EQ(pl_serial_tx_space(&f.port), TX_SIZE);
    PL_CHECK_EQ(pl_serial_write(&f.port, data, 3u), 3);
    PL_CHECK_EQ(pl_serial_tx_space(&f.port), TX_SIZE - 3);
    PL_CHECK_EQ(f.fake.tx_starts, 1);
    PL_CHECK_EQ(pl_serial_write(&f.port, data + 3, sizeof data - 3u), TX_SIZE - 3);
    PL_CHECK_EQ(f.fake.tx_starts, 2);

    /* No call of the backend if nothing was queued. */
    PL_CHECK_EQ(pl_serial_write(&f.port, data, 1u), 0);
    PL_CHECK_EQ(pl_serial_write(&f.port, NULL, 0u), 0);
    PL_CHECK_EQ(f.fake.tx_starts, 2);

    PL_CHECK_EQ(pl_ringbuf_read(&f.port.tx, sent, sizeof sent), TX_SIZE);
    PL_CHECK_MEM_EQ(sent, data, sizeof sent);
}

static void test_write_all(void)
{
    static const uint8_t data[TX_SIZE + 1] = {1, 2, 3, 4, 5, 6, 7, 8, 9};
    fixture_t            f;
    set_up_running(&f, 8u);

    PL_CHECK(!pl_serial_write_all(&f.port, data, sizeof data));
    PL_CHECK(pl_serial_write_all(&f.port, NULL, 0u));
    PL_CHECK_EQ(f.fake.tx_starts, 0);
    PL_CHECK_EQ(pl_ringbuf_count(&f.port.tx), 0);

    PL_CHECK(pl_serial_write_all(&f.port, data, TX_SIZE));
    PL_CHECK_EQ(f.fake.tx_starts, 1);
    PL_CHECK_EQ(pl_ringbuf_count(&f.port.tx), TX_SIZE);
}

static void test_read(void)
{
    static const uint8_t received[] = {1, 2, 3, 4, 5};
    uint8_t              out[8] = {0};
    fixture_t            f;
    set_up_running(&f, 8u);

    PL_CHECK_EQ(pl_serial_rx_count(&f.port), 0);
    PL_CHECK_EQ(pl_serial_read(&f.port, out, sizeof out), 0);
    PL_CHECK(pl_ringbuf_write_all(&f.port.rx, received, sizeof received));
    PL_CHECK_EQ(pl_serial_rx_count(&f.port), 5);
    PL_CHECK_EQ(pl_serial_read(&f.port, out, 2u), 2);
    PL_CHECK_MEM_EQ(out, received, 2u);

    pl_serial_stop(&f.port);
    PL_CHECK_EQ(pl_serial_rx_count(&f.port), 3);
    PL_CHECK_EQ(pl_serial_read(&f.port, out, sizeof out), 3);
    PL_CHECK_MEM_EQ(out, received + 2, 3u);
}

/* Characters held by the hardware are included while the port is running. */
static void test_rx_poll(void)
{
    uint8_t   out[4] = {0};
    fixture_t f;
    set_up_running(&f, 8u);

    f.fake.held[0] = 0x4242u;
    f.fake.held_bytes = 2u;
    PL_CHECK_EQ(pl_serial_rx_count(&f.port), 2);
    f.fake.held_bytes = 1u;
    PL_CHECK_EQ(pl_serial_read(&f.port, out, sizeof out), 3);
    PL_CHECK_EQ(out[2], 0x42);

    pl_serial_stop(&f.port);
    f.fake.held_bytes = 1u;
    PL_CHECK_EQ(pl_serial_rx_count(&f.port), 0);
    PL_CHECK_EQ(pl_serial_read(&f.port, out, sizeof out), 0);
}

/* The backend is informed after characters have been removed from the ring of a running port. */
static void test_rx_consumed(void)
{
    static const uint8_t received[] = {1, 2, 3, 4, 5};
    uint8_t              out[8] = {0};
    fixture_t            f;
    set_up_running(&f, 8u);

    PL_CHECK_EQ(pl_serial_read(&f.port, out, sizeof out), 0);
    PL_CHECK_EQ(f.fake.rx_consumed, 0);
    PL_CHECK(pl_ringbuf_write_all(&f.port.rx, received, sizeof received));
    PL_CHECK_EQ(pl_serial_rx_count(&f.port), 5);
    PL_CHECK_EQ(f.fake.rx_consumed, 0);
    PL_CHECK_EQ(pl_serial_read(&f.port, out, 2u), 2);
    PL_CHECK_EQ(f.fake.rx_consumed, 1);
    PL_CHECK_EQ(f.fake.rx_left, 3);
    pl_serial_rx_discard(&f.port);
    PL_CHECK_EQ(f.fake.rx_consumed, 2);
    PL_CHECK_EQ(f.fake.rx_left, 0);

    PL_CHECK(pl_ringbuf_write_all(&f.port.rx, received, sizeof received));
    pl_serial_stop(&f.port);
    PL_CHECK_EQ(pl_serial_read(&f.port, out, 2u), 2);
    pl_serial_rx_discard(&f.port);
    PL_CHECK_EQ(f.fake.rx_consumed, 2);
}

typedef struct {
    pl_serial_port_t  *port;
    uint8_t            data[8];
    size_t             count; /* result of pl_serial_rx_count() */
    size_t             read;
    pl_serial_status_t fault;
    pl_serial_stats_t  stats;
} callback_read_t;

static void read_in_callback(void *ctx, uint32_t events)
{
    callback_read_t *r = ctx;

    (void)events;
    r->count = pl_serial_rx_count(r->port);
    r->read = pl_serial_read(r->port, r->data, sizeof r->data);
    r->fault = pl_serial_fault(r->port);
    pl_serial_stats(r->port, &r->stats);
}

/* The callback reads, also if characters are received before the start of the port is complete. */
static void test_read_in_callback(void)
{
    callback_read_t r = {0};
    fixture_t       f;
    set_up(&f);

    r.port = &f.port;
    pl_serial_callback_set(&f.port, PL_SERIAL_EVENT_RX | PL_SERIAL_EVENT_FAULT, read_in_callback,
                           &r);
    f.fake.held[0] = 0x4342u;
    f.fake.held_bytes = 2u;
    f.fake.start_events = PL_SERIAL_EVENT_RX;
    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    PL_CHECK_EQ(r.count, 2);
    PL_CHECK_EQ(r.read, 2);
    PL_CHECK_EQ(r.data[0], 0x42);
    PL_CHECK_EQ(r.data[1], 0x43);
    PL_CHECK_EQ(f.fake.rx_consumed, 1);

    PL_CHECK(pl_ringbuf_put(&f.port.rx, 7u));
    pl_serial_backend_count(&f.port, PL_SERIAL_COUNT_OVERRUN, 1u);
    pl_serial_backend_fault(&f.port);
    PL_CHECK_EQ(r.read, 1);
    PL_CHECK_EQ(r.data[0], 7);
    PL_CHECK_EQ(r.fault, PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(r.stats.count[PL_SERIAL_COUNT_OVERRUN], 1);

    /* A start that fails after an event. */
    pl_serial_stop(&f.port);
    f.fake.start_result = PL_SERIAL_ERR_IO;
    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_ERR_IO);
    PL_CHECK(!pl_serial_running(&f.port));
}

/* Functions that are not applicable to a backend. */
static void test_rx_functions_null(void)
{
    pl_serial_backend_t minimal = fake_backend;
    uint8_t             byte = 0u;
    fixture_t           f;
    set_up(&f);

    minimal.rx_poll = NULL;
    minimal.rx_consumed = NULL;
    minimal.rx_discard = NULL;
    f.port.backend = &minimal;
    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_rx_count(&f.port), 0);
    PL_CHECK(pl_ringbuf_put(&f.port.rx, 7u));
    PL_CHECK_EQ(pl_serial_read(&f.port, &byte, 1u), 1);
    PL_CHECK_EQ(byte, 7);
    pl_serial_rx_discard(&f.port);
}

static void test_9_bit_characters(void)
{
    static const uint16_t data[] = {0x1FFu, 0x100u, 0x0FFu, 0x001u, 0x155u};
    uint16_t              out[RX_SIZE / 2] = {0};
    fixture_t             f;
    set_up_running(&f, 9u);

    PL_CHECK_EQ(pl_serial_tx_space(&f.port), TX_SIZE / 2);
    PL_CHECK(!pl_serial_write_all(&f.port, data, 5u));
    PL_CHECK(pl_serial_write_all(&f.port, data, 3u));
    PL_CHECK_EQ(pl_serial_tx_space(&f.port), 1);
    PL_CHECK_EQ(pl_serial_write(&f.port, data + 3, 2u), 1);
    PL_CHECK_MEM_EQ(f.tx, data, sizeof f.tx);

    PL_CHECK(pl_ringbuf_write_all(&f.port.rx, data, sizeof data));
    PL_CHECK_EQ(pl_serial_rx_count(&f.port), 5);
    PL_CHECK_EQ(pl_serial_read(&f.port, out, 2u), 2);
    PL_CHECK_EQ(pl_serial_read(&f.port, out + 2, RX_SIZE / 2 - 2), 3);
    PL_CHECK_MEM_EQ(out, data, sizeof data);
}

static void test_tx_idle(void)
{
    fixture_t f;
    set_up_running(&f, 8u);

    PL_CHECK(pl_serial_tx_idle(&f.port));
    PL_CHECK_EQ(pl_serial_write(&f.port, "a", 1u), 1);
    PL_CHECK(!pl_serial_tx_idle(&f.port));
    f.fake.in_flight = true;
    PL_CHECK(!pl_serial_tx_idle(&f.port));
    pl_ringbuf_consume(&f.port.tx, 1u);
    PL_CHECK(!pl_serial_tx_idle(&f.port));
    f.fake.in_flight = false;
    PL_CHECK(pl_serial_tx_idle(&f.port));
}

static void test_caps(void)
{
    fixture_t f;
    set_up_unconfigured(&f);

    PL_CHECK_EQ(pl_serial_caps(&f.port), 0);
    f.fake.caps = PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_RX_IDLE;
    PL_CHECK_EQ(pl_serial_caps(&f.port), PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_RX_IDLE);
}

static void test_error_counters(void)
{
    pl_serial_stats_t before;
    pl_serial_stats_t after;
    fixture_t         f;
    set_up_running(&f, 8u);

    pl_serial_stats(&f.port, &before);
    for (int kind = 0; kind < PL_SERIAL_COUNTS; ++kind) {
        PL_CHECK_EQ(before.count[kind], 0);
        pl_serial_backend_count(&f.port, (pl_serial_count_t)kind, (uint16_t)(kind + 1));
        pl_serial_backend_count(&f.port, (pl_serial_count_t)kind, 10u);
    }
    pl_serial_stats(&f.port, &after);
    for (int kind = 0; kind < PL_SERIAL_COUNTS; ++kind) {
        PL_CHECK_EQ(after.count[kind], kind + 11);
    }

    pl_serial_backend_count(&f.port, PL_SERIAL_COUNT_OVERRUN, UINT16_MAX);
    pl_serial_stats(&f.port, &before);
    PL_CHECK_EQ(
        (uint16_t)(before.count[PL_SERIAL_COUNT_OVERRUN] - after.count[PL_SERIAL_COUNT_OVERRUN]),
        UINT16_MAX);
}

/* Record of notification callbacks. */
typedef struct {
    unsigned calls;
    uint32_t events;
} event_record_t;

static void record_events(void *ctx, uint32_t events)
{
    event_record_t *record = ctx;

    ++record->calls;
    record->events = events;
}

static void test_notify(void)
{
    event_record_t record = {0};
    fixture_t      f;
    set_up(&f);

    pl_serial_backend_notify(&f.port, PL_SERIAL_EVENT_RX); /* no callback set */
    pl_serial_callback_set(&f.port, PL_SERIAL_EVENT_RX | PL_SERIAL_EVENT_RX_IDLE, record_events,
                           &record);
    pl_serial_backend_notify(&f.port, PL_SERIAL_EVENT_RX | PL_SERIAL_EVENT_RX_IDLE);
    PL_CHECK_EQ(record.calls, 1);
    PL_CHECK_EQ(record.events, PL_SERIAL_EVENT_RX | PL_SERIAL_EVENT_RX_IDLE);

    /* Events that were not requested */
    pl_serial_backend_notify(&f.port, PL_SERIAL_EVENT_RX | PL_SERIAL_EVENT_ERROR);
    PL_CHECK_EQ(record.calls, 2);
    PL_CHECK_EQ(record.events, PL_SERIAL_EVENT_RX);
    pl_serial_backend_notify(&f.port, PL_SERIAL_EVENT_LINES);
    PL_CHECK_EQ(record.calls, 2);

    pl_serial_callback_set(&f.port, PL_SERIAL_EVENT_RX, NULL, NULL);
    pl_serial_backend_notify(&f.port, PL_SERIAL_EVENT_RX);
    PL_CHECK_EQ(record.calls, 2);
}

static void test_fault(void)
{
    event_record_t record = {0};
    uint8_t        byte = 0u;
    fixture_t      f;
    set_up(&f);

    pl_serial_callback_set(&f.port, PL_SERIAL_EVENT_FAULT, record_events, &record);
    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_fault(&f.port), PL_SERIAL_OK);
    PL_CHECK(pl_ringbuf_put(&f.port.rx, 7u));

    pl_serial_backend_fault(&f.port);
    pl_serial_backend_fault(&f.port);
    PL_CHECK_EQ(record.calls, 1);
    PL_CHECK_EQ(record.events, PL_SERIAL_EVENT_FAULT);
    PL_CHECK_EQ(pl_serial_fault(&f.port), PL_SERIAL_ERR_IO);

    /* Received characters remain readable. */
    PL_CHECK(pl_serial_running(&f.port));
    PL_CHECK_EQ(pl_serial_read(&f.port, &byte, 1u), 1);
    PL_CHECK_EQ(byte, 7);
    /* No characters are accepted that cannot be transmitted. */
    PL_CHECK_EQ(pl_serial_write(&f.port, "a", 1u), 0);
    PL_CHECK(!pl_serial_write_all(&f.port, "a", 1u));
    PL_CHECK_EQ(pl_serial_tx_space(&f.port), 0);
    PL_CHECK_EQ(pl_ringbuf_count(&f.port.tx), 0);

    pl_serial_stop(&f.port);
    PL_CHECK_EQ(pl_serial_fault(&f.port), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_fault(&f.port), PL_SERIAL_OK);
}

static void test_start_clears_counters(void)
{
    pl_serial_stats_t stats;
    fixture_t         f;
    set_up_running(&f, 8u);

    pl_serial_backend_count(&f.port, PL_SERIAL_COUNT_BREAK, 3u);
    pl_serial_stop(&f.port);
    pl_serial_stats(&f.port, &stats);
    PL_CHECK_EQ(stats.count[PL_SERIAL_COUNT_BREAK], 3); /* readable after stop */
    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    pl_serial_stats(&f.port, &stats);
    PL_CHECK_EQ(stats.count[PL_SERIAL_COUNT_BREAK], 0);
}

#define DTR     PL_SERIAL_LINE_DTR
#define RTS     PL_SERIAL_LINE_RTS
#define DTR_RTS PL_SERIAL_LINE_OUTPUTS

/* Initializes a port with the given modem lines. */
static void set_up_lines(fixture_t *f, uint32_t available)
{
    set_up_unconfigured(f);
    f->fake.caps = PL_SERIAL_CAP_LINES;
    f->fake.lines_available = available;
}

/* Configures 8N1 with the given flow control. */
static pl_serial_status_t configure_flow(fixture_t *f, pl_serial_flow_t rx, pl_serial_flow_t tx)
{
    pl_serial_config_t c = config_8n1;

    c.flow_rx = rx;
    c.flow_tx = tx;
    return pl_serial_configure(&f->port, &c);
}

static void test_lines_unsupported(void)
{
    uint32_t  lines = 0u;
    fixture_t f;
    set_up(&f);

    f.fake.lines_available = DTR_RTS; /* ignored without PL_SERIAL_CAP_LINES */
    PL_CHECK_EQ(pl_serial_lines_available(&f.port), 0);
    PL_CHECK_EQ(pl_serial_lines_get(&f.port, &lines), PL_SERIAL_ERR_UNSUPPORTED);
    PL_CHECK_EQ(pl_serial_lines_set(&f.port, RTS, RTS), PL_SERIAL_ERR_UNSUPPORTED);
    PL_CHECK_EQ(f.fake.lines_set_calls, 0);
}

static void test_lines_get_set(void)
{
    uint32_t  lines = 0u;
    fixture_t f;
    set_up_lines(&f, RTS | PL_SERIAL_LINE_CTS | PL_SERIAL_LINE_RI); /* no DTR */

    PL_CHECK_EQ(pl_serial_lines_available(&f.port), RTS | PL_SERIAL_LINE_CTS | PL_SERIAL_LINE_RI);
    f.fake.lines = PL_SERIAL_LINE_RI;
    PL_CHECK_EQ(pl_serial_lines_get(&f.port, &lines), PL_SERIAL_OK);
    PL_CHECK_EQ(lines, PL_SERIAL_LINE_RI);

    PL_CHECK_EQ(pl_serial_lines_set(&f.port, RTS, DTR_RTS), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.lines, PL_SERIAL_LINE_RI | RTS); /* limited to mask */
    PL_CHECK_EQ(pl_serial_lines_set(&f.port, DTR_RTS, DTR_RTS), PL_SERIAL_ERR_UNSUPPORTED);
    PL_CHECK_EQ(pl_serial_lines_set(&f.port, PL_SERIAL_LINE_CTS, 0u), PL_SERIAL_ERR_INVALID);
    PL_CHECK_EQ(pl_serial_lines_set(&f.port, 1u << 9, 0u), PL_SERIAL_ERR_INVALID);
    PL_CHECK_EQ(pl_serial_lines_set(&f.port, 0u, DTR_RTS), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.lines_set_calls, 1);

    f.fake.lines_result = PL_SERIAL_ERR_IO;
    PL_CHECK_EQ(pl_serial_lines_get(&f.port, &lines), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(pl_serial_lines_set(&f.port, RTS, 0u), PL_SERIAL_ERR_IO);
}

/* Only flow_rx controls an output. */
static void test_lines_flow_control(void)
{
    static const struct {
        pl_serial_flow_t rx;
        pl_serial_flow_t tx;
        uint32_t         driven;
    } cases[] = {
        {PL_SERIAL_FLOW_NONE, PL_SERIAL_FLOW_NONE, 0u},
        {PL_SERIAL_FLOW_NONE, PL_SERIAL_FLOW_RTS_CTS, 0u},
        {PL_SERIAL_FLOW_NONE, PL_SERIAL_FLOW_DTR_DSR, 0u},
        {PL_SERIAL_FLOW_RTS_CTS, PL_SERIAL_FLOW_NONE, PL_SERIAL_LINE_RTS},
        {PL_SERIAL_FLOW_DTR_DSR, PL_SERIAL_FLOW_RTS_CTS, PL_SERIAL_LINE_DTR},
        {PL_SERIAL_FLOW_XON_XOFF, PL_SERIAL_FLOW_XON_XOFF, 0u},
    };

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        const uint32_t driven = cases[i].driven;
        fixture_t      f;
        set_up_lines(&f, DTR_RTS);

        PL_CHECK_EQ(configure_flow(&f, cases[i].rx, cases[i].tx), PL_SERIAL_OK);
        PL_CHECK_EQ(f.fake.lines_mask, DTR_RTS & ~driven);
        PL_CHECK_EQ(pl_serial_lines_set(&f.port, DTR, DTR),
                    driven == DTR ? PL_SERIAL_ERR_BUSY : PL_SERIAL_OK);
        PL_CHECK_EQ(pl_serial_lines_set(&f.port, RTS, RTS),
                    driven == RTS ? PL_SERIAL_ERR_BUSY : PL_SERIAL_OK);
        PL_CHECK_EQ(pl_serial_lines_set(&f.port, DTR_RTS, DTR_RTS),
                    driven != 0u ? PL_SERIAL_ERR_BUSY : PL_SERIAL_OK);
    }
}

static void test_lines_keep_level(void)
{
    fixture_t f;
    set_up_lines(&f, DTR_RTS);

    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.lines, DTR_RTS); /* default level */

    PL_CHECK_EQ(pl_serial_lines_set(&f.port, RTS, 0u), PL_SERIAL_OK);
    f.fake.lines = 0u; /* level lost in the platform */
    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.lines, DTR);

    /* RTS returns to the level set by the application. */
    PL_CHECK_EQ(configure_flow(&f, PL_SERIAL_FLOW_RTS_CTS, PL_SERIAL_FLOW_RTS_CTS), PL_SERIAL_OK);
    f.fake.lines = DTR_RTS;
    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.lines, DTR);

    /* A failed call does not change the stored level. */
    f.fake.lines_result = PL_SERIAL_ERR_IO;
    PL_CHECK_EQ(pl_serial_lines_set(&f.port, DTR, 0u), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_ERR_IO);
    f.fake.lines_result = PL_SERIAL_OK;
    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.lines, DTR);
}

static void test_lines_set_before_configure(void)
{
    fixture_t f;
    set_up_lines(&f, DTR_RTS);

    PL_CHECK_EQ(pl_serial_lines_set(&f.port, DTR, 0u), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.lines, RTS);
}

static const pl_serial_rs485_t rs485_on = {
    .enabled = true,
    .active_low = true,
    .receive_own = true,
    .delay_before_us = 100u,
    .delay_after_us = 200u,
};
static const pl_serial_rs485_t rs485_off = {.enabled = false};

/* Initializes a configured port with RTS as RS-485 driver enable. */
static void set_up_rs485(fixture_t *f)
{
    set_up_lines(f, DTR_RTS);
    f->fake.caps |= PL_SERIAL_CAP_RS485;
    PL_CHECK_EQ(pl_serial_configure(&f->port, &config_8n1), PL_SERIAL_OK);
}

static void test_rs485_set(void)
{
    fixture_t f;
    set_up(&f);

    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_on), PL_SERIAL_ERR_UNSUPPORTED);
    PL_CHECK_EQ(f.fake.rs485_calls, 0);

    f.fake.caps = PL_SERIAL_CAP_RS485;
    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_on), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.rs485_calls, 1);
    PL_CHECK(f.fake.rs485.enabled && f.fake.rs485.active_low && f.fake.rs485.receive_own);
    PL_CHECK_EQ(f.fake.rs485.delay_before_us, 100);
    PL_CHECK_EQ(f.fake.rs485.delay_after_us, 200);
    f.fake.rs485_result = PL_SERIAL_ERR_UNSUPPORTED;
    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_on), PL_SERIAL_ERR_UNSUPPORTED);
}

static void test_rs485_line_control(void)
{
    fixture_t f;
    set_up_rs485(&f);

    PL_CHECK_EQ(pl_serial_lines_set(&f.port, RTS, 0u), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_on), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.lines_mask, DTR);
    PL_CHECK_EQ(pl_serial_lines_set(&f.port, RTS, RTS), PL_SERIAL_ERR_BUSY);
    PL_CHECK_EQ(pl_serial_configure(&f.port, &config_8n1), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.lines_mask, DTR);

    f.fake.lines = DTR_RTS;
    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_off), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.lines, DTR);
    PL_CHECK_EQ(pl_serial_lines_set(&f.port, RTS, RTS), PL_SERIAL_OK);

    /* A rejected configuration disables RS-485. */
    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_on), PL_SERIAL_OK);
    f.fake.rs485_result = PL_SERIAL_ERR_UNSUPPORTED;
    f.fake.lines = 0u;
    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_on), PL_SERIAL_ERR_UNSUPPORTED);
    PL_CHECK_EQ(f.fake.lines, DTR_RTS);

    f.fake.rs485_result = PL_SERIAL_OK;
    f.fake.lines_result = PL_SERIAL_ERR_IO;
    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_off), PL_SERIAL_ERR_IO);
}

static void test_rs485_flow_control_conflict(void)
{
    fixture_t f;
    set_up_rs485(&f);

    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_on), PL_SERIAL_OK);
    PL_CHECK_EQ(configure_flow(&f, PL_SERIAL_FLOW_RTS_CTS, PL_SERIAL_FLOW_NONE),
                PL_SERIAL_ERR_BUSY);
    PL_CHECK_EQ(f.fake.configure_calls, 1);
    PL_CHECK_EQ(configure_flow(&f, PL_SERIAL_FLOW_DTR_DSR, PL_SERIAL_FLOW_RTS_CTS), PL_SERIAL_OK);

    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_off), PL_SERIAL_OK);
    PL_CHECK_EQ(configure_flow(&f, PL_SERIAL_FLOW_RTS_CTS, PL_SERIAL_FLOW_NONE), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_on), PL_SERIAL_ERR_BUSY);
    PL_CHECK_EQ(f.fake.rs485_calls, 2);
    PL_CHECK_EQ(pl_serial_rs485_set(&f.port, &rs485_off), PL_SERIAL_OK);
}

static void test_break(void)
{
    fixture_t f;
    set_up_running(&f, 8u);

    PL_CHECK_EQ(pl_serial_break_set(&f.port, true), PL_SERIAL_ERR_UNSUPPORTED);
    f.fake.caps = PL_SERIAL_CAP_BREAK;
    f.fake.in_flight = true;
    PL_CHECK_EQ(pl_serial_break_set(&f.port, true), PL_SERIAL_ERR_BUSY);
    f.fake.in_flight = false;
    PL_CHECK_EQ(pl_serial_break_set(&f.port, false), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.break_calls, 0);

    PL_CHECK_EQ(pl_serial_break_set(&f.port, true), PL_SERIAL_OK);
    PL_CHECK(f.fake.break_active);
    PL_CHECK_EQ(pl_serial_break_set(&f.port, true), PL_SERIAL_OK);
    PL_CHECK_EQ(f.fake.break_calls, 1);
    PL_CHECK_EQ(pl_serial_tx_space(&f.port), 0);
    PL_CHECK_EQ(pl_serial_write(&f.port, "a", 1u), 0);
    PL_CHECK(!pl_serial_write_all(&f.port, "a", 1u));
    PL_CHECK(pl_serial_write_all(&f.port, NULL, 0u));
    PL_CHECK_EQ(f.fake.tx_starts, 0);

    f.fake.break_result = PL_SERIAL_ERR_IO;
    PL_CHECK_EQ(pl_serial_break_set(&f.port, false), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(pl_serial_write(&f.port, "a", 1u), 0); /* break still active */
    f.fake.break_result = PL_SERIAL_OK;
    PL_CHECK_EQ(pl_serial_break_set(&f.port, false), PL_SERIAL_OK);
    PL_CHECK(!f.fake.break_active);
    PL_CHECK_EQ(pl_serial_write(&f.port, "a", 1u), 1);
}

static void test_stop_ends_break(void)
{
    fixture_t f;
    set_up_running(&f, 8u);

    f.fake.caps = PL_SERIAL_CAP_BREAK;
    PL_CHECK_EQ(pl_serial_break_set(&f.port, true), PL_SERIAL_OK);
    pl_serial_stop(&f.port);
    PL_CHECK_EQ(pl_serial_start(&f.port), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_write(&f.port, "a", 1u), 1);
}

/* Advances both indices of a ring. */
static void advance(pl_ringbuf_t *rb, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        uint8_t byte = 0u;
        PL_CHECK(pl_ringbuf_put(rb, 0u));
        PL_CHECK(pl_ringbuf_get(rb, &byte));
    }
}

static void test_rx_discard(void)
{
    static const uint8_t data[RX_SIZE - 2] = {0};
    fixture_t            f;
    set_up_running(&f, 8u);

    advance(&f.port.rx, 5u);
    PL_CHECK(pl_ringbuf_write_all(&f.port.rx, data, sizeof data));
    f.fake.held_bytes = 2u; /* held by the hardware */
    pl_serial_rx_discard(&f.port);
    PL_CHECK_EQ(f.fake.rx_discards, 1);
    PL_CHECK_EQ(pl_serial_rx_count(&f.port), 0);

    PL_CHECK(pl_ringbuf_put(&f.port.rx, 1u));
    pl_serial_stop(&f.port);
    pl_serial_rx_discard(&f.port);
    PL_CHECK_EQ(f.fake.rx_discards, 1); /* port stopped */
    PL_CHECK_EQ(pl_serial_rx_count(&f.port), 0);
}

static void test_tx_discard(void)
{
    static const uint8_t data[TX_SIZE] = {0};
    uint8_t              byte = 0u;
    fixture_t            f;
    set_up_running(&f, 8u);

    advance(&f.port.tx, 3u);
    PL_CHECK(pl_serial_write_all(&f.port, data, sizeof data));
    pl_serial_tx_discard(&f.port);
    PL_CHECK_EQ(f.fake.tx_discards, 1);
    PL_CHECK_EQ(pl_serial_tx_space(&f.port), TX_SIZE);
    PL_CHECK(pl_serial_tx_idle(&f.port));

    PL_CHECK_EQ(pl_serial_write(&f.port, "z", 1u), 1);
    PL_CHECK_EQ(pl_ringbuf_count(&f.port.tx), 1);
    PL_CHECK(pl_ringbuf_get(&f.port.tx, &byte));
    PL_CHECK_EQ(byte, 'z');
}

static void test_status_values(void)
{
    PL_CHECK_EQ(PL_SERIAL_OK, 0);
    PL_CHECK(PL_SERIAL_ERR_UNSUPPORTED < 0);
    PL_CHECK(PL_SERIAL_ERR_INVALID < 0);
    PL_CHECK(PL_SERIAL_ERR_IO < 0);
    PL_CHECK(PL_SERIAL_ERR_BUSY < 0);
}

int main(void)
{
    test_init();
    test_start_stop();
    test_start_failure();
    test_start_clears_rings();
    test_configure_ranges();
    test_configure_8_bit_storage();
    test_configure_unsupported();
    test_restart_keeps_configuration();
    test_configure_clears_rings();
    test_write();
    test_write_all();
    test_read();
    test_rx_poll();
    test_rx_consumed();
    test_read_in_callback();
    test_rx_functions_null();
    test_9_bit_characters();
    test_tx_idle();
    test_caps();
    test_error_counters();
    test_notify();
    test_fault();
    test_start_clears_counters();
    test_lines_unsupported();
    test_lines_get_set();
    test_lines_flow_control();
    test_lines_keep_level();
    test_lines_set_before_configure();
    test_rs485_set();
    test_rs485_line_control();
    test_rs485_flow_control_conflict();
    test_break();
    test_stop_ends_break();
    test_rx_discard();
    test_tx_discard();
    test_status_values();
    return PL_CHECK_RESULT();
}
