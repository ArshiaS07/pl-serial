/**
 * @file  test_pl_serial_threads.c
 * @brief Core tests with a concurrent backend. Host only.
 *
 * The backend is a thread that transfers the transmit ring to the receive ring. Missing memory
 * ordering in the core is reported by ThreadSanitizer (preset host-tsan).
 */
#include "pl_check.h"
#include "pl_serial.h"
#include "pl_serial_backend.h"

#include <pthread.h>
#include <sched.h>
#include <stdatomic.h>

enum {
    RING = 64,          /* bytes */
    BLOCK = 24,         /* maximum block length in characters */
    CHARS = 100000,     /* length of the sequence test in characters */
    ERROR_EVERY = 1000, /* characters per framing error */
    ROUNDS = 2000,      /* iterations of the discard test */
    DEVICE_ERROR = 19,  /* platform error code */
};

typedef struct {
    pl_serial_port_t *port;
    pthread_t         thread;
    pthread_mutex_t   lock; /* protects the consumer side of the transmit ring */
    atomic_bool       stopping;
    atomic_bool       disconnect; /* simulated loss of the device */
    size_t            char_size;
    size_t            moved; /* characters transferred since start */
    int               error; /* platform error code, set before the fault is reported */
} loop_t;

/* Transfers one contiguous block. Returns false if no data or no space is available. */
static bool move_run(loop_t *loop)
{
    const uint8_t *src = NULL;
    const size_t   run = pl_ringbuf_peek(&loop->port->tx, &src) / loop->char_size;
    const size_t   room = pl_ringbuf_space(&loop->port->rx) / loop->char_size;
    const size_t   to_error = ERROR_EVERY - loop->moved % ERROR_EVERY;
    size_t         n = run < room ? run : room;

    n = n < to_error ? n : to_error;
    if (n == 0u) {
        return false;
    }
    loop->moved += n;
    if (loop->moved % ERROR_EVERY == 0u) { /* affects the last character of the block */
        pl_serial_backend_count(loop->port, PL_SERIAL_COUNT_FRAMING, 1u);
    }
    (void)pl_ringbuf_write(&loop->port->rx, src, n * loop->char_size);
    pl_ringbuf_consume(&loop->port->tx, n * loop->char_size);
    return true;
}

static void *loop_run(void *arg)
{
    loop_t *loop = arg;

    while (!atomic_load(&loop->stopping)) {
        if (atomic_load(&loop->disconnect)) {
            loop->error = DEVICE_ERROR;
            pl_serial_backend_fault(loop->port);
            break;
        }
        (void)pthread_mutex_lock(&loop->lock);
        const bool moved = move_run(loop);
        (void)pthread_mutex_unlock(&loop->lock);
        if (moved) {
            pl_serial_backend_notify(loop->port, PL_SERIAL_EVENT_RX);
        } else {
            (void)sched_yield();
        }
    }
    return NULL;
}

static uint32_t loop_caps(void *ctx)
{
    (void)ctx;
    return PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_ERRORS_EXACT;
}

static pl_serial_status_t loop_configure(void *ctx, const pl_serial_config_t *config)
{
    loop_t *loop = ctx;

    loop->char_size = config->data_bits > 8u ? 2u : 1u;
    return PL_SERIAL_OK;
}

static pl_serial_status_t loop_start(void *ctx, pl_serial_port_t *port)
{
    loop_t *loop = ctx;

    loop->port = port;
    loop->moved = 0u;
    atomic_store(&loop->stopping, false);
    return pthread_create(&loop->thread, NULL, loop_run, loop) == 0 ? PL_SERIAL_OK
                                                                    : PL_SERIAL_ERR_IO;
}

static void loop_stop(void *ctx)
{
    loop_t *loop = ctx;

    atomic_store(&loop->stopping, true);
    (void)pthread_join(loop->thread, NULL);
}

static void loop_tx_start(void *ctx)
{
    (void)ctx; /* the thread polls the ring */
}

static bool loop_tx_idle(void *ctx)
{
    (void)ctx;
    return true; /* transfers are instantaneous */
}

static void loop_tx_discard(void *ctx)
{
    loop_t *loop = ctx;

    (void)pthread_mutex_lock(&loop->lock);
    pl_serial_backend_tx_clear(loop->port);
    (void)pthread_mutex_unlock(&loop->lock);
}

static const pl_serial_backend_t loop_backend = {
    .caps = loop_caps,
    .configure = loop_configure,
    .start = loop_start,
    .stop = loop_stop,
    .tx_start = loop_tx_start,
    .tx_idle = loop_tx_idle,
    .tx_discard = loop_tx_discard,
};

static uint16_t rx_storage[RING / sizeof(uint16_t)];
static uint16_t tx_storage[RING / sizeof(uint16_t)];

/* Event counts, updated by the backend thread. */
static atomic_ulong rx_events;
static atomic_ulong fault_events;

static void on_events(void *ctx, uint32_t events)
{
    (void)ctx;
    if ((events & PL_SERIAL_EVENT_RX) != 0u) {
        (void)atomic_fetch_add(&rx_events, 1u);
    }
    if ((events & PL_SERIAL_EVENT_FAULT) != 0u) {
        (void)atomic_fetch_add(&fault_events, 1u);
    }
}

/* Configures and starts a port. */
static void start(pl_serial_port_t *port, loop_t *loop, uint8_t data_bits)
{
    const pl_serial_buffers_t buffers = {
        .rx = (uint8_t *)rx_storage,
        .rx_size = sizeof rx_storage,
        .tx = (uint8_t *)tx_storage,
        .tx_size = sizeof tx_storage,
    };
    const pl_serial_config_t config = {.baud = 115200u, .data_bits = data_bits};

    (void)memset(loop, 0, sizeof *loop);
    (void)pthread_mutex_init(&loop->lock, NULL);
    pl_serial_init(port, &loop_backend, loop, &buffers);
    pl_serial_callback_set(port, PL_SERIAL_EVENT_RX | PL_SERIAL_EVENT_FAULT, on_events, NULL);
    PL_CHECK_EQ(pl_serial_configure(port, &config), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_start(port), PL_SERIAL_OK);
}

/* Returns character i of the counting sequence. */
static uint16_t in_sequence(const loop_t *loop, size_t i)
{
    return (uint16_t)(i & (loop->char_size == 2u ? 0x1FFu : 0xFFu));
}

/* Fills a block with the sequence starting at first. */
static void fill(uint16_t block[BLOCK], const loop_t *loop, size_t first)
{
    for (size_t i = 0; i < BLOCK; ++i) {
        if (loop->char_size == 2u) {
            block[i] = in_sequence(loop, first + i);
        } else {
            ((uint8_t *)block)[i] = (uint8_t)in_sequence(loop, first + i);
        }
    }
}

/* Returns the number of characters that differ from the sequence starting at first. */
static size_t count_mismatches(const uint16_t block[BLOCK], size_t n, const loop_t *loop,
                               size_t first)
{
    size_t wrong = 0u;

    for (size_t i = 0; i < n; ++i) {
        const uint16_t got = loop->char_size == 2u ? block[i] : ((const uint8_t *)block)[i];
        wrong += got != in_sequence(loop, first + i) ? 1u : 0u;
    }
    return wrong;
}

/* Complete and ordered transfer. Errors are counted before the affected character is readable. */
static void test_sequence(uint8_t data_bits)
{
    pl_serial_port_t  port;
    loop_t            loop;
    pl_serial_stats_t stats;
    uint16_t          block[BLOCK];
    size_t            sent = 0u;
    size_t            received = 0u;
    size_t            wrong = 0u;
    size_t            late = 0u;

    atomic_store(&rx_events, 0u);
    start(&port, &loop, data_bits);
    while (received < CHARS) {
        size_t want = 1u + sent % BLOCK;
        want = want < CHARS - sent ? want : CHARS - sent;
        fill(block, &loop, sent);
        sent += pl_serial_write(&port, block, want);

        const size_t n = pl_serial_read(&port, block, BLOCK);
        wrong += count_mismatches(block, n, &loop, received);
        received += n;
        pl_serial_stats(&port, &stats);
        late += stats.count[PL_SERIAL_COUNT_FRAMING] < received / ERROR_EVERY ? 1u : 0u;
        if (n == 0u) {
            (void)sched_yield();
        }
    }
    PL_CHECK(pl_serial_tx_idle(&port));
    pl_serial_stop(&port);

    PL_CHECK_EQ(received, CHARS);
    PL_CHECK_EQ(wrong, 0);
    PL_CHECK_EQ(late, 0);
    PL_CHECK_EQ(stats.count[PL_SERIAL_COUNT_FRAMING], CHARS / ERROR_EVERY);
    PL_CHECK(atomic_load(&rx_events) > 0u);
}

/* Characters written after a discard are transferred completely and in order. */
static void test_discard(void)
{
    static const uint8_t old[BLOCK] = {0}; /* the new characters are non-zero */
    pl_serial_port_t     port;
    loop_t               loop;
    uint8_t              fresh[BLOCK];
    size_t               refused = 0u;
    size_t               wrong = 0u;

    for (size_t i = 0; i < BLOCK; ++i) {
        fresh[i] = (uint8_t)(i + 1u);
    }
    start(&port, &loop, 8u);
    for (size_t round = 0; round < ROUNDS; ++round) {
        (void)pl_serial_write(&port, old, sizeof old);
        (void)pl_serial_write(&port, old, sizeof old);
        pl_serial_tx_discard(&port);
        if (!pl_serial_write_all(&port, fresh, sizeof fresh)) {
            ++refused;
            break;
        }
        for (uint8_t next = 1u; next <= BLOCK;) {
            uint8_t byte = 0u;
            if (pl_serial_read(&port, &byte, 1u) == 0u) {
                (void)sched_yield();
            } else if (byte == next) {
                ++next;
            } else if (byte != 0u || next != 1u) {
                ++wrong;
                next = BLOCK + 1u;
            }
        }
    }
    pl_serial_stop(&port);
    PL_CHECK_EQ(refused, 0);
    PL_CHECK_EQ(wrong, 0);
}

/* The platform error code is visible once the fault is reported. */
static void test_fault(void)
{
    pl_serial_port_t port;
    loop_t           loop;

    atomic_store(&fault_events, 0u);
    start(&port, &loop, 8u);
    PL_CHECK_EQ(pl_serial_fault(&port), PL_SERIAL_OK);
    atomic_store(&loop.disconnect, true);
    while (pl_serial_fault(&port) == PL_SERIAL_OK) {
        (void)sched_yield();
    }
    PL_CHECK_EQ(loop.error, DEVICE_ERROR);
    pl_serial_stop(&port);
    PL_CHECK_EQ(atomic_load(&fault_events), 1);
}

int main(void)
{
    test_sequence(8u);
    test_sequence(9u);
    test_discard();
    test_fault();
    return PL_CHECK_RESULT();
}
