/**
 * @file  test_posix_port.h
 * @brief Test fixture of the Linux backend: a port on a pseudo-terminal and its peer.
 */
#ifndef TEST_POSIX_PORT_H
#define TEST_POSIX_PORT_H

#include "pl_check.h"
#include "pl_serial.h"
#include "pl_serial_posix.h"

#include <errno.h>
#include <fcntl.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

enum {
    RING = 256,
    EVENT_KINDS = 6,
    WAIT_MS = 2000, /* timeout of all waits */
    QUIET_MS = 50,  /* observation time for the absence of an event */
};

/* All events that the backend reports. */
#define EVENTS                                                                                     \
    (PL_SERIAL_EVENT_RX | PL_SERIAL_EVENT_TX_IDLE | PL_SERIAL_EVENT_ERROR |                        \
     PL_SERIAL_EVENT_FAULT | PL_SERIAL_EVENT_LINES)

/* Flow control characters. */
#define XON  "\x11"
#define XOFF "\x13"

static const pl_serial_config_t config_8n1 = {.baud = 115200u, .data_bits = 8u};

typedef struct {
    int               peer; /* master side of the pseudo-terminal, non-blocking */
    pl_serial_posix_t ctx;
    pl_serial_port_t  port;
    uint8_t           rx[RING];
    uint8_t           tx[RING];
    atomic_uint       events[EVENT_KINDS]; /* number of occurrences per event bit */
} posix_port_t;

static void record_events(void *ctx, uint32_t events)
{
    posix_port_t *p = ctx;

    for (unsigned bit = 0; bit < EVENT_KINDS; ++bit) {
        if ((events & (1u << bit)) != 0u) {
            (void)atomic_fetch_add(&p->events[bit], 1u);
        }
    }
}

/* Returns the number of occurrences of an event. */
static inline unsigned event_count(posix_port_t *p, uint32_t event)
{
    unsigned bit = 0u;

    while ((event >> bit) != 1u) {
        ++bit;
    }
    return atomic_load(&p->events[bit]);
}

/* Opens a new pseudo-terminal and the device of the port. */
static inline void open_device(posix_port_t *p)
{
    char path[64] = "";

    p->peer = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    PL_CHECK(p->peer >= 0);
    PL_CHECK(grantpt(p->peer) == 0 && unlockpt(p->peer) == 0);
    PL_CHECK_EQ(ptsname_r(p->peer, path, sizeof path), 0);
    PL_CHECK_EQ(pl_serial_posix_open(&p->ctx, path), PL_SERIAL_OK);
}

/* Initializes a port on a new pseudo-terminal. */
static inline void set_up(posix_port_t *p)
{
    const pl_serial_buffers_t buffers = {
        .rx = p->rx, .rx_size = sizeof p->rx, .tx = p->tx, .tx_size = sizeof p->tx};

    for (unsigned bit = 0; bit < EVENT_KINDS; ++bit) {
        atomic_init(&p->events[bit], 0u);
    }
    open_device(p);
    pl_serial_init(&p->port, &pl_serial_posix, &p->ctx, &buffers);
    pl_serial_callback_set(&p->port, EVENTS, record_events, p);
}

/* Configures and starts the port. */
static inline void run(posix_port_t *p, const pl_serial_config_t *config)
{
    PL_CHECK_EQ(pl_serial_configure(&p->port, config), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_start(&p->port), PL_SERIAL_OK);
}

static inline void tear_down(posix_port_t *p)
{
    if (pl_serial_running(&p->port)) {
        pl_serial_stop(&p->port);
    }
    pl_serial_posix_close(&p->ctx);
    if (p->peer >= 0) {
        (void)close(p->peer);
    }
}

static inline void sleep_ms(long ms)
{
    const struct timespec t = {.tv_sec = ms / 1000, .tv_nsec = ms % 1000 * 1000000L};

    (void)nanosleep(&t, NULL);
}

/* Waits up to WAIT_MS for a condition. The test fails on timeout. */
#define WAIT_FOR(cond)                                                                             \
    do {                                                                                           \
        int waited_ = 0;                                                                           \
        while (!(cond) && waited_ < WAIT_MS) {                                                     \
            sleep_ms(1);                                                                           \
            ++waited_;                                                                             \
        }                                                                                          \
        PL_CHECK(waited_ < WAIT_MS);                                                               \
    } while (0)

/* Reads len characters at the peer. Returns the number read within WAIT_MS. */
static inline size_t peer_read(const posix_port_t *p, void *dst, size_t len)
{
    size_t got = 0u;

    for (int waited = 0; got < len && waited < WAIT_MS;) {
        const ssize_t n = read(p->peer, (uint8_t *)dst + got, len - got);
        if (n > 0) {
            got += (size_t)n;
        } else {
            sleep_ms(1);
            ++waited;
        }
    }
    return got;
}

/* Returns true if the peer receives nothing within QUIET_MS. */
static inline bool peer_silent(const posix_port_t *p)
{
    uint8_t byte = 0u;

    sleep_ms(QUIET_MS);
    return read(p->peer, &byte, 1u) <= 0;
}

static inline void peer_write(const posix_port_t *p, const void *src, size_t len)
{
    PL_CHECK_EQ(write(p->peer, src, len), len);
}

#endif /* TEST_POSIX_PORT_H */
