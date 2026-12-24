/**
 * @file  test_pl_serial_posix.c
 * @brief Linux backend tests on pseudo-terminals.
 *
 * Pseudo-terminals provide data transfer and software flow control. Frame formats, error counters,
 * modem lines and RS-485 mode are covered by test_pl_serial_posix_driver.c.
 */
#include "test_posix_port.h"

#include <sched.h>
#include <termios.h>

static void test_open_failure(void)
{
    pl_serial_posix_t ctx;

    PL_CHECK_EQ(pl_serial_posix_open(&ctx, "/nonexistent/tty"), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(ctx.error, ENOENT);
    PL_CHECK_EQ(pl_serial_posix_open(&ctx, "/dev/null"), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(ctx.error, ENOTTY);
}

/* The device is locked while the port is open, also if another program has opened it before. */
static void test_open_locked(void)
{
    posix_port_t      p;
    pl_serial_posix_t second;
    char              path[64] = "";

    set_up(&p);
    PL_CHECK_EQ(ptsname_r(p.peer, path, sizeof path), 0);
    PL_CHECK_EQ(pl_serial_posix_open(&second, path), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(second.error, EBUSY);

    pl_serial_posix_close(&p.ctx);
    const int other = open(path, O_RDWR | O_NOCTTY | O_CLOEXEC);
    PL_CHECK(other >= 0);
    PL_CHECK_EQ(pl_serial_posix_open(&p.ctx, path), PL_SERIAL_OK);
    pl_serial_posix_close(&p.ctx);
    PL_CHECK_EQ(pl_serial_posix_open(&p.ctx, path), PL_SERIAL_OK);
    (void)close(other);
    tear_down(&p);
}

static void test_pty_caps(void)
{
    static posix_port_t p;
    set_up(&p);

    PL_CHECK_EQ(pl_serial_caps(&p.port), PL_SERIAL_CAP_BREAK);
    tear_down(&p);
}

/* Applies a configuration and reads back the terminal attributes. */
static pl_serial_status_t apply(posix_port_t *p, const pl_serial_config_t *config,
                                struct termios *t)
{
    const pl_serial_status_t status = pl_serial_configure(&p->port, config);

    PL_CHECK_EQ(tcgetattr(p->ctx.fd, t), 0);
    return status;
}

static void test_configure_baud_and_stop_bits(void)
{
    static const uint32_t rates[] = {50u, 9600u, 115200u, 250000u, 921600u, 1234567u};
    static posix_port_t   p;
    pl_serial_config_t    c = config_8n1;
    struct termios        t;
    set_up(&p);

    for (size_t i = 0; i < sizeof rates / sizeof rates[0]; ++i) {
        c.baud = rates[i];
        PL_CHECK_EQ(apply(&p, &c, &t), PL_SERIAL_OK);
        PL_CHECK_EQ(cfgetospeed(&t), rates[i]);
        PL_CHECK_EQ(cfgetispeed(&t), rates[i]);
    }
    c.stop_bits = PL_SERIAL_STOP_BITS_2;
    PL_CHECK_EQ(apply(&p, &c, &t), PL_SERIAL_OK);
    PL_CHECK_EQ(t.c_cflag & CSTOPB, CSTOPB);
    c.stop_bits = PL_SERIAL_STOP_BITS_1;
    PL_CHECK_EQ(apply(&p, &c, &t), PL_SERIAL_OK);
    PL_CHECK_EQ(t.c_cflag & CSTOPB, 0);
    tear_down(&p);
}

static void test_configure_unsupported(void)
{
    static posix_port_t p;
    pl_serial_config_t  c = config_8n1;
    struct termios      t;
    set_up(&p);

    c.data_bits = 9u;
    PL_CHECK_EQ(apply(&p, &c, &t), PL_SERIAL_ERR_UNSUPPORTED);
    c = config_8n1;
    c.stop_bits = PL_SERIAL_STOP_BITS_0_5;
    PL_CHECK_EQ(apply(&p, &c, &t), PL_SERIAL_ERR_UNSUPPORTED);
    c.stop_bits = PL_SERIAL_STOP_BITS_1_5;
    PL_CHECK_EQ(apply(&p, &c, &t), PL_SERIAL_ERR_UNSUPPORTED);

    /* Pseudo-terminals only support 8 data bits without parity. */
    c = config_8n1;
    c.data_bits = 7u;
    PL_CHECK_EQ(apply(&p, &c, &t), PL_SERIAL_ERR_UNSUPPORTED);
    c = config_8n1;
    c.parity = PL_SERIAL_PARITY_EVEN;
    PL_CHECK_EQ(apply(&p, &c, &t), PL_SERIAL_ERR_UNSUPPORTED);
    tear_down(&p);
}

/* All combinations of flow control methods. */
static void test_configure_flow_control(void)
{
    static posix_port_t p;
    set_up(&p);

    for (int tx = PL_SERIAL_FLOW_NONE; tx <= PL_SERIAL_FLOW_XON_XOFF; ++tx) {
        for (int rx = PL_SERIAL_FLOW_NONE; rx <= PL_SERIAL_FLOW_XON_XOFF; ++rx) {
            const bool both_rts = tx == PL_SERIAL_FLOW_RTS_CTS && rx == PL_SERIAL_FLOW_RTS_CTS;
            const bool no_line = (tx == PL_SERIAL_FLOW_NONE || tx == PL_SERIAL_FLOW_XON_XOFF) &&
                                 (rx == PL_SERIAL_FLOW_NONE || rx == PL_SERIAL_FLOW_XON_XOFF);
            pl_serial_config_t c = config_8n1;
            struct termios     t;

            c.flow_tx = (pl_serial_flow_t)tx;
            c.flow_rx = (pl_serial_flow_t)rx;
            const pl_serial_status_t status = apply(&p, &c, &t);
            if (!both_rts && !no_line) {
                PL_CHECK_EQ(status, PL_SERIAL_ERR_UNSUPPORTED);
                continue;
            }
            PL_CHECK_EQ(status, PL_SERIAL_OK);
            PL_CHECK_EQ((t.c_cflag & CRTSCTS) != 0u, both_rts);
            PL_CHECK_EQ((t.c_iflag & IXON) != 0u, tx == PL_SERIAL_FLOW_XON_XOFF);
            PL_CHECK_EQ((t.c_iflag & IXOFF) != 0u, rx == PL_SERIAL_FLOW_XON_XOFF);
            PL_CHECK_EQ(t.c_iflag & IXANY, 0);
        }
    }
    tear_down(&p);
}

/* All byte values in both directions. */
static void test_transparent_transfer(void)
{
    static posix_port_t p;
    uint8_t             all[256];
    uint8_t             got[256] = {0};
    set_up(&p);

    for (size_t i = 0; i < sizeof all; ++i) {
        all[i] = (uint8_t)i;
    }
    run(&p, &config_8n1);
    peer_write(&p, all, sizeof all);
    WAIT_FOR(pl_serial_rx_count(&p.port) == sizeof all);
    PL_CHECK_EQ(pl_serial_read(&p.port, got, sizeof got), sizeof all);
    PL_CHECK_MEM_EQ(got, all, sizeof all);

    (void)memset(got, 0, sizeof got);
    PL_CHECK(pl_serial_write_all(&p.port, all, sizeof all));
    PL_CHECK_EQ(peer_read(&p, got, sizeof got), sizeof all);
    PL_CHECK_MEM_EQ(got, all, sizeof all);
    PL_CHECK(peer_silent(&p)); /* no echo */
    tear_down(&p);
}

/* XON/XOFF for the transmitter: output is paused and the characters are removed from the data. */
static void test_flow_tx_xon_xoff(void)
{
    static posix_port_t p;
    pl_serial_config_t  c = config_8n1;
    uint8_t             got[3] = {0};
    set_up(&p);

    c.flow_tx = PL_SERIAL_FLOW_XON_XOFF;
    run(&p, &c);
    peer_write(&p, XOFF, 1u);
    sleep_ms(QUIET_MS); /* delivery to the line discipline is asynchronous */
    PL_CHECK_EQ(pl_serial_write(&p.port, "abc", 3u), 3);
    PL_CHECK(peer_silent(&p));
    PL_CHECK(!pl_serial_tx_idle(&p.port));
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_TX_IDLE), 0);
    peer_write(&p, XON, 1u);
    PL_CHECK_EQ(peer_read(&p, got, sizeof got), 3);
    PL_CHECK_MEM_EQ(got, "abc", 3u);
    WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_TX_IDLE) == 1u);
    PL_CHECK_EQ(pl_serial_rx_count(&p.port), 0);
    tear_down(&p);
}

/*
 * XON/XOFF for the receiver: received XON and XOFF are data. Transmission of XOFF is not
 * implemented by pseudo-terminals.
 */
static void test_flow_rx_xon_xoff(void)
{
    static posix_port_t p;
    pl_serial_config_t  c = config_8n1;
    uint8_t             got[3] = {0};
    set_up(&p);

    c.flow_rx = PL_SERIAL_FLOW_XON_XOFF;
    run(&p, &c);
    peer_write(&p, XOFF XON, 2u);
    WAIT_FOR(pl_serial_rx_count(&p.port) == 2u);
    PL_CHECK_EQ(pl_serial_read(&p.port, got, sizeof got), 2);
    PL_CHECK_MEM_EQ(got, XOFF XON, 2u);
    peer_write(&p, XOFF, 1u);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(pl_serial_write(&p.port, "abc", 3u), 3);
    PL_CHECK_EQ(peer_read(&p, got, sizeof got), 3);
    tear_down(&p);
}

static void test_tx_idle_event(void)
{
    static posix_port_t p;
    uint8_t             got[2];
    set_up(&p);

    run(&p, &config_8n1);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_TX_IDLE), 0);
    for (unsigned i = 1u; i <= 3u; ++i) {
        PL_CHECK_EQ(pl_serial_write(&p.port, "ab", 2u), 2);
        PL_CHECK_EQ(peer_read(&p, got, sizeof got), 2);
        WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_TX_IDLE) == i);
        PL_CHECK(pl_serial_tx_idle(&p.port));
    }
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_TX_IDLE), 3);
    tear_down(&p);
}

/* Queued characters are discarded; characters written afterwards are transmitted. */
static void test_tx_discard(void)
{
    static posix_port_t p;
    static uint8_t      block[RING];
    static uint8_t      sink[65536];
    pl_serial_config_t  c = config_8n1;
    set_up(&p);

    c.flow_tx = PL_SERIAL_FLOW_XON_XOFF;
    run(&p, &c);
    peer_write(&p, XOFF, 1u);
    sleep_ms(QUIET_MS);
    /* Fill the kernel buffer and the ring. */
    size_t written = 0u;
    for (int still = 0; still < 20;) {
        const size_t n = pl_serial_write(&p.port, block, sizeof block);
        written += n;
        still = n == 0u ? still + 1 : 0;
        sleep_ms(1);
    }
    PL_CHECK_EQ(pl_serial_tx_space(&p.port), 0);
    pl_serial_tx_discard(&p.port);
    PL_CHECK_EQ(pl_serial_tx_space(&p.port), RING);
    PL_CHECK_EQ(pl_serial_write(&p.port, "de", 2u), 2);
    peer_write(&p, XON, 1u);
    const size_t expected = written - RING + 2u;
    PL_CHECK(expected <= sizeof sink);
    PL_CHECK_EQ(peer_read(&p, sink, expected), expected);
    PL_CHECK_MEM_EQ(sink + expected - 2, "de", 2u);
    PL_CHECK(peer_silent(&p));
    tear_down(&p);
}

/* PL_SERIAL_EVENT_TX_IDLE is reported even if no character had reached the driver. */
static void test_tx_discard_event(void)
{
    static posix_port_t p;
    pl_serial_config_t  c = config_8n1;
    set_up(&p);

    c.flow_tx = PL_SERIAL_FLOW_XON_XOFF;
    run(&p, &c);
    peer_write(&p, XOFF, 1u);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(pl_serial_write(&p.port, "abc", 3u), 3);
    PL_CHECK(peer_silent(&p));
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_TX_IDLE), 0);
    pl_serial_tx_discard(&p.port);
    WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_TX_IDLE) == 1u);
    peer_write(&p, XON, 1u);
    PL_CHECK(peer_silent(&p));
    tear_down(&p);
}

/* Free space is available immediately after a discard. */
static void test_tx_discard_synchronous(void)
{
    static posix_port_t p;
    static uint8_t      block[RING];
    unsigned            refused = 0u;
    set_up(&p);

    run(&p, &config_8n1);
    for (unsigned i = 0; i < 2000u; ++i) {
        uint8_t sink[512];
        (void)pl_serial_write(&p.port, block, sizeof block);
        pl_serial_tx_discard(&p.port);
        refused += pl_serial_write_all(&p.port, block, sizeof block) ? 0u : 1u;
        pl_serial_tx_discard(&p.port);
        while (read(p.peer, sink, sizeof sink) > 0) {
        }
    }
    PL_CHECK_EQ(refused, 0);
    WAIT_FOR(pl_serial_tx_idle(&p.port));
    const unsigned before = event_count(&p, PL_SERIAL_EVENT_TX_IDLE);
    sleep_ms(QUIET_MS);
    const unsigned after = event_count(&p, PL_SERIAL_EVENT_TX_IDLE);
    PL_CHECK(after >= 1u && after - before <= 1u);
    tear_down(&p);
}

/* Characters in the ring and in the driver are discarded. */
static void test_rx_discard(void)
{
    static posix_port_t  p;
    static const uint8_t block[RING + 44] = {0};
    uint8_t              got = 0u;
    set_up(&p);

    run(&p, &config_8n1);
    peer_write(&p, block, sizeof block);
    WAIT_FOR(pl_serial_rx_count(&p.port) == RING);
    pl_serial_rx_discard(&p.port);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(pl_serial_rx_count(&p.port), 0);
    peer_write(&p, "q", 1u);
    WAIT_FOR(pl_serial_rx_count(&p.port) == 1u);
    PL_CHECK_EQ(pl_serial_read(&p.port, &got, 1u), 1);
    PL_CHECK_EQ(got, 'q');
    tear_down(&p);
}

/* Loss of the device, event reporting and recovery with a reopened device. */
static void test_fault_and_recovery(void)
{
    static posix_port_t p;
    uint8_t             got[2] = {0};
    set_up(&p);

    run(&p, &config_8n1);
    peer_write(&p, "ab", 2u);
    WAIT_FOR(pl_serial_rx_count(&p.port) == 2u);
    PL_CHECK_EQ(pl_serial_fault(&p.port), PL_SERIAL_OK);

    (void)close(p.peer);
    WAIT_FOR(pl_serial_fault(&p.port) == PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(p.ctx.error, EIO);
    WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_FAULT) == 1u);
    PL_CHECK_EQ(pl_serial_write(&p.port, "c", 1u), 0);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_FAULT), 1);
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_TX_IDLE), 0);
    PL_CHECK(!pl_serial_tx_idle(&p.port));
    pl_serial_tx_discard(&p.port);
    PL_CHECK(!pl_serial_tx_idle(&p.port)); /* state of the device unknown */
    PL_CHECK_EQ(pl_serial_read(&p.port, got, sizeof got), 2);
    PL_CHECK_MEM_EQ(got, "ab", 2u);

    pl_serial_stop(&p.port);
    PL_CHECK_EQ(pl_serial_start(&p.port), PL_SERIAL_ERR_IO); /* device still missing */
    pl_serial_posix_close(&p.ctx);
    open_device(&p);
    run(&p, &config_8n1);
    PL_CHECK_EQ(pl_serial_fault(&p.port), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_write(&p.port, "de", 2u), 2);
    PL_CHECK_EQ(peer_read(&p, got, sizeof got), 2);
    PL_CHECK_MEM_EQ(got, "de", 2u);
    tear_down(&p);
}

/* Characters received before the start are discarded. */
static void test_start_flushes_driver(void)
{
    static posix_port_t p;
    uint8_t             got = 0u;
    set_up(&p);

    PL_CHECK_EQ(pl_serial_configure(&p.port, &config_8n1), PL_SERIAL_OK);
    peer_write(&p, "old", 3u);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(pl_serial_start(&p.port), PL_SERIAL_OK);
    peer_write(&p, "n", 1u);
    WAIT_FOR(pl_serial_rx_count(&p.port) != 0u);
    PL_CHECK_EQ(pl_serial_read(&p.port, &got, 1u), 1);
    PL_CHECK_EQ(got, 'n');
    tear_down(&p);
}

/* Writes a counter sequence from the peer until the terminal accepts no more, at most len bytes. */
static size_t peer_fill(const posix_port_t *p, size_t len)
{
    size_t sent = 0u;

    for (int waited = 0; sent < len && waited < QUIET_MS;) {
        uint8_t block[64];

        for (size_t i = 0; i < sizeof block; ++i) {
            block[i] = (uint8_t)(sent + i);
        }
        const ssize_t n =
            write(p->peer, block, len - sent < sizeof block ? len - sent : sizeof block);
        if (n > 0) {
            sent += (size_t)n;
        } else {
            sleep_ms(1);
            ++waited;
        }
    }
    return sent;
}

/* Reads until no more characters arrive. Returns their number, or 0 if one is out of sequence. */
static size_t read_sequence(posix_port_t *p)
{
    size_t got = 0u;
    bool   correct = true;

    for (int waited = 0; waited < QUIET_MS;) {
        uint8_t      byte = 0u;
        const size_t n = pl_serial_read(&p->port, &byte, 1u);

        correct = correct && (n == 0u || byte == (uint8_t)got);
        got += n;
        if (n == 0u) {
            sleep_ms(1);
            ++waited;
        }
    }
    return correct ? got : 0u;
}

/* Every character that does not fit into the receive ring is counted. */
static void test_rx_full(void)
{
    enum { SENT = 3000 }; /* less than the input queue of the kernel holds */
    static posix_port_t p;
    pl_serial_stats_t   s;
    set_up(&p);

    run(&p, &config_8n1);
    PL_CHECK_EQ(peer_fill(&p, SENT), SENT);
    WAIT_FOR((pl_serial_stats(&p.port, &s), s.count[PL_SERIAL_COUNT_RX_FULL] == SENT - RING));
    PL_CHECK(event_count(&p, PL_SERIAL_EVENT_ERROR) != 0u);
    PL_CHECK_EQ(s.count[PL_SERIAL_COUNT_OVERRUN], 0);
    PL_CHECK_EQ(read_sequence(&p), RING);
    tear_down(&p);
}

/* With receive flow control, the peer is paused and no character is lost. */
static void test_rx_full_flow_control(void)
{
    static posix_port_t p;
    pl_serial_config_t  c = config_8n1;
    pl_serial_stats_t   s;
    set_up(&p);

    c.flow_rx = PL_SERIAL_FLOW_XON_XOFF;
    run(&p, &c);
    const size_t sent = peer_fill(&p, 2000u);

    PL_CHECK(sent > RING);
    PL_CHECK_EQ(read_sequence(&p), sent);
    pl_serial_stats(&p.port, &s);
    PL_CHECK_EQ(s.count[PL_SERIAL_COUNT_RX_FULL], 0);
    PL_CHECK_EQ(s.count[PL_SERIAL_COUNT_OVERRUN], 0);
    tear_down(&p);
}

/* Characters in the kernel are transferred to the ring or counted when the port is stopped. */
static void test_stop_with_input(void)
{
    enum { SENT = 1000 };
    static posix_port_t p;
    pl_serial_config_t  c = config_8n1;
    pl_serial_stats_t   s;
    set_up(&p);

    c.flow_rx = PL_SERIAL_FLOW_XON_XOFF; /* keeps the characters in the kernel */
    run(&p, &c);
    PL_CHECK_EQ(peer_fill(&p, SENT), SENT);
    WAIT_FOR(pl_serial_rx_count(&p.port) == RING);
    sleep_ms(QUIET_MS);
    pl_serial_stop(&p.port);
    pl_serial_stats(&p.port, &s);
    PL_CHECK_EQ(s.count[PL_SERIAL_COUNT_RX_FULL], SENT - RING);
    PL_CHECK_EQ(read_sequence(&p), RING);
    tear_down(&p);
}

typedef struct {
    pl_serial_port_t *port;
    uint8_t           next;  /* expected character */
    unsigned          wrong; /* characters that differ */
    atomic_uint       received;
} callback_reader_t;

/* Reads all characters and compares them with a counting sequence. */
static void check_sequence(void *ctx, uint32_t events)
{
    callback_reader_t *r = ctx;
    uint8_t            block[16];
    size_t             n = pl_serial_rx_count(r->port);

    (void)events;
    while (n != 0u) {
        n = pl_serial_read(r->port, block, sizeof block);
        for (size_t i = 0; i < n; ++i) {
            r->wrong += block[i] != r->next ? 1u : 0u;
            ++r->next;
        }
        (void)atomic_fetch_add(&r->received, (unsigned)n);
    }
}

/*
 * The callback is the only reader from the start of the port to its end. The first characters arrive
 * during the start, the last ones during the stop, and those are read afterwards.
 */
static void test_read_in_callback(void)
{
    enum { ROUNDS = 100, PIECE = 20, PIECES = 10 };

    for (unsigned round = 0; round < ROUNDS; ++round) {
        static posix_port_t p;
        callback_reader_t   r = {.port = &p.port};
        uint8_t             piece[PIECE];
        uint8_t             next = 0u;
        set_up(&p);

        pl_serial_callback_set(&p.port, PL_SERIAL_EVENT_RX, check_sequence, &r);
        run(&p, &config_8n1);
        for (unsigned i = 0; i <= PIECES; ++i) {
            if (i == PIECES) {
                WAIT_FOR(atomic_load(&r.received) == PIECES * PIECE);
            }
            for (size_t k = 0; k < PIECE; ++k) {
                piece[k] = next++;
            }
            peer_write(&p, piece, sizeof piece);
        }
        pl_serial_stop(&p.port);
        check_sequence(&r, 0u);
        PL_CHECK_EQ(r.wrong, 0);
        PL_CHECK(atomic_load(&r.received) >= PIECES * PIECE);
        tear_down(&p);
    }
}

static void test_full_duplex(void)
{
    enum { TOTAL = 200000, BLOCK = 64 };
    static posix_port_t p;
    uint8_t             block[BLOCK];
    size_t              app_sent = 0u;
    size_t              app_got = 0u;
    size_t              far_sent = 0u;
    size_t              far_got = 0u;
    size_t              wrong = 0u;
    set_up(&p);

    run(&p, &config_8n1);
    for (int idle = 0; (app_got < TOTAL || far_got < TOTAL) && idle < WAIT_MS;) {
        const size_t before = app_got + far_got;

        for (size_t i = 0; i < BLOCK; ++i) {
            block[i] = (uint8_t)(app_sent + i);
        }
        app_sent += pl_serial_write(&p.port, block,
                                    TOTAL - app_sent < BLOCK ? TOTAL - app_sent : (size_t)BLOCK);
        for (size_t i = 0; i < BLOCK; ++i) {
            block[i] = (uint8_t)(far_sent + i);
        }
        /* At most one ring of unread characters, since the excess would be discarded. */
        const size_t  window = RING - (far_sent - app_got);
        const size_t  left = TOTAL - far_sent < window ? TOTAL - far_sent : window;
        const ssize_t put = write(p.peer, block, left < BLOCK ? left : (size_t)BLOCK);
        far_sent += put > 0 ? (size_t)put : 0u;

        const size_t n = pl_serial_read(&p.port, block, sizeof block);
        for (size_t i = 0; i < n; ++i) {
            wrong += block[i] != (uint8_t)(app_got + i) ? 1u : 0u;
        }
        app_got += n;
        const ssize_t m = read(p.peer, block, sizeof block);
        for (ssize_t i = 0; i < m; ++i) {
            wrong += block[i] != (uint8_t)(far_got + (size_t)i) ? 1u : 0u;
        }
        far_got += m > 0 ? (size_t)m : 0u;
        if (app_got + far_got == before) {
            sleep_ms(1);
            ++idle;
        }
    }
    PL_CHECK_EQ(app_got, TOTAL);
    PL_CHECK_EQ(far_got, TOTAL);
    PL_CHECK_EQ(wrong, 0);
    WAIT_FOR(pl_serial_tx_idle(&p.port));
    PL_CHECK(event_count(&p, PL_SERIAL_EVENT_RX) > 0u);
    tear_down(&p);
}

/* The I/O thread inherits the policy of the thread that starts the port. SCHED_BATCH requires no
 * permission. */
static void test_thread_policy(void)
{
    const struct sched_param none = {.sched_priority = 0};
    static posix_port_t      p;
    struct sched_param       param;
    int                      policy = -1;
    set_up(&p);

    PL_CHECK_EQ(pthread_setschedparam(pthread_self(), SCHED_BATCH, &none), 0);
    run(&p, &config_8n1);
    PL_CHECK_EQ(pthread_setschedparam(pthread_self(), SCHED_OTHER, &none), 0);
    PL_CHECK_EQ(pthread_getschedparam(p.ctx.thread, &policy, &param), 0);
    PL_CHECK_EQ(policy, SCHED_BATCH);

    pl_serial_stop(&p.port);
    PL_CHECK_EQ(pl_serial_start(&p.port), PL_SERIAL_OK);
    PL_CHECK_EQ(pthread_getschedparam(p.ctx.thread, &policy, &param), 0);
    PL_CHECK_EQ(policy, SCHED_OTHER);
    tear_down(&p);
}

int main(void)
{
    test_open_failure();
    test_open_locked();
    test_pty_caps();
    test_configure_baud_and_stop_bits();
    test_configure_unsupported();
    test_configure_flow_control();
    test_transparent_transfer();
    test_flow_tx_xon_xoff();
    test_flow_rx_xon_xoff();
    test_tx_idle_event();
    test_tx_discard();
    test_tx_discard_event();
    test_tx_discard_synchronous();
    test_rx_discard();
    test_fault_and_recovery();
    test_start_flushes_driver();
    test_rx_full();
    test_rx_full_flow_control();
    test_stop_with_input();
    test_read_in_callback();
    test_full_duplex();
    test_thread_policy();
    return PL_CHECK_RESULT();
}
