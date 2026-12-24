/**
 * @file  pl_serial_bench.c
 * @brief Hardware test bench: exercises the port of a target over a serial adapter.
 *
 * Usage: pl_serial_bench <device> [soak time in seconds]
 *
 * The target runs the firmware in tests/targets/. The exit status is 0 if all tests have passed.
 */
#include "bench_protocol.h"
#include "pl_serial.h"
#include "pl_serial_posix.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

enum {
    RING = 65536,
    BLOCK_MAX = 200000 /* characters per transfer */
};

/* Times in seconds. */
#define SETTLE_S  0.03   /* after a configuration change on both sides */
#define DRAIN_S   0.1    /* end of reception */
#define REPORT_S  5.0    /* maximum duration of a self-test */
#define ANSWER_S  0.5    /* answer to a request */
#define HANDLER_S 30e-6  /* interrupt latency and execution time without optimization */
#define STEP_S    0.0002 /* polling interval */

static uint8_t           rx_ring[RING];
static uint8_t           tx_ring[RING];
static pl_serial_posix_t device;
static pl_serial_port_t  port;
static unsigned          failures;

static uint8_t tx_block[BLOCK_MAX];
static uint8_t rx_block[BLOCK_MAX];

/* ---- Time and termination ---- */

static double now_s(void)
{
    struct timespec t;

    (void)clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + (double)t.tv_nsec * 1e-9;
}

static void sleep_s(double s)
{
    const time_t          whole = (time_t)s;
    const struct timespec t = {.tv_sec = whole, .tv_nsec = (long)((s - (double)whole) * 1e9)};

    (void)nanosleep(&t, NULL);
}

static _Noreturn void fail(const char *message)
{
    (void)fprintf(stderr, "error: %s\n", message);
    _Exit(2); /* the I/O thread may be active */
}

/* ---- Port ---- */

static void configure(const pl_serial_config_t *config)
{
    if (pl_serial_running(&port)) {
        pl_serial_stop(&port);
    }
    if (pl_serial_configure(&port, config) != PL_SERIAL_OK) {
        fail("configuration rejected by the adapter");
    }
    pl_serial_rx_discard(&port);
    if (pl_serial_start(&port) != PL_SERIAL_OK) {
        fail("start failed");
    }
}

static void check_port(void)
{
    if (pl_serial_fault(&port) != PL_SERIAL_OK) {
        fail("adapter disconnected");
    }
}

static void wait_tx_idle(void)
{
    while (!pl_serial_tx_idle(&port)) {
        check_port();
        sleep_s(STEP_S);
    }
}

/*
 * Transmits a block and receives until the line has been quiet for DRAIN_S. Returns the number of
 * received characters.
 */
static size_t transfer(const uint8_t *tx, size_t tx_count, uint8_t *rx, size_t rx_size)
{
    size_t sent = 0;
    size_t received = 0;
    double last = now_s();

    while (sent < tx_count || !pl_serial_tx_idle(&port) || now_s() - last < DRAIN_S) {
        const size_t written = pl_serial_write(&port, tx + sent, tx_count - sent);
        const size_t count = pl_serial_read(&port, rx + received, rx_size - received);

        sent += written;
        received += count;
        if (written != 0u || count != 0u || !pl_serial_tx_idle(&port)) {
            last = now_s();
        }
        check_port();
        sleep_s(STEP_S);
    }
    return received;
}

/* ---- Protocol ---- */

static const pl_serial_config_t control = {.baud = BENCH_BAUD, .data_bits = 8u};

static void send_request(bench_request_t *request)
{
    request->magic = BENCH_MAGIC;
    request->crc = bench_crc(request, sizeof *request);
    if (!pl_serial_write_all(&port, request, sizeof *request)) {
        fail("transmit queue full");
    }
}

/* Characters skipped by receive_report(). */
static size_t skipped;

/* Receives a report within a time in seconds. Characters of preceding tests are skipped. Returns
 * false on timeout. */
static bool receive_report(uint32_t command, bench_report_t *report, double timeout)
{
    uint8_t     *bytes = (uint8_t *)report;
    size_t       length = 0;
    const double end = now_s() + timeout;

    skipped = 0;
    while (now_s() < end) {
        length += pl_serial_read(&port, bytes + length, sizeof *report - length);
        if (length < sizeof *report) {
            check_port();
            sleep_s(STEP_S);
            continue;
        }
        if (report->magic == BENCH_MAGIC && report->crc == bench_crc(report, sizeof *report)) {
            if (report->version != BENCH_VERSION) {
                fail("firmware does not match this program");
            }
            if (report->command == command) {
                return true;
            }
            length = 0;
            continue;
        }
        ++skipped;
        --length;
        memmove(bytes, bytes + 1, length);
    }
    return false;
}

/* ---- Results ---- */

static void result(const char *name, bool passed, const char *details)
{
    printf("%-4s  %-34s %s\n", passed ? "pass" : "FAIL", name, details);
    (void)fflush(stdout);
    failures += passed ? 0u : 1u;
}

/* Formats the time measurements of a report. unit is the duration of the unit in seconds. */
static void format_time(char *text, size_t size, const bench_report_t *r, double unit,
                        const char *name)
{
    const double scale = 1.0 / (r->clock_hz * unit);

    (void)snprintf(text, size, "n=%u  min %.3f  mean %.3f  max %.3f %s", r->samples,
                   r->cycles_min * scale, r->samples ? r->cycles_sum * scale / r->samples : 0.0,
                   r->cycles_max * scale, name);
}

/* ---- Data transfer ---- */

typedef struct {
    const char        *name;
    pl_serial_config_t host;
    bench_request_t    target; /* configuration and options of the target */
} run_t;

/* Applies the configurations of a run on both sides. */
static void run_begin(const run_t *run)
{
    bench_request_t request = run->target;
    bench_report_t  report;

    configure(&control);
    request.command = BENCH_RUN;
    send_request(&request);
    if (!receive_report(BENCH_RUN, &report, ANSWER_S)) {
        fail("no answer from the target");
    }
    configure(&run->host);
    sleep_s(SETTLE_S);
}

/* Reads the result of a run after the target has returned to the control configuration. */
static bench_report_t run_end(const run_t *run)
{
    bench_report_t report;

    wait_tx_idle();
    sleep_s((BENCH_QUIET_MS + run->target.pause_ms) * 1e-3 + SETTLE_S);
    configure(&control);
    for (int attempt = 0; attempt < 20; ++attempt) {
        bench_request_t request = {.command = BENCH_RESULT};

        send_request(&request);
        if (receive_report(BENCH_RUN, &report, ANSWER_S)) {
            return report;
        }
    }
    fail("no result from the target");
}

static uint32_t errors_total(const bench_report_t *r)
{
    uint32_t total = 0;

    for (size_t i = 0; i < PL_SERIAL_COUNTS; ++i) {
        total += r->counts[i];
    }
    return total;
}

static void sequence(uint32_t data_bits, uint8_t *block, size_t count)
{
    for (size_t i = 0; i < count; ++i) {
        block[i] = (uint8_t)(i % bench_period(data_bits));
    }
}

static run_t run_8n1(const char *name, uint32_t baud, uint32_t flags)
{
    return (run_t){
        .name = name,
        .host = {.baud = baud, .data_bits = 8u},
        .target = {.flags = flags, .baud = baud, .data_bits = 8u},
    };
}

/* Transmits a sequence, which the target checks and returns. Both directions are compared. */
static void test_echo(const run_t *run, size_t count)
{
    char details[160];

    sequence(run->host.data_bits, tx_block, count);
    run_begin(run);
    const double         start = now_s();
    const size_t         received = transfer(tx_block, count, rx_block, sizeof rx_block);
    const double         rate = (double)received / (now_s() - start - DRAIN_S);
    const bench_report_t r = run_end(run);
    const bool           passed = r.status == 0u && r.received == count && r.mismatches == 0u &&
                                  errors_total(&r) == 0u && received == count &&
                                  memcmp(tx_block, rx_block, count) == 0;

    (void)snprintf(details, sizeof details,
                   "sent %zu  target %u  returned %zu  mismatches %u  errors %u  %.1f kB/s", count,
                   r.received, received, r.mismatches, errors_total(&r), rate / 1000.0);
    result(run->name, passed, details);
}

static void test_formats(void)
{
    static const struct {
        const char           *name;
        uint8_t               data_bits;
        pl_serial_parity_t    parity;
        pl_serial_stop_bits_t stop_bits;
    } formats[] = {
        {"echo 115200 7E1", 7u, PL_SERIAL_PARITY_EVEN, PL_SERIAL_STOP_BITS_1},
        {"echo 115200 7O1", 7u, PL_SERIAL_PARITY_ODD, PL_SERIAL_STOP_BITS_1},
        {"echo 115200 8E1", 8u, PL_SERIAL_PARITY_EVEN, PL_SERIAL_STOP_BITS_1},
        {"echo 115200 8O1", 8u, PL_SERIAL_PARITY_ODD, PL_SERIAL_STOP_BITS_1},
        {"echo 115200 8N2", 8u, PL_SERIAL_PARITY_NONE, PL_SERIAL_STOP_BITS_2},
        {"echo 115200 8E2", 8u, PL_SERIAL_PARITY_EVEN, PL_SERIAL_STOP_BITS_2},
    };

    for (size_t i = 0; i < sizeof formats / sizeof formats[0]; ++i) {
        const run_t run = {
            .name = formats[i].name,
            .host = {.baud = 115200u,
                     .data_bits = formats[i].data_bits,
                     .parity = formats[i].parity,
                     .stop_bits = formats[i].stop_bits},
            .target = {.flags = BENCH_ECHO,
                       .baud = 115200u,
                       .data_bits = formats[i].data_bits,
                       .parity = formats[i].parity,
                       .stop_bits = formats[i].stop_bits},
        };
        test_echo(&run, 3000);
    }
}

/* 9 data bits on the target correspond to 8 data bits with mark or space parity on the host. */
static void test_9_bits(bool bit8)
{
    const run_t run = {
        .name = bit8 ? "receive 9N1, bit 8 = 1" : "receive 9N1, bit 8 = 0",
        .host = {.baud = 115200u,
                 .data_bits = 8u,
                 .parity = bit8 ? PL_SERIAL_PARITY_MARK : PL_SERIAL_PARITY_SPACE},
        .target = {.flags = bit8 ? BENCH_BIT8 : 0u, .baud = 115200u, .data_bits = 9u},
    };
    enum { COUNT = 3000 };
    char details[160];

    sequence(8u, tx_block, COUNT);
    run_begin(&run);
    (void)transfer(tx_block, COUNT, rx_block, sizeof rx_block);
    const bench_report_t r = run_end(&run);

    (void)snprintf(details, sizeof details, "sent %d  target %u  mismatches %u  errors %u", COUNT,
                   r.received, r.mismatches, errors_total(&r));
    result(run.name,
           r.status == 0u && r.received == COUNT && r.mismatches == 0u && errors_total(&r) == 0u,
           details);
}

/*
 * Interrupts of the target are disabled repeatedly. Below half the time of the DMA buffer no
 * character is lost; above, every gap in the sequence is indicated by the overrun counter.
 */
static void test_latency(uint32_t mask_us, bool loss_expected)
{
    run_t run = run_8n1("", 921600u, 0u);
    enum { COUNT = 100000 };
    char name[64];
    char details[160];

    (void)snprintf(name, sizeof name, "921600, interrupts off %.1f ms", mask_us / 1000.0);
    run.target.mask_us = mask_us;
    sequence(8u, tx_block, COUNT);
    run_begin(&run);
    (void)transfer(tx_block, COUNT, rx_block, sizeof rx_block);
    const bench_report_t r = run_end(&run);
    const uint32_t       lost = COUNT - r.received;
    const uint32_t       overruns = r.counts[PL_SERIAL_COUNT_OVERRUN];

    (void)snprintf(details, sizeof details, "lost %u  overrun %u  ring full %u  mismatches %u",
                   lost, overruns, r.counts[PL_SERIAL_COUNT_RX_FULL], r.mismatches);
    result(name,
           loss_expected ? lost != 0u && r.mismatches <= overruns
                         : lost == 0u && overruns == 0u && r.mismatches == 0u,
           details);
}

/*
 * The callback of the target reads. Every character is received or was transmitted between a stop
 * and a start of the port of the target.
 */
static void test_callback(const char *name, bool restart, uint32_t mask_us)
{
    run_t run = run_8n1(name, 921600u, BENCH_CALLBACK | (restart ? BENCH_RESTART : 0u));
    enum { COUNT = 100000 };
    const uint32_t restarts = restart ? (uint32_t)BENCH_RESTARTS : 0u;
    char           details[200];

    run.target.mask_us = mask_us;
    sequence(8u, tx_block, COUNT);
    run_begin(&run);
    (void)transfer(tx_block, COUNT, rx_block, sizeof rx_block);
    const bench_report_t r = run_end(&run);

    (void)snprintf(details, sizeof details,
                   "received %u  restarts %u  missed %u  mismatches %u  errors %u  handler %.1f us",
                   r.received, r.restarts, r.missed, r.mismatches, errors_total(&r),
                   r.handler_max * 1e6 / r.clock_hz);
    result(name,
           r.received + r.missed == COUNT && r.restarts == restarts &&
               (restarts != 0u || r.missed == 0u) && r.mismatches == 0u && errors_total(&r) == 0u &&
               r.fault == 0u,
           details);
}

/* The target does not read for some time: the receive ring fills, the excess is counted. */
static void test_full_ring(void)
{
    run_t run = run_8n1("receive ring full", 115200u, 0u);
    enum { COUNT = 5000 };
    char details[160];

    run.target.pause_ms = 700u;
    sequence(8u, tx_block, COUNT);
    run_begin(&run);
    (void)transfer(tx_block, COUNT, rx_block, sizeof rx_block);
    const bench_report_t r = run_end(&run);
    const uint32_t       full = r.counts[PL_SERIAL_COUNT_RX_FULL];

    (void)snprintf(details, sizeof details, "sent %d  received %u  counted %u  mismatches %u",
                   COUNT, r.received, full, r.mismatches);
    result(run.name,
           r.received == BENCH_RX_RING && full == COUNT - BENCH_RX_RING && r.mismatches == 0u,
           details);
}

/* Initializes the port with a receive ring of the given size. */
static void port_init(size_t rx_size)
{
    const pl_serial_buffers_t buffers = {
        .rx = rx_ring, .rx_size = rx_size, .tx = tx_ring, .tx_size = sizeof tx_ring};

    if (pl_serial_running(&port)) {
        pl_serial_stop(&port);
    }
    pl_serial_init(&port, &pl_serial_posix, &device, &buffers);
}

/*
 * The host does not read during an echo, and its receive ring is small. Characters lost on the host
 * must be counted.
 */
static void test_host_not_reading(run_t run, size_t count)
{
    char details[200];

    port_init(1024u);
    sequence(8u, tx_block, count);
    run_begin(&run);
    for (size_t sent = 0; sent < count;) {
        sent += pl_serial_write(&port, &tx_block[sent], count - sent);
        sleep_s(STEP_S);
    }
    wait_tx_idle();
    sleep_s(0.2);
    size_t received = 0;

    for (size_t n = 1; n != 0;) {
        n = pl_serial_read(&port, &rx_block[received], sizeof rx_block - received);
        received += n;
        sleep_s(0.02);
    }
    pl_serial_stats_t stats;

    pl_serial_stats(&port, &stats);
    const bench_report_t r = run_end(&run);
    const uint32_t       overrun = stats.count[PL_SERIAL_COUNT_OVERRUN];
    const uint32_t       full = stats.count[PL_SERIAL_COUNT_RX_FULL];

    (void)snprintf(details, sizeof details,
                   "sent %zu  target %u  returned %zu  lost %zu  overrun %u  ring full %u", count,
                   r.received, received, count - received, overrun, full);
    result(run.name, r.received == count && received + overrun + full == count, details);
    port_init(sizeof rx_ring);
}

static void test_break(void)
{
    const run_t run = run_8n1("break", 115200u, 0u);
    enum { COUNT = 20 };
    char details[160];

    run_begin(&run);
    for (int i = 0; i < COUNT; ++i) {
        if (pl_serial_break_set(&port, true) != PL_SERIAL_OK) {
            fail("break not supported by the adapter");
        }
        sleep_s(0.002);
        (void)pl_serial_break_set(&port, false);
        sleep_s(0.002);
    }
    const bench_report_t r = run_end(&run);
    const uint32_t       framing = r.counts[PL_SERIAL_COUNT_FRAMING];

    (void)snprintf(details, sizeof details, "sent %d  framing errors %u  events %u  characters %u",
                   COUNT, framing, r.error_events, r.received);
    result(run.name, framing == COUNT && r.error_events == COUNT && r.received == COUNT, details);
}

/* Returns the parity bit of a 7-bit value for even parity. */
static uint8_t with_even_parity(uint8_t value)
{
    return (uint8_t)(value | (__builtin_parity(value) != 0 ? 0x80u : 0u));
}

typedef struct {
    const char *name;
    uint32_t    baud;
    uint32_t    flags;
    size_t      count;
    size_t      period;  /* one error per period */
    uint32_t    mask_us; /* time with interrupts disabled on the target */
} parity_test_t;

/*
 * Parity errors within a continuous stream. The host transmits 8N1 frames, which the target
 * receives as 7E1; the parity bit is part of the data and is inverted once per period. Every error
 * must be counted. No character may be lost, except those counted because the ring is full.
 */
static void test_parity_errors(const parity_test_t *test)
{
    run_t        run = run_8n1(test->name, test->baud, test->flags);
    const size_t count = test->count;
    uint32_t     planted = 0;
    char         details[160];

    run.target.data_bits = 7u;
    run.target.parity = PL_SERIAL_PARITY_EVEN;
    run.target.mask_us = test->mask_us;
    sequence(7u, tx_block, count);
    for (size_t i = 0; i < count; ++i) {
        tx_block[i] = with_even_parity(tx_block[i]);
        if (i % test->period == test->period / 2u) {
            tx_block[i] ^= 0x80u;
            ++planted;
        }
    }
    run_begin(&run);
    (void)transfer(tx_block, count, rx_block, sizeof rx_block);
    const bench_report_t r = run_end(&run);
    const uint32_t       parity = r.counts[PL_SERIAL_COUNT_PARITY];
    const uint32_t       overruns = r.counts[PL_SERIAL_COUNT_OVERRUN];
    const uint32_t       full = r.counts[PL_SERIAL_COUNT_RX_FULL];
    const size_t         lost = count - r.received;

    (void)snprintf(details, sizeof details,
                   "sent %u  parity errors %u  framing %u  overrun %u  lost %zu  ring full %u  "
                   "longest handler %.1f us",
                   planted, parity, r.counts[PL_SERIAL_COUNT_FRAMING], overruns, lost, full,
                   r.handler_max * 1e6 / r.clock_hz);
    result(run.name,
           overruns == 0u && lost == full && parity == planted && r.error_events != 0u &&
               (test->mask_us != 0u || lost == 0u),
           details);
}

/*
 * Parity errors with 8 data bits. The host transmits a constant parity bit, which is incorrect for
 * about half of the characters.
 */
static void test_parity_8_bits(pl_serial_parity_t parity)
{
    const bool  odd = parity == PL_SERIAL_PARITY_ODD;
    const run_t run = {
        .name = odd ? "parity errors 115200 8O1" : "parity errors 115200 8E1",
        .host = {.baud = 115200u, .data_bits = 8u, .parity = PL_SERIAL_PARITY_SPACE},
        .target = {.baud = 115200u, .data_bits = 8u, .parity = (uint32_t)parity},
    };
    enum { COUNT = 10000 };
    uint32_t expected = 0;
    char     details[200];

    sequence(8u, tx_block, COUNT);
    for (size_t i = 0; i < COUNT; ++i) {
        expected += (__builtin_parity(tx_block[i]) != 0) != odd ? 1u : 0u;
    }
    run_begin(&run);
    (void)transfer(tx_block, COUNT, rx_block, sizeof rx_block);
    const bench_report_t r = run_end(&run);
    const uint32_t       errors = r.counts[PL_SERIAL_COUNT_PARITY];

    (void)snprintf(details, sizeof details,
                   "sent %u  parity errors %u  target %u  mismatches %u  longest handler %.1f us",
                   expected, errors, r.received, r.mismatches, r.handler_max * 1e6 / r.clock_hz);
    result(run.name,
           errors == expected && errors_total(&r) == errors && r.received == COUNT &&
               r.mismatches == 0u,
           details);
}

/*
 * One PL_SERIAL_EVENT_RX_IDLE per burst, one character time and the execution time of the handler
 * after the last character. If bad_end is set, the last character of every burst has a parity
 * error. With 21 characters, no burst ends at a half transfer or transfer complete interrupt.
 */
static void test_rx_idle(uint32_t baud, bool bad_end)
{
    enum { BURSTS = 50, LENGTH = 21 };
    run_t run = run_8n1("", baud, 0u);
    char  name[64];
    char  details[200];
    char  time[100] = "";

    (void)snprintf(name, sizeof name, "idle event %u%s", baud, bad_end ? ", error at end" : "");
    run.target.data_bits = 7u;
    run.target.parity = PL_SERIAL_PARITY_EVEN;
    for (size_t i = 0; i < LENGTH; ++i) {
        tx_block[i] = with_even_parity((uint8_t)i);
    }
    if (bad_end) {
        tx_block[LENGTH - 1] ^= 0x80u;
    } else {
        run.target.flags = BENCH_TIME;
    }
    run_begin(&run);
    for (int i = 0; i < BURSTS; ++i) {
        (void)pl_serial_write_all(&port, tx_block, LENGTH);
        wait_tx_idle();
        sleep_s(0.004 + 10.0 * (double)LENGTH / baud);
    }
    const bench_report_t r = run_end(&run);
    const double         character = 10.0 / baud;
    const double         min = (double)r.cycles_min / r.clock_hz;
    const double         max = (double)r.cycles_max / r.clock_hz;
    const uint32_t       errors = r.counts[PL_SERIAL_COUNT_PARITY];

    if (!bad_end) {
        format_time(time, sizeof time, &r, 1e-6, "us");
    }
    (void)snprintf(details, sizeof details, "bursts %d  events %u  errors %u  %s", BURSTS,
                   r.idle_events, errors, time);
    result(name,
           r.idle_events == BURSTS && r.received == BURSTS * LENGTH &&
               errors == (bad_end ? BURSTS : 0) &&
               (bad_end || (r.samples == BURSTS && min > 0.9 * character &&
                            max < 1.1 * character + HANDLER_S)),
           details);
}

/* ---- Self-tests of the target ---- */

static void self_test(const char *name, bench_command_t command)
{
    bench_request_t request = {.command = (uint32_t)command};
    bench_report_t  report;
    char            details[160] = "";

    configure(&control);
    send_request(&request);
    if (!receive_report((uint32_t)command, &report, REPORT_S)) {
        fail("no answer from the target");
    }
    /* The other tests transmit in configurations unknown to the host. */
    const bool quiet = command != BENCH_TEST_QUIET || skipped == 0u;

    if (!quiet) {
        (void)snprintf(details, sizeof details, "%zu characters received", skipped);
    } else if (report.failed_line != 0u) {
        (void)snprintf(details, sizeof details, "bench_target.c:%u", report.failed_line);
    } else if (report.samples != 0u) {
        format_time(details, sizeof details, &report, 1e-6, "us");
    }
    result(name, report.failed_line == 0u && quiet, details);
}

/* ---- Load and endurance ---- */

static void test_load(void)
{
    const run_t run = run_8n1("921600, interrupt load", 921600u, 0u);
    enum { COUNT = 100000 };
    char details[160];

    sequence(8u, tx_block, COUNT);
    run_begin(&run);
    (void)transfer(tx_block, COUNT, rx_block, sizeof rx_block);
    const bench_report_t r = run_end(&run);

    (void)snprintf(details, sizeof details, "longest handler %u cycles, %.1f us  load %.1f%%",
                   r.handler_max, r.handler_max * 1e6 / r.clock_hz, r.handler_permille / 10.0);
    result(run.name, r.received == COUNT && r.mismatches == 0u, details);
}

/* Continuous echo at 921600 baud. */
static void test_soak(double seconds)
{
    const run_t    run = run_8n1("soak 921600 echo", 921600u, BENCH_ECHO);
    const uint32_t period = bench_period(8u);
    uint64_t       sent = 0;
    uint64_t       received = 0;
    uint64_t       mismatches = 0;
    uint32_t       expected = 0;
    char           details[200];

    run_begin(&run);
    const double start = now_s();
    double       last = start;

    while (now_s() - last < DRAIN_S) {
        uint8_t      chunk[4096];
        const size_t space = pl_serial_tx_space(&port);
        const size_t room = space < sizeof chunk ? space : sizeof chunk;

        if (now_s() - start < seconds && room != 0u) {
            for (size_t i = 0; i < room; ++i) {
                chunk[i] = (uint8_t)((sent + i) % period);
            }
            sent += pl_serial_write(&port, chunk, room);
        }
        const size_t count = pl_serial_read(&port, chunk, sizeof chunk);

        for (size_t i = 0; i < count; ++i) {
            mismatches += chunk[i] != expected ? 1u : 0u;
            expected = (chunk[i] + 1u) % period;
        }
        received += count;
        if (count != 0u || !pl_serial_tx_idle(&port)) {
            last = now_s();
        }
        check_port();
        sleep_s(STEP_S);
    }
    const bench_report_t r = run_end(&run);

    (void)snprintf(details, sizeof details,
                   "%.0f s  sent %llu  target %u  returned %llu  mismatches %u and %llu  errors %u",
                   last - start, (unsigned long long)sent, r.received, (unsigned long long)received,
                   r.mismatches, (unsigned long long)mismatches, errors_total(&r));
    result(run.name,
           r.received == (uint32_t)sent && received == sent && r.mismatches == 0u &&
               mismatches == 0u && errors_total(&r) == 0u,
           details);
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        (void)fprintf(stderr, "usage: %s <device> [soak time in seconds]\n", argv[0]);
        return 2;
    }
    if (pl_serial_posix_open(&device, argv[1]) != PL_SERIAL_OK) {
        fail("device cannot be opened");
    }
    port_init(sizeof rx_ring);

    self_test("target: configuration", BENCH_TEST_CONFIG);
    self_test("target: quiet line", BENCH_TEST_QUIET);
    self_test("target: loopback, all formats", BENCH_TEST_LOOPBACK);
    self_test("target: receive ring full, 9N1", BENCH_TEST_FULL);
    self_test("target: interrupts disabled", BENCH_TEST_POLL);
    self_test("target: copy interrupted", BENCH_TEST_PREEMPT);
    self_test("target: events and flags", BENCH_TEST_FLAGS);
    self_test("target: transmit discard", BENCH_TEST_DISCARD);
    self_test("target: stop and restart", BENCH_TEST_RESTART);
    self_test("target: transmitter idle event", BENCH_TEST_TX_IDLE);
    self_test("target: modem lines", BENCH_TEST_LINES);
    self_test("target: receive flow control", BENCH_TEST_FLOW);
    self_test("target: transmit flow control", BENCH_TEST_CTS);
    self_test("target: RS-485", BENCH_TEST_RS485);
    self_test("target: faults", BENCH_TEST_FAULT);
    self_test("target: delayed write", BENCH_TEST_DELAY);
    self_test("target: reading in the callback", BENCH_TEST_CALLBACK);
    self_test("target: transmit discard, twice", BENCH_TEST_DISCARDS);
    self_test("target: random operations", BENCH_TEST_RANDOM);

    static const struct {
        const char *name;
        uint32_t    baud;
        size_t      count;
    } echoes[] = {
        {"echo 9600 8N1", 9600u, 1000},       {"echo 115200 8N1", 115200u, 20000},
        {"echo 460800 8N1", 460800u, 50000},  {"echo 921600 8N1", 921600u, 100000},
        {"echo 921600 8N1", 921600u, 100000}, {"echo 921600 8N1", 921600u, 100000},
    };

    for (size_t i = 0; i < sizeof echoes / sizeof echoes[0]; ++i) {
        const run_t run = run_8n1(echoes[i].name, echoes[i].baud, BENCH_ECHO);
        test_echo(&run, echoes[i].count);
    }
    test_formats();
    test_9_bits(false);
    test_9_bits(true);
    test_load();
    test_latency(1000u, false);
    test_latency(4000u, true);
    test_callback("callback reads", false, 0u);
    test_callback("callback reads, interrupts off", false, 1000u);
    test_callback("callback reads, restarts", true, 0u);
    test_full_ring();
    test_host_not_reading(run_8n1("host not reading, 4000", 115200u, BENCH_ECHO), 4000);
    test_host_not_reading(run_8n1("host not reading, 20000", 115200u, BENCH_ECHO), 20000);
    test_host_not_reading(run_8n1("host not reading, 60000", 460800u, BENCH_ECHO), 60000);
    test_break();

    static const parity_test_t parity_tests[] = {
        {"parity errors 115200", 115200u, 0u, 20000, 500, 0u},
        {"parity errors 115200, all", 115200u, 0u, 20000, 1, 0u},
        {"parity errors 921600", 921600u, 0u, 100000, 100, 0u},
        {"parity errors 921600, all", 921600u, 0u, 60000, 1, 0u},
        {"parity errors 921600, echo", 921600u, BENCH_ECHO, 100000, 25, 0u},
        {"parity errors 921600, late", 921600u, BENCH_ECHO, 100000, 25, 500u},
    };

    for (size_t i = 0; i < sizeof parity_tests / sizeof parity_tests[0]; ++i) {
        test_parity_errors(&parity_tests[i]);
    }
    test_parity_8_bits(PL_SERIAL_PARITY_EVEN);
    test_parity_8_bits(PL_SERIAL_PARITY_ODD);

    static const uint32_t bauds[] = {19200u, 115200u, 460800u, 576000u, 921600u};

    for (size_t i = 0; i < sizeof bauds / sizeof bauds[0]; ++i) {
        test_rx_idle(bauds[i], false);
        test_rx_idle(bauds[i], true);
    }
    if (argc > 2) {
        test_soak(strtod(argv[2], NULL));
    }
    printf("%u failed\n", failures);
    pl_serial_stop(&port);
    pl_serial_posix_close(&device);
    return failures == 0u ? 0 : 1;
}
