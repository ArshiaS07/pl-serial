/**
 * @file  bench_target.c
 * @brief Test firmware for the hardware test bench: request handling, data transfer and self-tests.
 *
 * The self-tests use the single-wire half-duplex mode of the USART, which connects the transmitter
 * to the receiver (RM0090 Rev 23 section 30.3.10). The modem lines are not connected; inputs are
 * driven by the pull-up and pull-down resistors of the pins.
 */
#include "bench_target.h"
#include "bench_protocol.h"
#include "main.h"
#include "pl_serial.h"
#include "pl_serial_backend.h"
#include "pl_serial_stm32.h"
#include "usart.h"

#include <stdatomic.h>
#include <string.h>

/* Fails a self-test with the current source line. */
#define EXPECT(condition)                                                                          \
    do {                                                                                           \
        if (!(condition)) {                                                                        \
            return __LINE__;                                                                       \
        }                                                                                          \
    } while (0)

/* Characters per frame with 8N1: start bit, 8 data bits, stop bit. */
#define FRAME_BITS_8N1 10u

/* Start of the CCM RAM, not accessible to the DMA controllers (RM0090 Rev 23 section 2.3.1). */
#define CCM_RAM ((uint8_t *)CCMDATARAM_BASE)

enum { EVENT_KINDS = 6, CHUNK = 64 };

/* Written by the notification callback, read and cleared by the main loop. */
typedef struct {
    atomic_uint count[EVENT_KINDS]; /* occurrences per event bit */
    atomic_uint time[EVENT_KINDS];  /* cycle counter at the last occurrence */
} events_t;

/* Written by the interrupt handlers, read and cleared by the main loop. */
typedef struct {
    atomic_uint start;
    atomic_uint longest;
    atomic_uint total;
} handler_time_t;

typedef struct {
    uint32_t samples;
    uint32_t min;
    uint32_t max;
    uint32_t sum;
} statistics_t;

static const pl_serial_config_t control = {.baud = BENCH_BAUD, .data_bits = 8u};

static _Alignas(uint16_t) uint8_t rx_ring[BENCH_RX_RING];
static _Alignas(uint16_t) uint8_t tx_ring[1024];
static _Alignas(uint16_t) uint8_t rx_buffer[BENCH_RX_BUFFER];

static pl_serial_stm32_t backend;
static pl_serial_port_t  port;
static events_t          events;
static handler_time_t    handler_time;

/* ---- Time ---- */

static uint32_t cycles(void)
{
    return DWT->CYCCNT;
}

static uint32_t us_to_cycles(uint32_t us)
{
    return us * (SystemCoreClock / 1000000u);
}

static void wait_us(uint32_t us)
{
    const uint32_t start = cycles();

    while (cycles() - start < us_to_cycles(us)) {
    }
}

/* Returns the duration of a number of bits in cycles. */
static uint32_t bits_to_cycles(uint32_t bits, uint32_t baud)
{
    return (uint32_t)((uint64_t)bits * SystemCoreClock / baud);
}

static void statistics_add(statistics_t *s, uint32_t value)
{
    s->min = s->samples == 0u || value < s->min ? value : s->min;
    s->max = value > s->max ? value : s->max;
    s->sum += value;
    ++s->samples;
}

static void statistics_report(const statistics_t *s, bench_report_t *report)
{
    report->samples = s->samples;
    report->cycles_min = s->min;
    report->cycles_max = s->max;
    report->cycles_sum = s->sum;
}

void bench_handler_enter(void)
{
    atomic_store_explicit(&handler_time.start, cycles(), memory_order_relaxed);
}

void bench_handler_exit(void)
{
    const uint32_t duration =
        cycles() - atomic_load_explicit(&handler_time.start, memory_order_relaxed);

    if (duration > atomic_load_explicit(&handler_time.longest, memory_order_relaxed)) {
        atomic_store_explicit(&handler_time.longest, duration, memory_order_relaxed);
    }
    (void)atomic_fetch_add_explicit(&handler_time.total, duration, memory_order_relaxed);
}

/* ---- Events ---- */

static void record_events(void *ctx, uint32_t bits)
{
    events_t *e = ctx;

    for (unsigned i = 0; i < EVENT_KINDS; ++i) {
        if ((bits & (1u << i)) != 0u) {
            atomic_store(&e->time[i], cycles());
            (void)atomic_fetch_add(&e->count[i], 1u);
        }
    }
}

static unsigned event_index(uint32_t event)
{
    unsigned i = 0u;

    while ((event >> i) != 1u) {
        ++i;
    }
    return i;
}

static uint32_t event_count(uint32_t event)
{
    return atomic_load(&events.count[event_index(event)]);
}

static uint32_t event_time(uint32_t event)
{
    return atomic_load(&events.time[event_index(event)]);
}

static void events_clear(void)
{
    for (unsigned i = 0; i < EVENT_KINDS; ++i) {
        atomic_store(&events.count[i], 0u);
    }
}

/* ---- Port ---- */

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    pl_serial_stm32_exti_callback(&backend, pin);
}

void bench_uart_irq_handler(void)
{
    pl_serial_stm32_irq_handler(&backend);
}

/* Initializes the port with a function table, pl_serial_stm32 or a modified copy of it. */
static void port_attach(const pl_serial_backend_t *table, uint8_t *tx, size_t tx_size)
{
    const pl_serial_buffers_t buffers = {
        .rx = rx_ring, .rx_size = sizeof rx_ring, .tx = tx, .tx_size = tx_size};

    pl_serial_init(&port, table, &backend, &buffers);
    pl_serial_callback_set(&port,
                           PL_SERIAL_EVENT_RX | PL_SERIAL_EVENT_RX_IDLE | PL_SERIAL_EVENT_TX_IDLE |
                               PL_SERIAL_EVENT_ERROR | PL_SERIAL_EVENT_FAULT |
                               PL_SERIAL_EVENT_LINES,
                           record_events, &events);
}

/* Initializes the port with the given DMA buffer and transmit ring. */
static pl_serial_status_t port_init(uint8_t *dma_buffer, uint8_t *tx, size_t tx_size)
{
    const pl_serial_stm32_hw_t hw = {
        .huart = &huart3,
        .rx_buffer = dma_buffer,
        .rx_buffer_size = BENCH_RX_BUFFER,
        .dtr = {SERIAL_DTR_GPIO_Port, SERIAL_DTR_Pin},
        .rts = {SERIAL_RTS_GPIO_Port, SERIAL_RTS_Pin},
        .cts = {SERIAL_CTS_GPIO_Port, SERIAL_CTS_Pin},
        .dsr = {SERIAL_DSR_GPIO_Port, SERIAL_DSR_Pin},
        .dcd = {SERIAL_DCD_GPIO_Port, SERIAL_DCD_Pin},
        .ri = {SERIAL_RI_GPIO_Port, SERIAL_RI_Pin},
        .de = {SERIAL_DE_GPIO_Port, SERIAL_DE_Pin},
    };
    const pl_serial_status_t status = pl_serial_stm32_init(&backend, &hw);

    if (status == PL_SERIAL_OK) {
        port_attach(&pl_serial_stm32, tx, tx_size);
    }
    return status;
}

static pl_serial_status_t port_init_default(void)
{
    return port_init(rx_buffer, tx_ring, sizeof tx_ring);
}

static void port_stop(void)
{
    if (pl_serial_running(&port)) {
        pl_serial_stop(&port);
    }
}

/* Configures and starts the port. */
static pl_serial_status_t port_run(const pl_serial_config_t *config)
{
    port_stop();
    pl_serial_status_t status = pl_serial_configure(&port, config);

    events_clear();
    if (status == PL_SERIAL_OK) {
        status = pl_serial_start(&port);
    }
    return status;
}

/* Configures and starts the port with the transmitter connected to the receiver. */
static pl_serial_status_t port_run_loopback(const pl_serial_config_t *config)
{
    port_stop();
    pl_serial_status_t status = pl_serial_configure(&port, config);

    if (status == PL_SERIAL_OK) {
        SET_BIT(huart3.Instance->CR3, USART_CR3_HDSEL);
        wait_us(bits_to_cycles(20u, config->baud) / us_to_cycles(1u) + 1u);
        events_clear();
        status = pl_serial_start(&port);
    }
    return status;
}

/* Waits for the end of transmission. Returns false on timeout. */
static bool wait_tx_idle(uint32_t timeout_ms)
{
    const uint32_t start = HAL_GetTick();

    while (!pl_serial_tx_idle(&port)) {
        if (HAL_GetTick() - start > timeout_ms) {
            return false;
        }
    }
    return true;
}

/* Waits for a number of received characters. Returns false on timeout. */
static bool wait_rx(size_t count, uint32_t timeout_ms)
{
    const uint32_t start = HAL_GetTick();

    while (pl_serial_rx_count(&port) < count) {
        if (HAL_GetTick() - start > timeout_ms) {
            return false;
        }
    }
    return true;
}

/* Returns true if no error has been counted. */
static bool no_errors(void)
{
    pl_serial_stats_t stats;

    pl_serial_stats(&port, &stats);
    for (size_t i = 0; i < PL_SERIAL_COUNTS; ++i) {
        if (stats.count[i] != 0u) {
            return false;
        }
    }
    return true;
}

static uint32_t count_of(pl_serial_count_t kind)
{
    pl_serial_stats_t stats;

    pl_serial_stats(&port, &stats);
    return stats.count[kind];
}

/* Adds the error counters and the fault of the port to a report. */
static void errors_report(bench_report_t *report)
{
    pl_serial_stats_t stats;

    pl_serial_stats(&port, &stats);
    for (size_t i = 0; i < PL_SERIAL_COUNTS; ++i) {
        report->counts[i] += stats.count[i];
    }
    report->fault |= pl_serial_fault(&port) != PL_SERIAL_OK ? 1u : 0u;
}

/* ---- Data transfer controlled by the host ---- */

typedef struct {
    uint32_t received;
    uint32_t mismatches;
    uint32_t expected;
} sequence_t;

/* Compares received characters with the test sequence. */
static void sequence_check(sequence_t *s, const void *chars, size_t count,
                           const bench_request_t *request)
{
    const uint32_t period = bench_period(request->data_bits == 9u ? 8u : request->data_bits);
    const uint32_t bit8 = (request->flags & BENCH_BIT8) != 0u ? 0x100u : 0u;

    for (size_t i = 0; i < count; ++i) {
        const uint32_t value =
            request->data_bits == 9u ? ((const uint16_t *)chars)[i] : ((const uint8_t *)chars)[i];

        if (value != (s->expected | bit8)) {
            ++s->mismatches;
            s->expected = (value & 0xFFu) % period;
        }
        s->expected = (s->expected + 1u) % period;
    }
    s->received += (uint32_t)count;
}

/* Keeps interrupts disabled for a time. */
static void block_interrupts(uint32_t us)
{
    __disable_irq();
    wait_us(us);
    __enable_irq();
}

/*
 * Reads, checks and optionally returns received characters, at most one receive ring. Returns false if
 * there are none.
 */
static bool process_received(const bench_request_t *request, sequence_t *sequence)
{
    static uint16_t chunk[CHUNK];
    const bool      echo = (request->flags & BENCH_ECHO) != 0u;
    const uint32_t  before = sequence->received;

    while (sequence->received - before < BENCH_RX_RING) {
        const size_t space = echo ? pl_serial_tx_space(&port) : CHUNK;
        const size_t count = pl_serial_read(&port, chunk, space < CHUNK ? space : CHUNK);

        if (count == 0u) {
            return sequence->received != before;
        }
        if (echo) {
            (void)pl_serial_write(&port, chunk, count);
        }
        sequence_check(sequence, chunk, count, request);
    }
    return true;
}

/* Waits up to 10 ms for a burst and measures the time from its last character to the idle event. */
static void measure_idle_event(statistics_t *delay)
{
    const uint32_t before = event_count(PL_SERIAL_EVENT_RX_IDLE);
    const uint32_t start = cycles();
    uint32_t       position = __HAL_DMA_GET_COUNTER(huart3.hdmarx);
    uint32_t       last_char = start;

    for (;;) {
        const uint32_t time = cycles();
        const uint32_t now = __HAL_DMA_GET_COUNTER(huart3.hdmarx);

        if (event_count(PL_SERIAL_EVENT_RX_IDLE) != before) {
            break;
        }
        if (now != position) {
            position = now;
            last_char = time;
        } else if (last_char == start && time - start > us_to_cycles(10000u)) {
            return;
        }
    }
    statistics_add(delay, event_time(PL_SERIAL_EVENT_RX_IDLE) - last_char);
}

static pl_serial_config_t requested_config(const bench_request_t *request)
{
    return (pl_serial_config_t){
        .baud = request->baud,
        .data_bits = (uint8_t)request->data_bits,
        .parity = (pl_serial_parity_t)request->parity,
        .stop_bits = (pl_serial_stop_bits_t)request->stop_bits,
    };
}

static void run_transfer(const bench_request_t *request, bench_report_t *report)
{
    const pl_serial_config_t config = requested_config(request);
    sequence_t               sequence = {0};
    statistics_t             idle_delay = {0};
    bool                     paused = request->pause_ms != 0u;

    const pl_serial_status_t status = port_run(&config);

    report->status = (uint32_t)-status;
    if (status != PL_SERIAL_OK) {
        return;
    }
    atomic_store(&handler_time.longest, 0u);
    atomic_store(&handler_time.total, 0u);
    /* Based on the cycle counter, since the HAL tick stops while interrupts are disabled. */
    uint32_t first_read = 0u;
    uint32_t last_read = cycles();

    while (cycles() - last_read <
           us_to_cycles(1000u * (sequence.received == 0u ? BENCH_START_MS : BENCH_QUIET_MS))) {
        if ((request->flags & BENCH_TIME) != 0u) {
            measure_idle_event(&idle_delay);
        }
        if (request->mask_us != 0u) {
            block_interrupts(request->mask_us);
        }
        if (paused && event_count(PL_SERIAL_EVENT_RX) != 0u) {
            HAL_Delay(request->pause_ms);
            paused = false;
        }
        if (!paused && process_received(request, &sequence)) {
            last_read = cycles();
            first_read = first_read == 0u ? last_read : first_read;
        }
    }
    errors_report(report);
    report->received = sequence.received;
    report->mismatches = sequence.mismatches;
    report->idle_events = event_count(PL_SERIAL_EVENT_RX_IDLE);
    report->error_events = event_count(PL_SERIAL_EVENT_ERROR);
    statistics_report(&idle_delay, report);
    report->handler_max = atomic_load(&handler_time.longest);
    if (last_read != first_read) {
        /* Valid for transfers shorter than one period of the cycle counter, 25 s at 168 MHz. */
        report->handler_permille = (uint32_t)((uint64_t)atomic_load(&handler_time.total) * 1000u /
                                              (last_read - first_read));
    }
}

/* ---- Reading in the callback ---- */

/*
 * Accessed by the callback while the port is running and by the application while it is stopped. The
 * atomic members are accessed by both at any time.
 */
typedef struct {
    const bench_request_t *request; /* data_bits and flags of the test sequence */
    sequence_t             sequence;
    bool                   restarted; /* the next character may be out of sequence */
    uint32_t               missed;    /* characters missing after restarts */
    atomic_uint            received;
    atomic_bool            hold; /* the callback does not read */
} reader_t;

static reader_t reader;

/*
 * Reads and compares characters until none are left. Without optimization, the loop is slower than
 * the reception at 921600 baud.
 */
static void reader_read(reader_t *r)
{
    uint16_t       chunk[CHUNK];
    const uint32_t period = bench_period(8u);
    size_t         count = pl_serial_read(&port, chunk, CHUNK);

    while (count != 0u) {
        if (r->restarted) {
            const uint32_t first = ((const uint8_t *)chunk)[0]; /* low byte of a wide character */

            r->missed += (first % period + period - r->sequence.expected) % period;
            r->sequence.expected = first % period;
            r->restarted = false;
        }
        sequence_check(&r->sequence, chunk, count, r->request);
        count = pl_serial_read(&port, chunk, CHUNK);
    }
    atomic_store(&r->received, r->sequence.received);
}

static void read_in_callback(void *ctx, uint32_t bits)
{
    reader_t *r = ctx;

    (void)bits;
    if (!atomic_load(&r->hold)) {
        reader_read(r);
    }
}

/* Resets the reader and installs it as the callback of the stopped port. */
static void reader_install(const bench_request_t *request, bool hold)
{
    reader.request = request;
    reader.sequence = (sequence_t){0};
    reader.restarted = false;
    reader.missed = 0u;
    atomic_store(&reader.received, 0u);
    atomic_store(&reader.hold, hold);
    pl_serial_callback_set(&port, PL_SERIAL_EVENT_RX, read_in_callback, &reader);
}

/* Stops the port and reads the characters that have not been reported. */
static void reader_stop(bench_report_t *report)
{
    pl_serial_stop(&port);
    reader_read(&reader);
    errors_report(report);
}

/*
 * The callback is the only reader. With BENCH_RESTART, the port is restarted at varying times while
 * the host transmits. The host does not pause, so characters are missed between stop and start.
 * They are determined from the sequence, which is unambiguous for less than one period (2.7 ms at
 * 921600 baud).
 */
static void run_callback(const bench_request_t *request, bench_report_t *report)
{
    const pl_serial_config_t config = requested_config(request);
    const uint32_t           restarts =
        (request->flags & BENCH_RESTART) != 0u ? (uint32_t)BENCH_RESTARTS : 0u;

    port_stop();
    reader_install(request, false);
    atomic_store(&handler_time.longest, 0u);
    pl_serial_status_t status = port_run(&config);
    uint32_t           received = 0u;
    uint32_t           last_read = cycles();
    uint32_t           started = last_read;

    while (status == PL_SERIAL_OK &&
           cycles() - last_read <
               us_to_cycles(1000u * (received == 0u ? BENCH_START_MS : BENCH_QUIET_MS))) {
        const uint32_t now = atomic_load(&reader.received);
        const uint32_t interval_us = 500u + report->restarts * 37u % 2000u;

        if (now != received) {
            received = now;
            last_read = cycles();
        }
        if (request->mask_us != 0u) {
            block_interrupts(request->mask_us);
        }
        if (received != 0u && report->restarts < restarts &&
            cycles() - started >= us_to_cycles(interval_us)) {
            reader_stop(report);
            reader.restarted = true;
            status = pl_serial_start(&port);
            started = cycles();
            ++report->restarts;
        }
    }
    if (status == PL_SERIAL_OK) {
        reader_stop(report);
    }
    report->status = (uint32_t)-status;
    report->received = reader.sequence.received;
    report->mismatches = reader.sequence.mismatches;
    report->missed = reader.missed;
    report->handler_max = atomic_load(&handler_time.longest);
}

/* ---- Self-tests, return the source line of the failure or 0 ---- */

/* Transmits a sequence of 1200 characters to the own receiver and compares it. */
static uint32_t loopback_transfer(const pl_serial_config_t *config)
{
    enum { TOTAL = 1200 };
    const bool     wide = config->data_bits == 9u;
    const uint32_t period = bench_period(config->data_bits);
    uint32_t       sent = 0u;
    uint32_t       received = 0u;

    EXPECT(port_run_loopback(config) == PL_SERIAL_OK);
    const uint32_t start = HAL_GetTick();

    while (received < TOTAL) {
        uint16_t       word = (uint16_t)(sent % period);
        const uint8_t  byte = (uint8_t)word;
        const uint32_t queued = sent - received;

        /* Limited to the capacity of the receive ring. */
        if (sent < TOTAL && queued < BENCH_RX_RING / 2u - CHUNK) {
            sent += (uint32_t)pl_serial_write(&port, wide ? (const void *)&word : &byte, 1u);
        }
        word = 0u;
        if (pl_serial_read(&port, &word, 1u) == 1u) {
            EXPECT(word == received % period);
            ++received;
        }
        EXPECT(HAL_GetTick() - start < 1000u);
    }
    EXPECT(wait_tx_idle(10u));
    EXPECT(no_errors());
    EXPECT(pl_serial_fault(&port) == PL_SERIAL_OK);
    return 0u;
}

static uint32_t test_config(bench_report_t *report)
{
    static const pl_serial_config_t rejected[] = {
        {.baud = 115200u, .data_bits = 5u},
        {.baud = 115200u, .data_bits = 6u, .parity = PL_SERIAL_PARITY_EVEN},
        {.baud = 115200u, .data_bits = 7u},
        {.baud = 115200u, .data_bits = 9u, .parity = PL_SERIAL_PARITY_EVEN},
        {.baud = 115200u, .data_bits = 8u, .parity = PL_SERIAL_PARITY_MARK},
        {.baud = 115200u, .data_bits = 8u, .parity = PL_SERIAL_PARITY_SPACE},
        {.baud = 115200u, .data_bits = 8u, .stop_bits = PL_SERIAL_STOP_BITS_0_5},
        {.baud = 115200u, .data_bits = 8u, .stop_bits = PL_SERIAL_STOP_BITS_1_5},
        {.baud = 115200u, .data_bits = 8u, .flow_tx = PL_SERIAL_FLOW_RTS_CTS},
        {.baud = 115200u, .data_bits = 8u, .flow_tx = PL_SERIAL_FLOW_DTR_DSR},
        {.baud = 115200u, .data_bits = 8u, .flow_tx = PL_SERIAL_FLOW_XON_XOFF},
        {.baud = 115200u, .data_bits = 8u, .flow_rx = PL_SERIAL_FLOW_DTR_DSR},
        {.baud = 115200u, .data_bits = 8u, .flow_rx = PL_SERIAL_FLOW_XON_XOFF},
        {.baud = 2800000u, .data_bits = 8u}, /* PCLK1 / 15, maximum is PCLK1 / 16 */
        {.baud = 2415000u, .data_bits = 8u}, /* nearest divider: +2.3% deviation */
        {.baud = 2530000u, .data_bits = 8u}, /* nearest divider: -2.3% deviation */
        {.baud = 640u, .data_bits = 8u},     /* PCLK1 / 65625, maximum divider is 65535 */
    };
    /* PCLK1 is 42 MHz. */
    static const struct {
        uint32_t baud;
        uint32_t divider;
    } rates[] = {
        {641u, 65523u},  /* lowest rate */
        {9600u, 4375u},  /* exact */
        {115200u, 365u}, /* 364.58 */
        {921600u, 46u},  /* 45.57 */
        {2420000u, 17u}, /* +2.1% deviation */
        {2520000u, 17u}, /* -2.0% deviation */
        {2625000u, 16u}, /* highest rate */
    };
    (void)report;

    port_stop();
    for (size_t i = 0; i < sizeof rejected / sizeof rejected[0]; ++i) {
        EXPECT(pl_serial_configure(&port, &rejected[i]) == PL_SERIAL_ERR_UNSUPPORTED);
    }
    EXPECT(HAL_RCC_GetPCLK1Freq() == 42000000u);
    for (size_t i = 0; i < sizeof rates / sizeof rates[0]; ++i) {
        const pl_serial_config_t config = {.baud = rates[i].baud, .data_bits = 8u};

        EXPECT(pl_serial_configure(&port, &config) == PL_SERIAL_OK);
        EXPECT(huart3.Instance->BRR == rates[i].divider);
    }
    const uint32_t caps =
        PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_RX_IDLE | PL_SERIAL_CAP_LINES | PL_SERIAL_CAP_RS485;

    EXPECT(pl_serial_caps(&port) == caps);

    /* CTS flow control is accepted if the generated configuration enables the pin. */
    const pl_serial_config_t cts = {
        .baud = 115200u, .data_bits = 8u, .flow_tx = PL_SERIAL_FLOW_RTS_CTS};

    huart3.Init.HwFlowCtl = UART_HWCONTROL_CTS;
    EXPECT(port_init_default() == PL_SERIAL_OK);
    EXPECT(pl_serial_configure(&port, &cts) == PL_SERIAL_OK);
    EXPECT((huart3.Instance->CR3 & (USART_CR3_CTSE | USART_CR3_RTSE)) == USART_CR3_CTSE);
    EXPECT(pl_serial_configure(&port, &control) == PL_SERIAL_OK);
    EXPECT((huart3.Instance->CR3 & (USART_CR3_CTSE | USART_CR3_RTSE)) == 0u);
    huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;

    /* RTS flow control does not use the RTS output of the UART. */
    const pl_serial_config_t rts = {
        .baud = 115200u, .data_bits = 8u, .flow_rx = PL_SERIAL_FLOW_RTS_CTS};

    EXPECT(pl_serial_configure(&port, &rts) == PL_SERIAL_OK);
    EXPECT((huart3.Instance->CR3 & (USART_CR3_CTSE | USART_CR3_RTSE)) == 0u);

    /* Without modem lines and driver enable. */
    const pl_serial_stm32_hw_t minimal = {
        .huart = &huart3, .rx_buffer = rx_buffer, .rx_buffer_size = sizeof rx_buffer};

    EXPECT(pl_serial_stm32_init(&backend, &minimal) == PL_SERIAL_OK);
    EXPECT(pl_serial_caps(&port) == (PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_RX_IDLE));
    EXPECT(pl_serial_lines_available(&port) == 0u);
    EXPECT(pl_serial_configure(&port, &rts) == PL_SERIAL_ERR_UNSUPPORTED);
    EXPECT(loopback_transfer(&control) == 0u);
    port_stop();
    EXPECT(port_init_default() == PL_SERIAL_OK);
    EXPECT(pl_serial_configure(&port, &control) == PL_SERIAL_OK);

    /* Stop bits cannot be observed by the receiver. */
    const pl_serial_config_t two_stop_bits = {
        .baud = 115200u, .data_bits = 8u, .stop_bits = PL_SERIAL_STOP_BITS_2};

    EXPECT((huart3.Instance->CR2 & USART_CR2_STOP) == 0u);
    EXPECT(pl_serial_configure(&port, &two_stop_bits) == PL_SERIAL_OK);
    EXPECT((huart3.Instance->CR2 & USART_CR2_STOP) == USART_CR2_STOP_1);

    /* DMA streams that are not configured as required are rejected. */
    DMA_HandleTypeDef *const rx = huart3.hdmarx;
    DMA_HandleTypeDef *const tx = huart3.hdmatx;

    rx->Init.Mode = DMA_NORMAL;
    EXPECT(port_init_default() == PL_SERIAL_ERR_UNSUPPORTED);
    rx->Init.Mode = DMA_CIRCULAR;
    rx->Init.FIFOMode = DMA_FIFOMODE_ENABLE;
    EXPECT(port_init_default() == PL_SERIAL_ERR_UNSUPPORTED);
    rx->Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    tx->Init.Mode = DMA_CIRCULAR;
    EXPECT(port_init_default() == PL_SERIAL_ERR_UNSUPPORTED);
    tx->Init.Mode = DMA_NORMAL;
    huart3.hdmatx = NULL;
    EXPECT(port_init_default() == PL_SERIAL_ERR_UNSUPPORTED);
    huart3.hdmatx = tx;
    EXPECT(port_init_default() == PL_SERIAL_OK);
    return 0u;
}

/* The host verifies that no character is received. */
static uint32_t test_quiet(bench_report_t *report)
{
    (void)report;

    for (unsigned i = 0; i < 50u; ++i) {
        EXPECT(port_run(&control) == PL_SERIAL_OK);
        wait_us(1000u);
        port_stop();
        wait_us(1000u);
    }
    return 0u;
}

static uint32_t test_loopback(bench_report_t *report)
{
    static const struct {
        uint8_t            data_bits;
        pl_serial_parity_t parity;
    } formats[] = {
        {7u, PL_SERIAL_PARITY_EVEN}, {7u, PL_SERIAL_PARITY_ODD}, {8u, PL_SERIAL_PARITY_NONE},
        {8u, PL_SERIAL_PARITY_EVEN}, {8u, PL_SERIAL_PARITY_ODD}, {9u, PL_SERIAL_PARITY_NONE},
    };
    static const uint32_t bauds[] = {115200u, 921600u};
    (void)report;

    for (size_t b = 0; b < sizeof bauds / sizeof bauds[0]; ++b) {
        for (size_t f = 0; f < sizeof formats / sizeof formats[0]; ++f) {
            for (unsigned two = 0; two < 2u; ++two) {
                const pl_serial_config_t config = {
                    .baud = bauds[b],
                    .data_bits = formats[f].data_bits,
                    .parity = formats[f].parity,
                    .stop_bits = two != 0u ? PL_SERIAL_STOP_BITS_2 : PL_SERIAL_STOP_BITS_1,
                };
                const uint32_t line = loopback_transfer(&config);

                if (line != 0u) {
                    return line;
                }
            }
        }
    }
    return 0u;
}

/* Receive ring full with 9 data bits: characters are counted, not bytes. */
static uint32_t test_full_9_bits(bench_report_t *report)
{
    enum { CAPACITY = BENCH_RX_RING / 2, EXCESS = 100 };
    const pl_serial_config_t config = {.baud = 921600u, .data_bits = 9u};
    uint32_t                 sent = 0u;
    (void)report;

    EXPECT(port_run_loopback(&config) == PL_SERIAL_OK);
    while (sent < CAPACITY + EXCESS) {
        const uint16_t c = (uint16_t)(sent % 512u);

        sent += pl_serial_write_all(&port, &c, 1u) ? 1u : 0u;
    }
    EXPECT(wait_tx_idle(100u));
    wait_us(100u);
    EXPECT(count_of(PL_SERIAL_COUNT_RX_FULL) == EXCESS);
    EXPECT(count_of(PL_SERIAL_COUNT_OVERRUN) == 0u);
    EXPECT(event_count(PL_SERIAL_EVENT_ERROR) != 0u);
    EXPECT(pl_serial_rx_count(&port) == CAPACITY);
    for (uint32_t i = 0u; i < CAPACITY; ++i) {
        uint16_t c = 0u;

        EXPECT(pl_serial_read(&port, &c, 1u) == 1u);
        EXPECT(c == i % 512u);
    }
    return 0u;
}

static uint32_t test_poll(bench_report_t *report)
{
    const uint32_t char_us = 1000000u * FRAME_BITS_8N1 / BENCH_BAUD + 1u;
    uint8_t        data[2 * BENCH_RX_BUFFER];
    (void)report;

    /* No event without reception, also after the UART has been enabled. */
    EXPECT(port_run(&control) == PL_SERIAL_OK);
    wait_us(5u * char_us);
    for (unsigned i = 0; i < EVENT_KINDS; ++i) {
        EXPECT(atomic_load(&events.count[i]) == 0u);
    }

    memset(data, 0x55, sizeof data);
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);

    /* Characters are available before any interrupt has been served. */
    __disable_irq();
    (void)pl_serial_write(&port, data, 5u);
    wait_us(8u * char_us);
    const size_t available = pl_serial_rx_count(&port);
    const bool   reported = event_count(PL_SERIAL_EVENT_RX) != 0u;

    __enable_irq();
    EXPECT(available == 5u);
    EXPECT(!reported);
    wait_us(char_us);
    EXPECT(event_count(PL_SERIAL_EVENT_RX) == 1u);
    EXPECT(event_count(PL_SERIAL_EVENT_RX_IDLE) == 1u);
    EXPECT(pl_serial_read(&port, data, sizeof data) == 5u);
    EXPECT(no_errors());

    /* The transfer wraps around the DMA buffer without interrupts: characters lost and counted. */
    __disable_irq();
    (void)pl_serial_write(&port, data, BENCH_RX_BUFFER + BENCH_RX_BUFFER / 4u);
    wait_us((BENCH_RX_BUFFER + BENCH_RX_BUFFER / 4u + 4u) * char_us);
    __enable_irq();
    EXPECT(wait_tx_idle(10u));
    wait_us(2u * char_us);
    EXPECT(count_of(PL_SERIAL_COUNT_OVERRUN) != 0u);
    EXPECT(event_count(PL_SERIAL_EVENT_ERROR) != 0u);
    EXPECT(pl_serial_rx_count(&port) < BENCH_RX_BUFFER);
    pl_serial_rx_discard(&port);
    EXPECT(pl_serial_rx_count(&port) == 0u);

    /* DMA requests disabled during three characters: the USART reports an overrun. */
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    __disable_irq();
    CLEAR_BIT(huart3.Instance->CR3, USART_CR3_DMAR);
    (void)pl_serial_write(&port, data, 3u);
    wait_us(4u * char_us);
    SET_BIT(huart3.Instance->CR3, USART_CR3_DMAR);
    __enable_irq();
    wait_us(2u * char_us);
    EXPECT(count_of(PL_SERIAL_COUNT_OVERRUN) == 1u);
    EXPECT(event_count(PL_SERIAL_EVENT_ERROR) == 1u);
    EXPECT(pl_serial_rx_count(&port) == 1u);
    return 0u;
}

/* Events and flags. Framing errors are generated by breaks transmitted to the own receiver. */
static uint32_t test_flags(bench_report_t *report)
{
    enum { BREAKS = 2000, HALF = BENCH_RX_BUFFER / 2 };
    static const uint8_t     data[HALF + 8] = {0};
    const pl_serial_config_t fast = {.baud = 921600u, .data_bits = 8u};
    const uint32_t           char_us = 1000000u * FRAME_BITS_8N1 / BENCH_BAUD + 1u;
    (void)report;

    /* Half a DMA buffer of characters is reported before the end of the stream. */
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    EXPECT(pl_serial_write_all(&port, data, sizeof data));
    wait_us((HALF + 4u) * char_us);
    EXPECT(event_count(PL_SERIAL_EVENT_RX) == 1u);
    EXPECT(event_count(PL_SERIAL_EVENT_RX_IDLE) == 0u);
    EXPECT(wait_tx_idle(10u));

    /* An error is reported before the end of the stream. */
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    SET_BIT(huart3.Instance->CR1, USART_CR1_SBK);
    wait_us(char_us / 2u);
    EXPECT(pl_serial_write_all(&port, data, 8u));
    wait_us(4u * char_us);
    EXPECT(event_count(PL_SERIAL_EVENT_ERROR) == 1u);
    EXPECT(event_count(PL_SERIAL_EVENT_RX_IDLE) == 0u);
    EXPECT(wait_tx_idle(10u));

    /*
     * The status register is read at the time of the error, varied in steps of one cycle. The next
     * access to the data register clears the flag, whether or not the read has returned it.
     */
    EXPECT(port_run_loopback(&fast) == PL_SERIAL_OK);
    const uint32_t bit = huart3.Instance->BRR * (HAL_RCC_GetHCLKFreq() / HAL_RCC_GetPCLK1Freq());

    for (uint32_t i = 0u; i < BREAKS; ++i) {
        /* One character and the break up to the middle of its stop bit: 19.5 bits. */
        const uint32_t delay = 39u * bit / 2u - 100u + i % 200u;

        huart3.Instance->DR = 0u;
        while (READ_BIT(huart3.Instance->SR, USART_SR_TXE) == 0u) {
        }
        const uint32_t start = cycles();

        SET_BIT(huart3.Instance->CR1, USART_CR1_SBK);
        while (cycles() - start < delay) {
        }
        (void)huart3.Instance->SR;
        while (cycles() - start < 32u * bit) {
        }
        EXPECT(count_of(PL_SERIAL_COUNT_FRAMING) == i + 1u);
        pl_serial_rx_discard(&port);
    }
    return 0u;
}

/* Discards a transmission of three characters after a delay in cycles. */
static uint32_t discard_after(uint32_t delay)
{
    const uint32_t before = event_count(PL_SERIAL_EVENT_TX_IDLE);
    const uint32_t start = cycles();

    EXPECT(pl_serial_write_all(&port, "DEF", 3u));
    while (cycles() - start < delay) {
    }
    pl_serial_tx_discard(&port);
    EXPECT(wait_tx_idle(2u));
    EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == before + 1u);
    pl_serial_rx_discard(&port);
    return 0u;
}

/* Time of the handler below in microseconds. */
static uint32_t preemption_us;

/* Interrupts the handlers of the port. */
void TIM7_IRQHandler(void)
{
    TIM7->SR = 0u;
    wait_us(preemption_us);
}

/* Starts TIM7 to request one interrupt after a delay. */
static void preempt_after(uint32_t delay_ns)
{
    const uint32_t mhz = 2u * HAL_RCC_GetPCLK1Freq() / 1000000u; /* APB1 timer clock */

    TIM7->ARR = delay_ns * mhz / 1000u;
    TIM7->CNT = 0u;
    TIM7->SR = 0u;
    TIM7->DIER = TIM_DIER_UIE;
    TIM7->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
}

/*
 * A handler of higher priority interrupts the copy of the first half of the DMA buffer until the
 * DMA controller has overwritten parts of it. The start is varied in steps of 0.1 us. Every
 * transfer with incorrect data must have an overrun.
 */
static uint32_t test_preemption(bench_report_t *report)
{
    enum { CHARS = 700, HALF = BENCH_RX_BUFFER / 2, LEAD = 4, STEPS = 200 };
    static uint8_t           data[CHARS];
    const pl_serial_config_t fast = {.baud = 921600u, .data_bits = 8u};
    const uint32_t           char_ns = 1000000000u / (fast.baud / FRAME_BITS_8N1);
    unsigned                 incorrect = 0u;
    uint32_t                 line = 0u;
    (void)report;

    __HAL_RCC_TIM7_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 1u, 0u);
    HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 1u, 0u);
    HAL_NVIC_SetPriority(USART3_IRQn, 1u, 0u);
    HAL_NVIC_SetPriority(TIM7_IRQn, 0u, 0u);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
    preemption_us = (BENCH_RX_BUFFER - 16u) * char_ns / 1000u;

    for (uint32_t step = 0u; step < STEPS && line == 0u; ++step) {
        for (size_t i = 0u; i < CHARS; ++i) {
            data[i] = (uint8_t)(i % 251u);
        }
        if (port_run_loopback(&fast) != PL_SERIAL_OK || !pl_serial_write_all(&port, data, CHARS)) {
            line = __LINE__;
            break;
        }
        while (__HAL_DMA_GET_COUNTER(huart3.hdmarx) > BENCH_RX_BUFFER - (HALF - LEAD)) {
        }
        preempt_after(LEAD * char_ns + 100u * step);
        if (!wait_tx_idle(20u)) {
            line = __LINE__;
        }
        wait_us(50u);
        const size_t count = pl_serial_read(&port, data, CHARS);
        bool         correct = count == CHARS;

        for (size_t i = 0u; i < count; ++i) {
            correct = correct && data[i] == i % 251u;
        }
        if (!correct) {
            ++incorrect;
            if (count_of(PL_SERIAL_COUNT_OVERRUN) == 0u) {
                line = __LINE__;
            }
        }
    }
    HAL_NVIC_DisableIRQ(TIM7_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 0u, 0u);
    HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 0u, 0u);
    HAL_NVIC_SetPriority(USART3_IRQn, 0u, 0u);
    if (line == 0u) {
        EXPECT(incorrect != 0u); /* the condition has occurred */
    }
    return line;
}

static uint32_t test_discard(bench_report_t *report)
{
    const pl_serial_config_t slow = {.baud = 9600u, .data_bits = 8u};
    const uint32_t           char_us = 1000000u * FRAME_BITS_8N1 / 9600u;
    uint8_t                  data[200];
    (void)report;

    memset(data, 0x11, sizeof data);
    EXPECT(port_run_loopback(&slow) == PL_SERIAL_OK);
    pl_serial_tx_discard(&port); /* no effect on an idle transmitter */
    EXPECT(pl_serial_tx_idle(&port));
    EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 0u);

    /* After the discard: at most the shift register and the data register are transmitted. */
    EXPECT(pl_serial_write(&port, data, sizeof data) == sizeof data);
    wait_us(10u * char_us + char_us / 2u);
    pl_serial_tx_discard(&port);
    EXPECT(pl_serial_tx_space(&port) == sizeof tx_ring);
    EXPECT(!pl_serial_tx_idle(&port));
    EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 0u);
    EXPECT(wait_tx_idle(10u));
    EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 1u);
    wait_us(2u * char_us);
    const size_t received = pl_serial_read(&port, data, sizeof data);

    EXPECT(received == 11u || received == 12u);

    /* Characters queued after a discard are transmitted. */
    EXPECT(pl_serial_write(&port, data, 50u) == 50u);
    pl_serial_tx_discard(&port);
    EXPECT(pl_serial_write_all(&port, "AB", 2u));
    EXPECT(wait_tx_idle(20u));
    EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 2u);
    wait_us(2u * char_us);
    const size_t count = pl_serial_read(&port, data, sizeof data);

    EXPECT(count >= 2u && count <= 4u);
    EXPECT(memcmp(&data[count - 2u], "AB", 2u) == 0);

    /*
     * Discard at different points of a transmission, in steps of 1/16 bit: from the third character
     * to 15 bits after the end, then repeatedly during the first 1.5 bits after the end. The start
     * of a transmission varies by up to one bit.
     */
    const uint32_t frame = bits_to_cycles(FRAME_BITS_8N1, BENCH_BAUD);

    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    for (uint32_t i = 0u; i < 1200u; ++i) {
        const uint32_t steps = i < 400u ? i : FRAME_BITS_8N1 * 16u + i % 24u;
        const uint32_t line = discard_after(2u * frame + bits_to_cycles(steps, 16u * BENCH_BAUD));

        if (line != 0u) {
            return line;
        }
    }
    EXPECT(no_errors());
    return 0u;
}

static uint32_t test_restart(bench_report_t *report)
{
    const uint32_t char_us = 1000000u * FRAME_BITS_8N1 / BENCH_BAUD + 1u;
    uint8_t        data[300];
    (void)report;

    /* Stopped at different points of the transfer; no character of it appears after the start. */
    for (uint32_t delay = 0u; delay < 60u; ++delay) {
        memset(data, 0x22, sizeof data);
        EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
        EXPECT(pl_serial_write(&port, data, sizeof data) == sizeof data);
        wait_us(delay * 37u);
        pl_serial_stop(&port);
        const uint32_t reported = event_count(PL_SERIAL_EVENT_RX);

        wait_us(3u * char_us); /* characters still in the UART: three character times */
        EXPECT(event_count(PL_SERIAL_EVENT_RX) == reported);
        EXPECT(pl_serial_start(&port) == PL_SERIAL_OK);
        EXPECT(pl_serial_tx_idle(&port));
        EXPECT(pl_serial_write_all(&port, "C", 1u));
        EXPECT(wait_rx(1u, 10u));
        EXPECT(wait_tx_idle(10u));
        EXPECT(pl_serial_read(&port, data, sizeof data) == 1u);
        EXPECT(data[0] == (uint8_t)'C');
        EXPECT(no_errors());
    }

    /* Characters received before the stop remain readable, although no event has occurred. */
    for (size_t i = 0u; i < 20u; ++i) {
        data[i] = (uint8_t)i;
    }
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    EXPECT(pl_serial_write_all(&port, data, 20u));
    wait_us(10u * char_us + char_us / 2u);
    const uint32_t stored = BENCH_RX_BUFFER - __HAL_DMA_GET_COUNTER(huart3.hdmarx);

    EXPECT(event_count(PL_SERIAL_EVENT_RX) == 0u);
    pl_serial_stop(&port);
    memset(data, 0xFF, sizeof data);
    const size_t count = pl_serial_read(&port, data, sizeof data);

    EXPECT(stored >= 9u && (count == stored || count == stored + 1u));
    for (size_t i = 0u; i < count; ++i) {
        EXPECT(data[i] == i);
    }
    EXPECT(no_errors());

    /* An interrupt requested while the port is being stopped does not block the program. */
    SET_BIT(huart3.Instance->CR3, USART_CR3_EIE | USART_CR3_DMAR);
    SET_BIT(huart3.Instance->CR1, USART_CR1_SBK);
    wait_us(3u * char_us);
    EXPECT((huart3.Instance->CR3 & USART_CR3_EIE) == 0u);
    CLEAR_BIT(huart3.Instance->CR3, USART_CR3_DMAR);
    SET_BIT(huart3.Instance->CR1, USART_CR1_IDLEIE | USART_CR1_TCIE);
    wait_us(char_us);
    EXPECT((huart3.Instance->CR1 & (USART_CR1_IDLEIE | USART_CR1_TCIE)) == 0u);

    /* Stopped after the DMA buffer has been overwritten without interrupts: the loss is counted. */
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    EXPECT(pl_serial_write(&port, data, sizeof data) == sizeof data);
    HAL_NVIC_DisableIRQ(DMA1_Stream1_IRQn);
    HAL_NVIC_DisableIRQ(USART3_IRQn);
    wait_us((sizeof data + 2u) * char_us);
    pl_serial_stop(&port);
    HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    EXPECT(count_of(PL_SERIAL_COUNT_OVERRUN) == 1u);

    /* The UART is released and initialized again by the application. */
    EXPECT(HAL_UART_DeInit(&huart3) == HAL_OK);
    EXPECT(pl_serial_start(&port) == PL_SERIAL_ERR_IO);
    MX_USART3_UART_Init();
    return loopback_transfer(&control);
}

/*
 * A port is restarted while the last character leaves the UART, at varying times. The end of this
 * character is not reported as the end of the next one, which takes at least one frame.
 */
static uint32_t idle_after_restart(void)
{
    const pl_serial_config_t fast = {.baud = 921600u, .data_bits = 8u};
    const uint32_t           frame = bits_to_cycles(FRAME_BITS_8N1, fast.baud);

    EXPECT(port_run(&fast) == PL_SERIAL_OK);
    for (uint32_t i = 0u; i < 20000u; ++i) {
        const uint32_t delay = i % (FRAME_BITS_8N1 + 2u) * frame / FRAME_BITS_8N1 + i % 181u;
        const uint32_t start = cycles();

        EXPECT(pl_serial_write_all(&port, "A", 1u));
        while (cycles() - start < delay) {
        }
        pl_serial_stop(&port);
        EXPECT(pl_serial_start(&port) == PL_SERIAL_OK);
        events_clear();
        const uint32_t written = cycles();

        EXPECT(pl_serial_write_all(&port, "B", 1u));
        EXPECT(wait_tx_idle(2u));
        EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 1u);
        EXPECT(event_time(PL_SERIAL_EVENT_TX_IDLE) - written >= frame);
        wait_us(15u);
    }
    return 0u;
}

static uint32_t test_tx_idle(bench_report_t *report)
{
    enum { CHARS = 20 };
    static const uint8_t data[CHARS] = {0};
    statistics_t         delay = {0};

    EXPECT(port_run(&control) == PL_SERIAL_OK);
    wait_us(200u); /* idle frame transmitted when the UART is enabled */
    for (uint32_t i = 0u; i < 50u; ++i) {
        const uint32_t start = cycles();

        EXPECT(pl_serial_write_all(&port, data, CHARS));
        EXPECT(!pl_serial_tx_idle(&port));
        EXPECT(wait_tx_idle(10u));
        EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == i + 1u);
        const uint32_t duration = event_time(PL_SERIAL_EVENT_TX_IDLE) - start;
        const uint32_t frames =
            bits_to_cycles(CHARS * FRAME_BITS_8N1, HAL_RCC_GetPCLK1Freq() / huart3.Instance->BRR);

        EXPECT(duration >= frames);
        statistics_add(&delay, duration - frames);
    }
    statistics_report(&delay, report);
    return idle_after_restart();
}

/* Drives an unconnected input through its pull resistors. */
static void input_drive(GPIO_TypeDef *gpio, uint16_t pin, bool high)
{
    const uint32_t position = (uint32_t)__builtin_ctz(pin) * 2u;

    MODIFY_REG(gpio->PUPDR, 3u << position, (high ? GPIO_PULLUP : GPIO_PULLDOWN) << position);
    wait_us(50u);
}

static uint32_t test_lines(bench_report_t *report)
{
    static const struct {
        GPIO_TypeDef *gpio;
        uint16_t      pin;
        uint32_t      line;
    } inputs[] = {
        {SERIAL_CTS_GPIO_Port, SERIAL_CTS_Pin, PL_SERIAL_LINE_CTS},
        {SERIAL_DSR_GPIO_Port, SERIAL_DSR_Pin, PL_SERIAL_LINE_DSR},
        {SERIAL_DCD_GPIO_Port, SERIAL_DCD_Pin, PL_SERIAL_LINE_DCD},
        {SERIAL_RI_GPIO_Port, SERIAL_RI_Pin, PL_SERIAL_LINE_RI},
    };
    uint32_t lines = 0u;
    (void)report;

    EXPECT(port_run(&control) == PL_SERIAL_OK);
    EXPECT(pl_serial_lines_available(&port) == 0x3Fu);

    /* Outputs: active low, asserted by default. */
    EXPECT(pl_serial_lines_get(&port, &lines) == PL_SERIAL_OK);
    EXPECT(lines == PL_SERIAL_LINE_OUTPUTS);
    EXPECT(HAL_GPIO_ReadPin(SERIAL_DTR_GPIO_Port, SERIAL_DTR_Pin) == GPIO_PIN_RESET);
    EXPECT(pl_serial_lines_set(&port, PL_SERIAL_LINE_DTR, 0u) == PL_SERIAL_OK);
    wait_us(1u);
    EXPECT(HAL_GPIO_ReadPin(SERIAL_DTR_GPIO_Port, SERIAL_DTR_Pin) == GPIO_PIN_SET);
    EXPECT(HAL_GPIO_ReadPin(SERIAL_RTS_GPIO_Port, SERIAL_RTS_Pin) == GPIO_PIN_RESET);
    EXPECT(pl_serial_lines_get(&port, &lines) == PL_SERIAL_OK);
    EXPECT(lines == PL_SERIAL_LINE_RTS);
    EXPECT(pl_serial_lines_set(&port, PL_SERIAL_LINE_OUTPUTS, PL_SERIAL_LINE_DTR) == PL_SERIAL_OK);
    wait_us(1u);
    EXPECT(pl_serial_lines_get(&port, &lines) == PL_SERIAL_OK);
    EXPECT(lines == PL_SERIAL_LINE_DTR);

    /* An interrupt on another GPIO port may have the pin number of an output. */
    pl_serial_stm32_exti_callback(&backend, SERIAL_DTR_Pin | SERIAL_RTS_Pin);
    EXPECT(event_count(PL_SERIAL_EVENT_LINES) == 0u);

    /* Inputs: one event per edge. */
    for (size_t i = 0; i < sizeof inputs / sizeof inputs[0]; ++i) {
        const uint32_t before = event_count(PL_SERIAL_EVENT_LINES);

        input_drive(inputs[i].gpio, inputs[i].pin, false);
        EXPECT(event_count(PL_SERIAL_EVENT_LINES) == before + 1u);
        EXPECT(pl_serial_lines_get(&port, &lines) == PL_SERIAL_OK);
        EXPECT(lines == (PL_SERIAL_LINE_DTR | inputs[i].line));
        input_drive(inputs[i].gpio, inputs[i].pin, true);
        EXPECT(event_count(PL_SERIAL_EVENT_LINES) == before + 2u);
        EXPECT(pl_serial_lines_get(&port, &lines) == PL_SERIAL_OK);
        EXPECT(lines == PL_SERIAL_LINE_DTR);
    }

    /* Stopped port: levels are readable, no events. */
    pl_serial_stop(&port);
    const uint32_t before = event_count(PL_SERIAL_EVENT_LINES);

    input_drive(SERIAL_CTS_GPIO_Port, SERIAL_CTS_Pin, false);
    EXPECT(pl_serial_lines_get(&port, &lines) == PL_SERIAL_OK);
    EXPECT(lines == (PL_SERIAL_LINE_DTR | PL_SERIAL_LINE_CTS));
    input_drive(SERIAL_CTS_GPIO_Port, SERIAL_CTS_Pin, true);
    EXPECT(event_count(PL_SERIAL_EVENT_LINES) == before);
    EXPECT(pl_serial_lines_set(&port, PL_SERIAL_LINE_OUTPUTS, PL_SERIAL_LINE_OUTPUTS) ==
           PL_SERIAL_OK);
    return 0u;
}

/*
 * CTS of USART3 on PD11 (alternate function 7), driven by the pull resistors. On the board, the pin
 * is only connected to an address input of the NAND flash, which is not selected.
 */
static void cts_drive(bool asserted)
{
    input_drive(GPIOD, GPIO_PIN_11, !asserted);
}

/* Reads count characters of the sequence 0, 1, 2 ... */
static bool sequence_received(size_t count)
{
    uint8_t c;

    if (pl_serial_rx_count(&port) != count) {
        return false;
    }
    for (size_t i = 0; i < count; ++i) {
        if (pl_serial_read(&port, &c, 1u) != 1u || c != (uint8_t)i) {
            return false;
        }
    }
    return true;
}

static uint32_t cts_transfers(void)
{
    enum { COUNT = 200, ROUNDS = 100, CHAR_US = 87, HELD = 2 /* data and shift register */ };
    const pl_serial_config_t config = {
        .baud = 115200u, .data_bits = 8u, .flow_tx = PL_SERIAL_FLOW_RTS_CTS};
    uint8_t data[COUNT];

    for (size_t i = 0; i < COUNT; ++i) {
        data[i] = (uint8_t)i;
    }
    /* Released before the write: nothing is transmitted. */
    cts_drive(false);
    EXPECT(port_run_loopback(&config) == PL_SERIAL_OK);
    EXPECT(pl_serial_write_all(&port, data, COUNT));
    HAL_Delay(5u);
    EXPECT(pl_serial_rx_count(&port) == 0u);
    EXPECT(!pl_serial_tx_idle(&port));
    cts_drive(true);
    EXPECT(wait_tx_idle(50u));
    wait_us(CHAR_US);
    EXPECT(sequence_received(COUNT));

    /* Released at different times of a character: the present one is completed, none is lost. */
    for (uint32_t i = 0; i < ROUNDS; ++i) {
        events_clear();
        EXPECT(pl_serial_write_all(&port, data, COUNT));
        wait_us(20u * CHAR_US + i);
        const size_t at_release = pl_serial_rx_count(&port);

        cts_drive(false);
        wait_us(2u * CHAR_US);
        const size_t stopped = pl_serial_rx_count(&port);

        EXPECT(stopped - at_release <= 2u);
        HAL_Delay(1u);
        EXPECT(pl_serial_rx_count(&port) == stopped);
        EXPECT(!pl_serial_tx_idle(&port) && event_count(PL_SERIAL_EVENT_TX_IDLE) == 0u);
        cts_drive(true);
        EXPECT(wait_tx_idle(50u));
        wait_us(CHAR_US);
        EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 1u);
        EXPECT(sequence_received(COUNT));
    }

    /* Discard while paused: the characters held by the UART are transmitted after the pause. */
    events_clear();
    EXPECT(pl_serial_write_all(&port, data, COUNT));
    wait_us(20u * CHAR_US);
    cts_drive(false);
    wait_us(2u * CHAR_US);
    const size_t stopped = pl_serial_rx_count(&port);

    pl_serial_tx_discard(&port);
    HAL_Delay(1u);
    EXPECT(pl_serial_rx_count(&port) == stopped);
    EXPECT(!pl_serial_tx_idle(&port));
    cts_drive(true);
    EXPECT(wait_tx_idle(5u));
    wait_us(CHAR_US);
    EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 1u);
    const size_t completed = pl_serial_rx_count(&port);

    EXPECT(completed > stopped && completed <= stopped + HELD);
    EXPECT(sequence_received(completed));

    /*
     * Stop while paused: the same, although the port has been configured and started again. Only a
     * reset of the UART removes the characters.
     */
    for (uint32_t i = 0; i < 2u; ++i) {
        const bool reset = i == 1u;

        EXPECT(pl_serial_write_all(&port, data, COUNT));
        wait_us(20u * CHAR_US);
        cts_drive(false);
        wait_us(2u * CHAR_US);
        pl_serial_stop(&port);
        if (reset) {
            __HAL_RCC_USART3_FORCE_RESET();
            __HAL_RCC_USART3_RELEASE_RESET();
        }
        EXPECT(port_run_loopback(&config) == PL_SERIAL_OK);
        HAL_Delay(1u);
        EXPECT(pl_serial_rx_count(&port) == 0u);
        cts_drive(true);
        HAL_Delay(1u);
        const size_t held = pl_serial_rx_count(&port);

        EXPECT(reset ? held == 0u : held >= 1u && held <= HELD);
        pl_serial_rx_discard(&port);
    }
    EXPECT(pl_serial_write_all(&port, data, COUNT));
    EXPECT(wait_tx_idle(50u));
    wait_us(CHAR_US);
    EXPECT(sequence_received(COUNT));
    EXPECT(no_errors());
    return 0u;
}

static uint32_t test_cts(bench_report_t *report)
{
    GPIO_InitTypeDef pin = {.Pin = GPIO_PIN_11,
                            .Mode = GPIO_MODE_AF_PP,
                            .Pull = GPIO_PULLUP,
                            .Alternate = GPIO_AF7_USART3};
    (void)report;

    __HAL_RCC_GPIOD_CLK_ENABLE();
    HAL_GPIO_Init(GPIOD, &pin);
    port_stop();
    huart3.Init.HwFlowCtl = UART_HWCONTROL_CTS; /* as generated if CTS is enabled */
    const uint32_t line = port_init_default() == PL_SERIAL_OK ? cts_transfers() : __LINE__;

    port_stop();
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_11);
    huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    EXPECT(port_init_default() == PL_SERIAL_OK);
    return line;
}

static bool rts_asserted(void)
{
    wait_us(1u); /* output and input stage of the pin */
    return HAL_GPIO_ReadPin(SERIAL_RTS_GPIO_Port, SERIAL_RTS_Pin) == GPIO_PIN_RESET;
}

/* Frame format of the flow control tests with the capacities in characters. */
typedef struct {
    pl_serial_config_t config;
    uint32_t           dma_length;
    uint32_t           ring_length;
    uint32_t           period; /* test sequence */
} flow_format_t;

/*
 * The peer is simulated by the application, which writes to the data register instead of the
 * transmit ring. It is therefore not paused by late interrupts.
 */
static bool peer_ready(void)
{
    return READ_BIT(huart3.Instance->SR, USART_SR_TXE) != 0u;
}

static void peer_send(uint32_t c)
{
    while (!peer_ready()) {
    }
    huart3.Instance->DR = c;
}

/* Reads up to count characters and compares them with the test sequence. */
static bool flow_read(const flow_format_t *format, uint32_t *received, size_t count)
{
    for (size_t i = 0u; i < count; ++i) {
        uint16_t c = 0u; /* little-endian, also valid for 8-bit characters */

        if (pl_serial_read(&port, &c, 1u) == 0u) {
            break;
        }
        if (c != *received % format->period) {
            return false;
        }
        ++*received;
    }
    return true;
}

/* RTS is compared with the free space of the ring at every character. */
static uint32_t flow_levels(const flow_format_t *format)
{
    const uint32_t release = format->ring_length - 3u * format->dma_length / 2u;
    const uint32_t resume = format->ring_length - 2u * format->dma_length;
    uint32_t       received = 0u;

    EXPECT(port_run_loopback(&format->config) == PL_SERIAL_OK);
    EXPECT(rts_asserted());
    for (uint32_t count = 1u; count <= release + 1u; ++count) {
        peer_send((count - 1u) % format->period);
        EXPECT(wait_rx(count, 10u));
        EXPECT(rts_asserted() == (count <= release));
    }
    for (uint32_t count = release; count > resume - 2u; --count) {
        EXPECT(flow_read(format, &received, 1u));
        EXPECT(rts_asserted() == (count <= resume));
    }
    /* The discard resumes the peer as well. */
    for (uint32_t count = resume - 1u; count <= release + 1u; ++count) {
        peer_send(0u);
        EXPECT(wait_rx(count, 10u));
    }
    EXPECT(!rts_asserted());
    pl_serial_rx_discard(&port);
    EXPECT(rts_asserted());
    EXPECT(no_errors());
    return 0u;
}

/*
 * Worst case: RTS is still asserted by a copy with 1.5 DMA buffers free. The next interrupt is
 * served immediately before the DMA buffer would be overwritten, and the peer transmits half a DMA
 * buffer after RTS has been released.
 *
 * A gap in the transmission would cause a copy at the idle line. The transmitter holds two
 * characters, 174 us at 115200 baud. The interrupt handlers take up to 117 us without optimization.
 */
static uint32_t flow_worst_case(const flow_format_t *format)
{
    enum { MARGIN = 4 }; /* characters to the end of the DMA buffer */
    const uint32_t     copied = format->ring_length - 3u * format->dma_length / 2u;
    uint32_t           after_release = 0u;
    uint32_t           sent = 0u;
    uint32_t           received = 0u;
    pl_serial_config_t config = format->config;

    config.baud = 115200u;
    EXPECT(port_run_loopback(&config) == PL_SERIAL_OK);
    while (after_release < format->dma_length / 2u) {
        /* Two characters are in the transmitter, so this follows the copy by one character. */
        if (sent == copied + 3u) {
            EXPECT(rts_asserted());
            HAL_NVIC_DisableIRQ(DMA1_Stream1_IRQn);
            HAL_NVIC_DisableIRQ(USART3_IRQn);
        }
        if (sent == copied + format->dma_length - MARGIN) {
            HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
            HAL_NVIC_EnableIRQ(USART3_IRQn);
        }
        after_release += rts_asserted() ? 0u : 1u;
        peer_send(sent % format->period);
        ++sent;
    }
    wait_us(500u);                                     /* two characters and the idle line */
    EXPECT(sent >= format->ring_length - 2u * MARGIN); /* the condition has occurred */
    EXPECT(pl_serial_rx_count(&port) == sent);
    EXPECT(flow_read(format, &received, sent));
    EXPECT(received == sent);
    EXPECT(no_errors());
    EXPECT(rts_asserted());
    return 0u;
}

/* The application reads at one third of the line rate. */
static uint32_t flow_slow_reader(const flow_format_t *format)
{
    enum { TOTAL = 5000, BLOCK = 32, REACTION = 32 };
    const uint32_t interval =
        bits_to_cycles(3u * BLOCK * (FRAME_BITS_8N1 + 1u), format->config.baud);
    uint32_t sent = 0u;
    uint32_t received = 0u;
    uint32_t after_release = 0u;
    uint32_t pauses = 0u;

    EXPECT(port_run_loopback(&format->config) == PL_SERIAL_OK);
    const uint32_t start = HAL_GetTick();
    uint32_t       last_read = cycles();

    while (received < TOTAL) {
        if (rts_asserted()) {
            after_release = 0u;
        }
        if (sent < TOTAL && after_release < REACTION && peer_ready()) {
            if (!rts_asserted()) {
                pauses += after_release == 0u ? 1u : 0u;
                ++after_release;
            }
            peer_send(sent % format->period);
            ++sent;
        }
        if (cycles() - last_read >= interval) {
            last_read += interval;
            EXPECT(flow_read(format, &received, BLOCK));
        }
        EXPECT(HAL_GetTick() - start < 1000u);
    }
    EXPECT(pauses > 3u);
    EXPECT(no_errors());
    return 0u;
}

/* RTS follows the state of the port. */
static uint32_t flow_states(const pl_serial_config_t *config)
{
    uint32_t received = 0u;
    uint8_t  c = 0u;

    port_stop();
    EXPECT(rts_asserted()); /* controlled by the application */
    EXPECT(pl_serial_configure(&port, config) == PL_SERIAL_OK);
    EXPECT(!rts_asserted());
    EXPECT(pl_serial_lines_set(&port, PL_SERIAL_LINE_RTS, PL_SERIAL_LINE_RTS) ==
           PL_SERIAL_ERR_BUSY);
    EXPECT(pl_serial_start(&port) == PL_SERIAL_OK);
    EXPECT(rts_asserted());
    EXPECT(pl_serial_lines_get(&port, &received) == PL_SERIAL_OK);
    EXPECT(received == PL_SERIAL_LINE_OUTPUTS);
    pl_serial_stop(&port);
    EXPECT(!rts_asserted());

    /* After a fault, reading does not resume the peer. */
    EXPECT(port_run_loopback(config) == PL_SERIAL_OK);
    peer_send(1u);
    EXPECT(wait_rx(1u, 10u));
    huart3.gState = HAL_UART_STATE_BUSY;
    EXPECT(pl_serial_write_all(&port, "X", 1u));
    huart3.gState = HAL_UART_STATE_READY;
    EXPECT(pl_serial_fault(&port) == PL_SERIAL_ERR_IO);
    EXPECT(!rts_asserted());
    EXPECT(pl_serial_read(&port, &c, 1u) == 1u);
    EXPECT(!rts_asserted());
    pl_serial_stop(&port);
    EXPECT(pl_serial_start(&port) == PL_SERIAL_OK);
    EXPECT(rts_asserted());

    /* RTS is returned to the application. */
    EXPECT(port_run(&control) == PL_SERIAL_OK);
    EXPECT(rts_asserted());
    pl_serial_stop(&port);
    EXPECT(rts_asserted());
    return 0u;
}

/* The receive ring must hold two DMA buffers. */
static uint32_t flow_ring_size(const flow_format_t *format)
{
    const size_t        char_size = sizeof rx_ring / format->ring_length;
    const size_t        required = 2u * format->dma_length * char_size;
    pl_serial_buffers_t buffers = {
        .rx = rx_ring, .rx_size = required, .tx = tx_ring, .tx_size = sizeof tx_ring};
    pl_serial_config_t config = format->config;

    port_stop();
    EXPECT(port_init_default() == PL_SERIAL_OK);
    pl_serial_init(&port, &pl_serial_stm32, &backend, &buffers);
    EXPECT(pl_serial_configure(&port, &config) == PL_SERIAL_OK);
    EXPECT(pl_serial_start(&port) == PL_SERIAL_OK);
    EXPECT(rts_asserted());
    pl_serial_stop(&port);

    buffers.rx_size = required / 2u;
    pl_serial_init(&port, &pl_serial_stm32, &backend, &buffers);
    EXPECT(pl_serial_configure(&port, &config) == PL_SERIAL_OK);
    EXPECT(pl_serial_start(&port) == PL_SERIAL_ERR_UNSUPPORTED);
    EXPECT(!pl_serial_running(&port));
    EXPECT(!rts_asserted());
    config.flow_rx = PL_SERIAL_FLOW_NONE;
    EXPECT(pl_serial_configure(&port, &config) == PL_SERIAL_OK);
    EXPECT(pl_serial_start(&port) == PL_SERIAL_OK);
    pl_serial_stop(&port);
    EXPECT(port_init_default() == PL_SERIAL_OK);
    return 0u;
}

static const flow_format_t flow_formats[] = {
    {{.baud = 921600u, .data_bits = 8u, .flow_rx = PL_SERIAL_FLOW_RTS_CTS},
     BENCH_RX_BUFFER,
     BENCH_RX_RING,
     251u},
    {{.baud = 921600u,
      .data_bits = 8u,
      .parity = PL_SERIAL_PARITY_EVEN,
      .flow_rx = PL_SERIAL_FLOW_RTS_CTS},
     BENCH_RX_BUFFER / 2u,
     BENCH_RX_RING,
     251u},
    {{.baud = 921600u, .data_bits = 9u, .flow_rx = PL_SERIAL_FLOW_RTS_CTS},
     BENCH_RX_BUFFER / 2u,
     BENCH_RX_RING / 2u,
     509u},
};

static uint32_t test_flow(bench_report_t *report)
{
    static uint32_t (*const tests[])(const flow_format_t *format) = {
        flow_levels, flow_worst_case, flow_slow_reader, flow_ring_size};
    uint32_t line = 0u;
    (void)report;

    for (size_t f = 0u; f < sizeof flow_formats / sizeof flow_formats[0] && line == 0u; ++f) {
        for (size_t t = 0u; t < sizeof tests / sizeof tests[0] && line == 0u; ++t) {
            line = tests[t](&flow_formats[f]);
        }
    }
    HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    return line != 0u ? line : flow_states(&flow_formats[0].config);
}

static bool driver_enabled(void)
{
    return HAL_GPIO_ReadPin(SERIAL_DE_GPIO_Port, SERIAL_DE_Pin) == GPIO_PIN_SET;
}

/* Transmits 20 characters in RS-485 mode and measures the driver enable. */
static uint32_t rs485_transfer(const pl_serial_rs485_t *rs485, statistics_t *release)
{
    enum { CHARS = 20 };
    static const uint8_t data[CHARS] = {0x55};
    const bool           active = !rs485->active_low;

    port_stop();
    EXPECT(pl_serial_rs485_set(&port, rs485) == PL_SERIAL_OK);
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    EXPECT(driver_enabled() != active);

    EXPECT(pl_serial_write_all(&port, data, CHARS));
    EXPECT(driver_enabled() == active);
    const uint32_t start = cycles();
    const uint32_t frames =
        bits_to_cycles(CHARS * FRAME_BITS_8N1, HAL_RCC_GetPCLK1Freq() / huart3.Instance->BRR);

    while (driver_enabled() == active) {
        EXPECT(cycles() - start < 2u * frames);
    }
    /* The first start bit may precede the time stamp by less than one bit. */
    const uint32_t enabled = cycles() - start + bits_to_cycles(1u, BENCH_BAUD);

    EXPECT(enabled >= frames);
    statistics_add(release, enabled - frames);
    EXPECT(wait_tx_idle(1u));
    wait_us(200u);
    EXPECT(pl_serial_rx_count(&port) == (rs485->receive_own ? (size_t)CHARS : 0u));
    EXPECT(event_count(PL_SERIAL_EVENT_RX_IDLE) == (rs485->receive_own ? 1u : 0u));
    EXPECT((huart3.Instance->CR1 & USART_CR1_RE) != 0u);

    /* The driver is released when the port is stopped during a transmission. */
    EXPECT(pl_serial_write_all(&port, data, CHARS));
    wait_us(200u);
    EXPECT(driver_enabled() == active);
    pl_serial_stop(&port);
    EXPECT(driver_enabled() != active);
    EXPECT((huart3.Instance->CR1 & USART_CR1_RE) != 0u);
    return 0u;
}

static uint32_t test_rs485(bench_report_t *report)
{
    pl_serial_rs485_t rs485 = {.enabled = true, .delay_before_us = 1u};
    statistics_t      release = {0};

    port_stop();
    EXPECT(pl_serial_rs485_set(&port, &rs485) == PL_SERIAL_ERR_UNSUPPORTED);
    rs485 = (pl_serial_rs485_t){.enabled = true, .delay_after_us = 1u};
    EXPECT(pl_serial_rs485_set(&port, &rs485) == PL_SERIAL_ERR_UNSUPPORTED);
    for (unsigned i = 0; i < 4u; ++i) {
        rs485 = (pl_serial_rs485_t){
            .enabled = true, .active_low = (i & 1u) != 0u, .receive_own = (i & 2u) != 0u};
        const uint32_t line = rs485_transfer(&rs485, &release);

        if (line != 0u) {
            return line;
        }
    }
    /* Reception after a transmission without receive_own. */
    rs485 = (pl_serial_rs485_t){.enabled = true};
    EXPECT(pl_serial_rs485_set(&port, &rs485) == PL_SERIAL_OK);
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    EXPECT(pl_serial_write_all(&port, "X", 1u));
    EXPECT(wait_tx_idle(10u));
    wait_us(200u);
    EXPECT(event_count(PL_SERIAL_EVENT_RX_IDLE) == 0u);
    huart3.Instance->DR = 'Y'; /* transmitted without the port, received like a peer's character */
    EXPECT(wait_rx(1u, 10u));
    uint8_t c = 0u;

    EXPECT(pl_serial_read(&port, &c, 1u) == 1u && c == (uint8_t)'Y');

    /* A fault releases the driver. */
    huart3.gState = HAL_UART_STATE_BUSY;
    EXPECT(pl_serial_write_all(&port, "X", 1u));
    EXPECT(pl_serial_fault(&port) == PL_SERIAL_ERR_IO);
    EXPECT(!driver_enabled());
    huart3.gState = HAL_UART_STATE_READY;

    /* Disabled, or disabled by a rejected configuration: the driver enable is not used. */
    for (unsigned i = 0; i < 2u; ++i) {
        pl_serial_stop(&port);
        rs485 = (pl_serial_rs485_t){.enabled = true};
        EXPECT(pl_serial_rs485_set(&port, &rs485) == PL_SERIAL_OK);
        rs485 = (pl_serial_rs485_t){.enabled = i == 1u, .delay_after_us = 1u};
        EXPECT(pl_serial_rs485_set(&port, &rs485) ==
               (i == 1u ? PL_SERIAL_ERR_UNSUPPORTED : PL_SERIAL_OK));
        EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
        EXPECT(pl_serial_write_all(&port, "Z", 1u));
        EXPECT(!driver_enabled());
        EXPECT(wait_rx(1u, 10u));
    }
    statistics_report(&release, report);
    return 0u;
}

/* Delays the start of a transmission as an interrupt of the application would. */
static void delayed_tx_start(void *ctx)
{
    wait_us(1000u); /* longer than the transmission of the queued characters */
    pl_serial_stm32.tx_start(ctx);
}

/*
 * The second character is queued during the transmission of the first one. The interrupt handler
 * transmits it before the delayed start, which finds an empty ring.
 */
static uint32_t test_delayed_write(bench_report_t *report)
{
    static struct pl_serial_backend delayed;
    const pl_serial_rs485_t         rs485 = {.enabled = true, .receive_own = true};
    uint8_t                         data[3] = {0};
    (void)report;

    port_stop();
    delayed = pl_serial_stm32;
    delayed.tx_start = delayed_tx_start;
    port_attach(&delayed, tx_ring, sizeof tx_ring);
    EXPECT(pl_serial_rs485_set(&port, &rs485) == PL_SERIAL_OK);
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    EXPECT(pl_serial_write_all(&port, "A", 1u));
    EXPECT(pl_serial_write_all(&port, "B", 1u));
    EXPECT(pl_serial_rx_count(&port) == 2u); /* the condition has occurred */
    EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 1u);
    EXPECT(pl_serial_tx_idle(&port));
    EXPECT(!driver_enabled());
    EXPECT(pl_serial_write_all(&port, "C", 1u));
    EXPECT(driver_enabled());
    EXPECT(wait_rx(3u, 10u));
    EXPECT(wait_tx_idle(10u));
    EXPECT(!driver_enabled());
    EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 2u);
    EXPECT(pl_serial_read(&port, data, sizeof data) == sizeof data);
    EXPECT(memcmp(data, "ABC", sizeof data) == 0);
    EXPECT(no_errors());
    return 0u;
}

/*
 * The second discard follows while the last characters leave the UART. The driver remains enabled
 * until the end of the last stop bit.
 */
static uint32_t test_discard_twice(bench_report_t *report)
{
    const pl_serial_config_t slow = {.baud = 9600u, .data_bits = 8u};
    const pl_serial_rs485_t  rs485 = {.enabled = true, .receive_own = true};
    (void)report;

    port_stop();
    EXPECT(pl_serial_rs485_set(&port, &rs485) == PL_SERIAL_OK);
    EXPECT(port_run_loopback(&slow) == PL_SERIAL_OK);
    EXPECT(pl_serial_write_all(&port, "ABCD", 4u));
    while (__HAL_DMA_GET_COUNTER(huart3.hdmatx) != 0u) {
    }
    pl_serial_tx_discard(&port);
    EXPECT(!pl_serial_tx_idle(&port));
    pl_serial_tx_discard(&port);
    EXPECT(!pl_serial_tx_idle(&port));
    EXPECT(driver_enabled());
    EXPECT(wait_tx_idle(10u));
    EXPECT(READ_BIT(huart3.Instance->SR, USART_SR_TC) != 0u);
    EXPECT(!driver_enabled());
    EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 1u);
    EXPECT(wait_rx(4u, 10u));
    EXPECT(no_errors());
    return 0u;
}

/* ---- Random operations ---- */

/* Pseudorandom numbers, xorshift32 (Marsaglia, Xorshift RNGs, 2003). */
static uint32_t random_next(uint32_t *state)
{
    *state ^= *state << 13;
    *state ^= *state >> 17;
    *state ^= *state << 5;
    return *state;
}

static uint32_t timer_random;

/* Interrupt of the application. */
void TIM6_DAC_IRQHandler(void)
{
    TIM6->SR = 0u;
    TIM6->ARR = 20u + random_next(&timer_random) % 200u;
    wait_us(random_next(&timer_random) % 40u);
}

static void port_priority_set(uint32_t priority)
{
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, priority, 0u);
    HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, priority, 0u);
    HAL_NVIC_SetPriority(USART3_IRQn, priority, 0u);
}

/*
 * Starts interrupts at random intervals of 20 to 220 us, which last up to 40 us. With a priority
 * above that of the port, they also delay its handlers. With a lower priority, the port continues
 * to transfer data while the main loop is delayed.
 */
static void timer_start(uint32_t seed, bool above_port)
{
    timer_random = seed;
    port_priority_set(1u);
    __HAL_RCC_TIM6_CLK_ENABLE();
    TIM6->PSC = 2u * HAL_RCC_GetPCLK1Freq() / 1000000u - 1u; /* APB1 timer clock to 1 MHz */
    TIM6->ARR = 100u;
    TIM6->DIER = TIM_DIER_UIE;
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, above_port ? 0u : 2u, 0u);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
}

static void timer_stop(void)
{
    TIM6->CR1 = 0u;
    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);
    port_priority_set(0u);
}

enum { RANDOM_PERIOD = 251, RANDOM_QUEUED = 200, RANDOM_DISCARDS = 8 };

/*
 * Characters are numbered in the order of their transmission. After a discard, the reception
 * continues at the first character that was written after it. Less than one period is in transfer,
 * so the number of a character follows from its value.
 */
typedef struct {
    uint32_t sent;
    uint32_t received;                  /* number of the next character */
    uint32_t discards[RANDOM_DISCARDS]; /* first character after a discard, ascending */
    uint32_t pending;                   /* discards that the reception has not passed */
} random_model_t;

/* Set by the callback if the transmitter is reported idle before the last stop bit. */
static atomic_bool random_early;

static void random_callback(void *ctx, uint32_t bits)
{
    record_events(ctx, bits);
    if ((bits & PL_SERIAL_EVENT_TX_IDLE) != 0u &&
        (READ_BIT(huart3.Instance->SR, USART_SR_TC) == 0u || driver_enabled())) {
        atomic_store(&random_early, true);
    }
}

static uint32_t random_read(random_model_t *m, size_t count)
{
    uint8_t data[CHUNK];

    count = pl_serial_read(&port, data, count < CHUNK ? count : CHUNK);
    for (size_t i = 0u; i < count; ++i) {
        while (data[i] != m->received % RANDOM_PERIOD) {
            EXPECT(m->pending != 0u); /* lost, repeated or damaged */
            m->received = m->discards[0];
            --m->pending;
            memmove(&m->discards[0], &m->discards[1], sizeof m->discards - sizeof m->discards[0]);
        }
        EXPECT(m->received < m->sent);
        ++m->received;
        while (m->pending != 0u && m->discards[0] <= m->received) {
            --m->pending;
            memmove(&m->discards[0], &m->discards[1], sizeof m->discards - sizeof m->discards[0]);
        }
    }
    return 0u;
}

/* Waits for the end of the transmission. All characters that were not discarded are received. */
static uint32_t random_settle(random_model_t *m)
{
    EXPECT(wait_tx_idle(10u));
    EXPECT(!driver_enabled());
    wait_us(100u);
    while (pl_serial_rx_count(&port) != 0u) {
        const uint32_t line = random_read(m, CHUNK);

        if (line != 0u) {
            return line;
        }
    }
    EXPECT(m->pending != 0u ? m->discards[m->pending - 1u] == m->sent : m->received == m->sent);
    m->received = m->sent;
    m->pending = 0u;
    EXPECT(no_errors());
    return 0u;
}

static uint32_t random_step(random_model_t *m, uint32_t *random, const pl_serial_config_t *config)
{
    const uint32_t action = random_next(random) % 100u;
    const uint32_t value = random_next(random);

    if (action < 50u) {
        uint8_t        data[40];
        const uint32_t count = 1u + value % (action < 25u ? 3u : sizeof data);

        if (m->sent - m->received + count <= RANDOM_QUEUED) {
            for (uint32_t i = 0u; i < count; ++i) {
                data[i] = (uint8_t)((m->sent + i) % RANDOM_PERIOD);
            }
            EXPECT(pl_serial_write_all(&port, data, count));
            m->sent += count;
        }
    } else if (action < 75u) {
        return random_read(m, 1u + value % CHUNK);
    } else if (action < 87u) {
        wait_us(value % 60u);
    } else if (action < 95u) {
        if (m->pending < RANDOM_DISCARDS) {
            pl_serial_tx_discard(&port);
            m->discards[m->pending] = m->sent;
            ++m->pending;
        }
    } else if (action < 99u) {
        return random_settle(m);
    } else {
        pl_serial_stop(&port);
        EXPECT(!driver_enabled());
        wait_us(50u); /* characters still in the UART */
        while (pl_serial_rx_count(&port) != 0u) {
            const uint32_t line = random_read(m, CHUNK);

            if (line != 0u) {
                return line;
            }
        }
        m->received = m->sent;
        m->pending = 0u;
        EXPECT(port_run_loopback(config) == PL_SERIAL_OK);
    }
    EXPECT(!atomic_load(&random_early));
    EXPECT(pl_serial_fault(&port) == PL_SERIAL_OK);
    return 0u;
}

static uint32_t random_run(uint32_t seed, bool timer_above_port)
{
    enum { DURATION_MS = 1000 };
    const pl_serial_config_t config = {.baud = 921600u, .data_bits = 8u};
    const pl_serial_rs485_t  rs485 = {.enabled = true, .receive_own = true};
    uint32_t                 random = seed;
    random_model_t           model = {0};
    uint32_t                 line = 0u;

    port_stop();
    atomic_store(&random_early, false);
    pl_serial_callback_set(&port, PL_SERIAL_EVENT_TX_IDLE, random_callback, &events);
    EXPECT(pl_serial_rs485_set(&port, &rs485) == PL_SERIAL_OK);
    EXPECT(port_run_loopback(&config) == PL_SERIAL_OK);
    const uint32_t start = HAL_GetTick();

    timer_start(random_next(&random), timer_above_port);
    while (line == 0u && HAL_GetTick() - start < DURATION_MS) {
        line = random_step(&model, &random, &config);
    }
    if (line == 0u) {
        line = random_settle(&model);
    }
    timer_stop();
    return line;
}

/* Every call uses other random numbers. */
static uint32_t test_random(bench_report_t *report)
{
    const uint32_t line = random_run(cycles() | 1u, true);
    (void)report;

    return line != 0u ? line : random_run(cycles() | 1u, false);
}

static uint32_t test_fault(bench_report_t *report)
{
    (void)report;

    /* Receive buffer not accessible to the DMA controller. */
    port_stop();
    EXPECT(port_init(CCM_RAM, tx_ring, sizeof tx_ring) == PL_SERIAL_OK);
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    EXPECT(pl_serial_fault(&port) == PL_SERIAL_OK);
    EXPECT(pl_serial_write_all(&port, "A", 1u));
    wait_us(500u);
    EXPECT(pl_serial_fault(&port) == PL_SERIAL_ERR_IO);
    EXPECT(event_count(PL_SERIAL_EVENT_FAULT) == 1u);
    EXPECT((backend.error & HAL_UART_ERROR_DMA) != 0u);
    /* No further characters are accepted, the discard still clears the queue. */
    EXPECT(!pl_serial_write_all(&port, "BC", 2u));
    EXPECT(pl_serial_tx_space(&port) == 0u);
    pl_serial_tx_discard(&port);
    EXPECT(pl_serial_tx_idle(&port));
    pl_serial_stop(&port);

    /* Transmit ring not accessible to the DMA controller. */
    EXPECT(port_init(rx_buffer, CCM_RAM, 256u) == PL_SERIAL_OK);
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    EXPECT(pl_serial_write_all(&port, "A", 1u));
    wait_us(500u);
    EXPECT(pl_serial_fault(&port) == PL_SERIAL_ERR_IO);
    EXPECT(event_count(PL_SERIAL_EVENT_FAULT) == 1u);
    EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 0u);
    pl_serial_tx_discard(&port);
    EXPECT(pl_serial_tx_idle(&port));
    pl_serial_stop(&port);

    /* Start rejected by the HAL. */
    EXPECT(port_init_default() == PL_SERIAL_OK);
    EXPECT(pl_serial_configure(&port, &control) == PL_SERIAL_OK);
    huart3.RxState = HAL_UART_STATE_BUSY_RX;
    EXPECT(pl_serial_start(&port) == PL_SERIAL_ERR_IO);
    EXPECT(!pl_serial_running(&port));
    pl_serial_stm32_exti_callback(&backend, SERIAL_CTS_Pin);
    EXPECT(event_count(PL_SERIAL_EVENT_LINES) == 0u);
    huart3.RxState = HAL_UART_STATE_READY;

    /* Transmission rejected by the HAL. */
    EXPECT(pl_serial_start(&port) == PL_SERIAL_OK);
    huart3.gState = HAL_UART_STATE_BUSY;
    EXPECT(pl_serial_write_all(&port, "A", 1u));
    EXPECT(pl_serial_fault(&port) == PL_SERIAL_ERR_IO);
    huart3.gState = HAL_UART_STATE_READY;

    /*
     * DMA error reported during a transmission. The completion of the transmission is not reported
     * and its characters remain queued.
     */
    uint8_t data[20] = {0};

    pl_serial_stop(&port);
    EXPECT(port_run_loopback(&control) == PL_SERIAL_OK);
    EXPECT(pl_serial_write_all(&port, data, sizeof data));
    wait_us(200u);
    __disable_irq();
    huart3.ErrorCallback(&huart3);
    __enable_irq();
    EXPECT(pl_serial_fault(&port) == PL_SERIAL_ERR_IO);
    wait_us(3000u);
    EXPECT(event_count(PL_SERIAL_EVENT_TX_IDLE) == 0u);
    EXPECT(pl_ringbuf_count(&port.tx) == sizeof data);

    /* HAL_UART_IRQHandler() is called instead of the handler of the backend. */
    pl_serial_stop(&port);
    EXPECT(pl_serial_start(&port) == PL_SERIAL_OK);
    huart3.TxCpltCallback(&huart3);
    EXPECT(pl_serial_fault(&port) == PL_SERIAL_ERR_IO);

    /* Recovery by a restart. */
    pl_serial_stop(&port);
    EXPECT(pl_serial_start(&port) == PL_SERIAL_OK);
    EXPECT(pl_serial_fault(&port) == PL_SERIAL_OK);
    return loopback_transfer(&control);
}

/* Test sequence of the reader: with 9 data bits, bit 8 is 1. */
static bench_request_t reader_format(const pl_serial_config_t *config)
{
    return (bench_request_t){.data_bits = config->data_bits,
                             .flags = config->data_bits == 9u ? BENCH_BIT8 : 0u};
}

static uint16_t reader_char(const bench_request_t *request, uint32_t index)
{
    return (uint16_t)(index % bench_period(8u) |
                      ((request->flags & BENCH_BIT8) != 0u ? 0x100u : 0u));
}

/* Writes the next characters of the sequence, at most one chunk. Returns the number written. */
static uint32_t reader_write(const bench_request_t *request, uint32_t sent, uint32_t total)
{
    const uint32_t count = total - sent < CHUNK ? total - sent : CHUNK;
    uint16_t       wide[CHUNK];
    uint8_t        bytes[CHUNK];

    for (uint32_t i = 0u; i < count; ++i) {
        wide[i] = reader_char(request, sent + i);
        bytes[i] = (uint8_t)wide[i];
    }
    return (uint32_t)pl_serial_write(&port, request->data_bits == 9u ? (const void *)wide : bytes,
                                     count);
}

/* Waits until the callback has read a number of characters. Returns false on timeout. */
static bool wait_reader(uint32_t count, uint32_t timeout_ms)
{
    const uint32_t start = HAL_GetTick();

    while (atomic_load(&reader.received) < count) {
        if (HAL_GetTick() - start > timeout_ms) {
            return false;
        }
    }
    return true;
}

/* The application only writes, the callback only reads. */
static uint32_t callback_transfer(const pl_serial_config_t *config, uint32_t total)
{
    const bench_request_t request = reader_format(config);
    uint32_t              sent = 0u;

    port_stop();
    reader_install(&request, false);
    EXPECT(port_run_loopback(config) == PL_SERIAL_OK);
    const uint32_t start = HAL_GetTick();

    while (sent < total) {
        sent += reader_write(&request, sent, total);
        EXPECT(HAL_GetTick() - start < 1000u);
    }
    EXPECT(wait_reader(total, 100u));
    EXPECT(config->flow_rx == PL_SERIAL_FLOW_NONE || rts_asserted());
    pl_serial_stop(&port);
    reader_read(&reader);
    EXPECT(reader.sequence.received == total);
    EXPECT(reader.sequence.mismatches == 0u);
    EXPECT(no_errors());
    return 0u;
}

/*
 * RTS is released while the callback does not read. The next character causes an event, in which
 * the callback reads everything and thereby asserts RTS.
 */
static uint32_t callback_resume(const flow_format_t *format)
{
    const uint32_t release = format->ring_length - 3u * format->dma_length / 2u;
    uint32_t       sent = 0u;

    EXPECT(rts_asserted());
    while (sent <= release) {
        peer_send(reader_char(reader.request, sent));
        ++sent;
    }
    wait_us(500u); /* two characters and the idle line */
    EXPECT(!rts_asserted());
    EXPECT(atomic_load(&reader.received) == 0u);
    atomic_store(&reader.hold, false);
    wait_us(500u);
    EXPECT(!rts_asserted()); /* no event without a further character */
    peer_send(reader_char(reader.request, sent));
    ++sent;
    EXPECT(wait_reader(sent, 10u));
    EXPECT(rts_asserted());
    EXPECT(reader.sequence.received == sent);
    EXPECT(reader.sequence.mismatches == 0u);
    EXPECT(no_errors());
    return 0u;
}

/* Parameter and result of late_start(). */
static const flow_format_t *late_start_format;
static uint32_t             late_start_line;

/* Starts the backend and returns after the reception has been paused and resumed. */
static pl_serial_status_t late_start(void *ctx, pl_serial_port_t *started_port)
{
    const pl_serial_status_t status = pl_serial_stm32.start(ctx, started_port);

    late_start_line = status == PL_SERIAL_OK ? callback_resume(late_start_format) : __LINE__;
    return status;
}

/* RTS follows the reads of the callback, also before pl_serial_start() has returned. */
static uint32_t callback_flow(const flow_format_t *format)
{
    static struct pl_serial_backend late;
    const bench_request_t           request = reader_format(&format->config);

    port_stop();
    reader_install(&request, true);
    EXPECT(port_run_loopback(&format->config) == PL_SERIAL_OK);
    const uint32_t line = callback_resume(format);

    if (line != 0u) {
        return line;
    }
    pl_serial_stop(&port);

    late = pl_serial_stm32;
    late.start = late_start;
    late_start_format = format;
    late_start_line = __LINE__; /* not called */
    port_attach(&late, tx_ring, sizeof tx_ring);
    reader_install(&request, true);
    EXPECT(port_run_loopback(&format->config) == PL_SERIAL_OK);
    pl_serial_stop(&port);
    EXPECT(port_init_default() == PL_SERIAL_OK);
    return late_start_line;
}

/*
 * The port is stopped at different points of a reception. The callback and the application together
 * read every character that the DMA controller had stored before the stop.
 */
static uint32_t callback_stop(const pl_serial_config_t *config)
{
    enum { CHARS = 200, STOPS = 100 }; /* less than one DMA buffer */
    const bench_request_t request = reader_format(config);
    uint32_t              divided = 0u;

    for (uint32_t i = 0u; i < STOPS; ++i) {
        port_stop();
        wait_us(50u); /* characters still in the UART */
        reader_install(&request, false);
        EXPECT(port_run_loopback(config) == PL_SERIAL_OK);
        for (uint32_t sent = 0u; sent < CHARS;) {
            sent += reader_write(&request, sent, CHARS);
        }
        wait_us(i * 23u);
        const uint32_t before = BENCH_RX_BUFFER - __HAL_DMA_GET_COUNTER(huart3.hdmarx);

        pl_serial_stop(&port);
        const uint32_t after = BENCH_RX_BUFFER - __HAL_DMA_GET_COUNTER(huart3.hdmarx);
        const uint32_t in_callback = reader.sequence.received;

        reader_read(&reader);
        const uint32_t total = reader.sequence.received;

        EXPECT(total >= before && total <= after);
        EXPECT(reader.sequence.mismatches == 0u);
        EXPECT(no_errors());
        divided += in_callback != 0u && total > in_callback ? 1u : 0u;
    }
    EXPECT(divided != 0u); /* the condition has occurred */
    return 0u;
}

/* Shared by unchanged_callback(), which runs in interrupts, and the application. */
typedef struct {
    atomic_bool send;     /* transmit a character during the next callback */
    atomic_uint reported; /* events of the callbacks that transmitted a character */
    atomic_bool changed;  /* the number of characters changed during a callback */
    atomic_uint read;
} unchanged_t;

/* Receives a character during the callback and checks that it is not added to the ring. */
static void unchanged_callback(void *ctx, uint32_t bits)
{
    unchanged_t *u = ctx;
    uint8_t      c = 0u;
    size_t       count = pl_serial_rx_count(&port);

    if (atomic_exchange(&u->send, false)) {
        huart3.Instance->DR = 'x';
        wait_us(50u); /* two characters and the idle line at 921600 baud */
        (void)atomic_fetch_or(&u->reported, bits);
    }
    if (pl_serial_rx_count(&port) != count) {
        atomic_store(&u->changed, true);
    }
    while (count != 0u && pl_serial_read(&port, &c, 1u) == 1u) {
        --count;
        (void)atomic_fetch_add(&u->read, 1u);
    }
    if (count != 0u || pl_serial_read(&port, &c, 1u) != 0u) {
        atomic_store(&u->changed, true);
    }
}

/* Causes each event that a callback may read in, with a character that arrives in the meantime. */
static uint32_t callback_unchanged(const pl_serial_config_t *config)
{
    static const uint32_t kinds[] = {PL_SERIAL_EVENT_RX, PL_SERIAL_EVENT_TX_IDLE,
                                     PL_SERIAL_EVENT_LINES, PL_SERIAL_EVENT_FAULT};
    static unchanged_t    state;

    for (size_t i = 0u; i < sizeof kinds / sizeof kinds[0]; ++i) {
        const uint32_t kind = kinds[i];
        const uint32_t sent =
            kind == PL_SERIAL_EVENT_RX || kind == PL_SERIAL_EVENT_TX_IDLE ? 2u : 1u;

        port_stop();
        atomic_store(&state.send, true);
        atomic_store(&state.reported, 0u);
        atomic_store(&state.changed, false);
        atomic_store(&state.read, 0u);
        pl_serial_callback_set(&port, kind | PL_SERIAL_EVENT_RX, unchanged_callback, &state);
        EXPECT(port_run_loopback(config) == PL_SERIAL_OK);
        if (kind == PL_SERIAL_EVENT_RX) {
            peer_send('a');
        } else if (kind == PL_SERIAL_EVENT_TX_IDLE) {
            EXPECT(pl_serial_write_all(&port, "a", 1u));
        } else if (kind == PL_SERIAL_EVENT_LINES) {
            __disable_irq(); /* as in the interrupt of the modem input */
            pl_serial_stm32_exti_callback(&backend, SERIAL_CTS_Pin);
            __enable_irq();
        } else {
            huart3.gState = HAL_UART_STATE_BUSY; /* the HAL rejects the transmission */
            EXPECT(pl_serial_write_all(&port, "a", 1u));
            huart3.gState = HAL_UART_STATE_READY;
        }
        wait_us(500u);
        EXPECT(atomic_load(&state.reported) == kind);
        EXPECT(!atomic_load(&state.changed));
        EXPECT(atomic_load(&state.read) == sent); /* reported by a further event */
        EXPECT(no_errors());
    }
    return 0u;
}

static uint32_t test_callback(bench_report_t *report)
{
    enum { TOTAL = 5000 };
    uint32_t line = 0u;
    (void)report;

    for (size_t f = 0u; f < sizeof flow_formats / sizeof flow_formats[0] && line == 0u; ++f) {
        pl_serial_config_t config = flow_formats[f].config;

        line = callback_transfer(&config, TOTAL);
        if (line == 0u) {
            line = callback_flow(&flow_formats[f]);
        }
        if (line == 0u) {
            config.flow_rx = PL_SERIAL_FLOW_NONE;
            line = callback_transfer(&config, TOTAL);
        }
    }
    /*
     * The lengths include those for which the last characters arrive while the callback reads the
     * first or the second half of the DMA buffer.
     */
    for (uint32_t total = 100u; total <= 300u && line == 0u; ++total) {
        line = callback_transfer(&flow_formats[0].config, total);
    }
    if (line == 0u) {
        line = callback_unchanged(&flow_formats[0].config);
    }
    return line != 0u ? line : callback_stop(&flow_formats[0].config);
}

/* ---- Requests ---- */

typedef uint32_t (*self_test_t)(bench_report_t *report);

/* Waits for a valid request. */
static void receive_request(bench_request_t *request)
{
    uint8_t *bytes = (uint8_t *)request;
    size_t   length = 0u;

    for (;;) {
        length += pl_serial_read(&port, &bytes[length], sizeof *request - length);
        if (length < sizeof *request) {
            continue;
        }
        if (request->magic == BENCH_MAGIC && request->crc == bench_crc(request, sizeof *request)) {
            return;
        }
        --length; /* resynchronizes at the next byte */
        memmove(bytes, &bytes[1], length);
    }
}

static void send_report(bench_report_t *report)
{
    report->magic = BENCH_MAGIC;
    report->version = BENCH_VERSION;
    report->clock_hz = SystemCoreClock;
    report->crc = bench_crc(report, sizeof *report);
    (void)pl_serial_write_all(&port, report, sizeof *report);
    (void)wait_tx_idle(100u);
}

/* Returns to the control configuration. */
static void control_run(void)
{
    port_stop();
    if (port_init_default() != PL_SERIAL_OK || port_run(&control) != PL_SERIAL_OK) {
        Error_Handler();
    }
}

void bench_target_run(void)
{
    static const self_test_t self_tests[] = {
        [BENCH_TEST_CONFIG] = test_config,     [BENCH_TEST_QUIET] = test_quiet,
        [BENCH_TEST_LOOPBACK] = test_loopback, [BENCH_TEST_FULL] = test_full_9_bits,
        [BENCH_TEST_POLL] = test_poll,         [BENCH_TEST_PREEMPT] = test_preemption,
        [BENCH_TEST_FLAGS] = test_flags,       [BENCH_TEST_DISCARD] = test_discard,
        [BENCH_TEST_RESTART] = test_restart,   [BENCH_TEST_TX_IDLE] = test_tx_idle,
        [BENCH_TEST_LINES] = test_lines,       [BENCH_TEST_CTS] = test_cts,
        [BENCH_TEST_FLOW] = test_flow,         [BENCH_TEST_RS485] = test_rs485,
        [BENCH_TEST_FAULT] = test_fault,       [BENCH_TEST_DISCARDS] = test_discard_twice,
        [BENCH_TEST_RANDOM] = test_random,     [BENCH_TEST_DELAY] = test_delayed_write,
        [BENCH_TEST_CALLBACK] = test_callback,
    };
    static bench_request_t request;
    static bench_report_t  report;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    /* Required by the single-wire mode, which releases the pin between transmissions. */
    SERIAL_TX_GPIO_Port->PUPDR |= GPIO_PULLUP << ((uint32_t)__builtin_ctz(SERIAL_TX_Pin) * 2u);

    if (port_init_default() != PL_SERIAL_OK) {
        Error_Handler();
    }
    control_run();
    for (;;) {
        receive_request(&request);
        if (request.command == BENCH_RESULT) {
            send_report(&report);
            continue;
        }
        report = (bench_report_t){.command = request.command};
        if (request.command == BENCH_RUN) {
            send_report(&report);
            if ((request.flags & BENCH_CALLBACK) != 0u) {
                run_callback(&request, &report);
            } else {
                run_transfer(&request, &report);
            }
            control_run();
        } else if (request.command < sizeof self_tests / sizeof self_tests[0]) {
            report.failed_line = self_tests[request.command](&report);
            /* After a failure, the UART may hold two characters of a slow configuration. */
            port_stop();
            HAL_Delay(5u);
            control_run();
            send_report(&report);
        }
    }
}
