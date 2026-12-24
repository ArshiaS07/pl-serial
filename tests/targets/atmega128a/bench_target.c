/**
 * @file  bench_target.c
 * @brief Hardware test of the AVR backend on an ATmega128A with an 8 MHz crystal.
 *
 * USART1 is the port under test. It is connected to an Arduino Uno that runs tests/targets/uno.
 * USART0 is a second port of the library and transmits the results at 38400 baud. The tests run
 * once after every reset. Connections: see README.md.
 */
#include "peer_protocol.h"
#include "pl_serial.h"
#include "pl_serial_avr.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <stdlib.h>
#include <string.h>
#include <util/atomic.h>
#include <util/delay.h>

/* Returns the source line of a failed condition from a test. */
#define EXPECT(condition)                                                                          \
    do {                                                                                           \
        if (!(condition)) {                                                                        \
            return __LINE__;                                                                       \
        }                                                                                          \
    } while (0)

#define TRY(expression)                                                                            \
    do {                                                                                           \
        const uint16_t line_ = (expression);                                                       \
        if (line_ != 0u) {                                                                         \
            return line_;                                                                          \
        }                                                                                          \
    } while (0)

#define PEER_CLOCK_HZ 16000000ul

/* Port C. */
#define PIN_RTS _BV(0)
#define PIN_DTR _BV(3) /* also the driver enable */

#define BAUD 38400ul

enum { RING = 512 };

/* Character time of 8N1 frames at BAUD, in microseconds. */
#define CHAR_US (10ul * 1000000ul / BAUD)

static const pl_serial_avr_hw_t hw_lines = {
    .usart = 1u,
    .clock_hz = F_CPU,
    .dtr = {&PORTC, PIN_DTR},
    .rts = {&PORTC, PIN_RTS},
    .cts = PL_SERIAL_AVR_INT(4),
    .dsr = PL_SERIAL_AVR_INT(5),
    .dcd = PL_SERIAL_AVR_INT(6),
    .ri = PL_SERIAL_AVR_INT(7),
};
static const pl_serial_avr_hw_t hw_rs485 = {
    .usart = 1u, .clock_hz = F_CPU, .de = {&PORTC, PIN_DTR}};
static const pl_serial_avr_hw_t hw_console = {.usart = 0u, .clock_hz = F_CPU};

static const pl_serial_config_t control = {.baud = PEER_BAUD, .data_bits = 8u};

static _Alignas(uint16_t) uint8_t rx_ring[RING];
static _Alignas(uint16_t) uint8_t tx_ring[RING];
static pl_serial_avr_t  backend;
static pl_serial_port_t port;
static uint8_t          console_rx[2];
static uint8_t          console_tx[128];
static pl_serial_avr_t  console_backend;
static pl_serial_port_t console;

PL_SERIAL_AVR_USART_ISR(1, &backend)
PL_SERIAL_AVR_INT_ISR(4, &backend)
PL_SERIAL_AVR_INT_ISR(5, &backend)
PL_SERIAL_AVR_INT_ISR(6, &backend)
PL_SERIAL_AVR_INT_ISR(7, &backend)
PL_SERIAL_AVR_USART_ISR(0, &console_backend)

/* ---- Time: Timer 1 counts microseconds ---- */

static volatile uint16_t overflows;

ISR(TIMER1_OVF_vect)
{
    ++overflows;
}

static uint32_t now_us(void)
{
    uint16_t high;
    uint16_t low;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        high = overflows;
        low = TCNT1;
        if ((TIFR & _BV(TOV1)) != 0 && low < 0x8000u) {
            ++high; /* overflow not served yet */
        }
    }
    return ((uint32_t)high << 16) | low;
}

static void wait_us(uint16_t us)
{
    const uint32_t start = now_us();

    while (now_us() - start < us) {
    }
}

/* ---- Console ---- */

static void put_text(const char *text)
{
    while (*text != '\0') {
        text += pl_serial_write(&console, text, strlen(text));
    }
}

static void put_number(const char *name, uint32_t value)
{
    char digits[11];

    put_text(name);
    put_text(ultoa(value, digits, 10));
}

static void console_wait_idle(void)
{
    while (!pl_serial_tx_idle(&console)) {
    }
}

/* ---- Events ---- */

static volatile struct {
    uint16_t rx;
    uint16_t tx_idle;
    uint16_t error;
    uint16_t lines;
    uint32_t tx_idle_time;
} events;

static void on_event(void *ctx, uint32_t bits)
{
    (void)ctx;
    if ((bits & PL_SERIAL_EVENT_RX) != 0) {
        ++events.rx;
    }
    if ((bits & PL_SERIAL_EVENT_TX_IDLE) != 0) {
        ++events.tx_idle;
        events.tx_idle_time = now_us();
    }
    if ((bits & PL_SERIAL_EVENT_ERROR) != 0) {
        ++events.error;
    }
    if ((bits & PL_SERIAL_EVENT_LINES) != 0) {
        ++events.lines;
    }
}

/* Returns a counter that an interrupt may change. */
static uint16_t get(const volatile uint16_t *counter)
{
    uint16_t value;

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        value = *counter;
    }
    return value;
}

/* ---- Port under test ---- */

#define EVENTS_ALL                                                                                 \
    (PL_SERIAL_EVENT_RX | PL_SERIAL_EVENT_TX_IDLE | PL_SERIAL_EVENT_ERROR | PL_SERIAL_EVENT_LINES)

static size_t               ring_size = RING;
static pl_serial_callback_t callback = on_event;

/* Starts the port with a configuration. The hardware is selected by port_attach(). */
static pl_serial_status_t port_run(const pl_serial_config_t *config)
{
    if (pl_serial_running(&port)) {
        pl_serial_stop(&port);
    }
    pl_serial_callback_set(&port, EVENTS_ALL, callback, NULL); /* NULL: no callback */
    const pl_serial_status_t status = pl_serial_configure(&port, config);

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
    {
        events.rx = 0;
        events.tx_idle = 0;
        events.error = 0;
        events.lines = 0;
    }
    return status != PL_SERIAL_OK ? status : pl_serial_start(&port);
}

/* Initializes the port with the given lines and receive ring. */
static void port_attach(const pl_serial_avr_hw_t *hw, size_t rx_size)
{
    const pl_serial_buffers_t buffers = {
        .rx = rx_ring, .rx_size = rx_size, .tx = tx_ring, .tx_size = sizeof tx_ring};

    if (pl_serial_running(&port)) {
        pl_serial_stop(&port);
    }
    pl_serial_avr_init(&backend, hw);
    pl_serial_init(&port, &pl_serial_avr, &backend, &buffers);
    ring_size = rx_size;
}

static uint16_t count_of(pl_serial_count_t kind)
{
    pl_serial_stats_t stats;

    pl_serial_stats(&port, &stats);
    return stats.count[kind];
}

static bool no_errors(void)
{
    for (uint8_t i = 0; i < PL_SERIAL_COUNTS; ++i) {
        if (count_of((pl_serial_count_t)i) != 0u) {
            return false;
        }
    }
    return true;
}

static bool wait_tx_idle(uint16_t timeout_ms)
{
    const uint32_t start = now_us();

    while (!pl_serial_tx_idle(&port)) {
        if (now_us() - start > timeout_ms * 1000ul) {
            return false;
        }
    }
    return true;
}

/* ---- Character sequence ---- */

static uint8_t char_size(const pl_serial_config_t *config)
{
    return config->data_bits == 9u ? 2u : 1u;
}

/* A prime below 2^data_bits, so that the loss of a complete ring is detected. */
static uint16_t period_of(uint8_t data_bits)
{
    static const uint16_t periods[] = {31u, 61u, 127u, 251u, 509u};

    return periods[data_bits - 5u];
}

static uint16_t next(uint16_t value, uint16_t period)
{
    return value + 1u >= period ? 0u : value + 1u;
}

typedef struct {
    const pl_serial_config_t *config;
    uint16_t                  tx_value;
    uint16_t                  sent;
    uint16_t                  rx_value;
    uint16_t                  received;
    uint16_t                  mismatches;
} stream_t;

/* Writes up to max characters of the sequence, limited by count in total. */
static void stream_write(stream_t *s, uint16_t count, uint8_t max)
{
    while (s->sent < count && max-- != 0u) {
        if (pl_serial_write(&port, &s->tx_value, 1u) == 0u) { /* little-endian */
            return;
        }
        s->tx_value = next(s->tx_value, period_of(s->config->data_bits));
        ++s->sent;
    }
}

/* The beginning of the sequence, to be written at once. */
static uint16_t block[250];

static void block_fill(const pl_serial_config_t *config, uint8_t count)
{
    uint16_t value = 0;

    for (uint8_t i = 0; i < count; ++i) {
        if (config->data_bits == 9u) {
            block[i] = value;
        } else {
            ((uint8_t *)block)[i] = (uint8_t)value;
        }
        value = next(value, period_of(config->data_bits));
    }
}

/* Reads and checks up to max characters. */
static void stream_read(stream_t *s, uint8_t max)
{
    uint16_t chars[16];

    while (max != 0u) {
        const uint8_t size = char_size(s->config);
        const size_t  n = pl_serial_read(&port, chars, max < 16u ? max : 16u);

        if (n == 0u) {
            return;
        }
        for (size_t i = 0; i < n; ++i) {
            const uint16_t c = size == 2u ? chars[i] : ((const uint8_t *)chars)[i];

            s->mismatches += c != s->rx_value;
            s->rx_value = next(c, period_of(s->config->data_bits));
        }
        s->received += (uint16_t)n;
        max = (uint8_t)(max - n);
    }
}

/* ---- Peer ---- */

static peer_report_t peer;

static bool peer_transfer(peer_request_t *request)
{
    uint8_t *bytes = (uint8_t *)&peer;

    request->magic = PEER_MAGIC;
    request->check = peer_check(request, sizeof *request);
    for (uint8_t attempt = 0; attempt < 5u; ++attempt) {
        if (port_run(&control) != PL_SERIAL_OK ||
            !pl_serial_write_all(&port, request, sizeof *request)) {
            return false;
        }
        const uint32_t start = now_us();
        size_t         length = 0;

        /* Longer than the time after which the peer ends a run that has failed. */
        while (now_us() - start < 2000ul * PEER_QUIET_MS) {
            length += pl_serial_read(&port, bytes + length, sizeof peer - length);
            if (length != sizeof peer) {
                continue;
            }
            if (peer.magic == PEER_MAGIC && peer.check == peer_check(&peer, sizeof peer) &&
                (request->command == PEER_RESULT || peer.command == request->command)) {
                return true;
            }
            --length;
            memmove(bytes, bytes + 1, length);
        }
    }
    return false;
}

/* UCSRnC of the peer for a configuration, derived independently of the backend. */
static uint8_t frame_of(const pl_serial_config_t *config)
{
    uint8_t frame = config->data_bits == 9u ? 0x06u : (uint8_t)((config->data_bits - 5u) << 1);

    frame |= config->stop_bits == PL_SERIAL_STOP_BITS_2 ? 0x08u : 0u;
    frame |= config->parity == PL_SERIAL_PARITY_EVEN  ? 0x20u
             : config->parity == PL_SERIAL_PARITY_ODD ? 0x30u
                                                      : 0u;
    return frame;
}

static peer_request_t peer_run(peer_command_t command, const pl_serial_config_t *config)
{
    return (peer_request_t){
        .command = (uint8_t)command,
        .lines = PEER_LINE_CTS | PEER_LINE_DSR | PEER_LINE_DCD | PEER_LINE_RI,
        .frame = frame_of(config),
        .nine = config->data_bits == 9u,
        /* As at normal speed: at 57600 baud, the peer is 2.1% too fast like this device. */
        .divider = (uint16_t)(2u * ((PEER_CLOCK_HZ / 16u + config->baud / 2u) / config->baud)),
        .period = period_of(config->data_bits),
    };
}

/* Starts a run of the peer and the port with the configuration under test. */
static uint16_t run_begin(peer_request_t request, const pl_serial_config_t *config)
{
    EXPECT(peer_transfer(&request));
    EXPECT(port_run(config) == PL_SERIAL_OK);
    _delay_ms(2); /* the peer applies its configuration */
    return 0u;
}

/* Reads the result of a run. The peer ends it after PEER_QUIET_MS without reception. */
static uint16_t run_end(void)
{
    peer_request_t request = {.command = PEER_RESULT};

    _delay_ms(PEER_QUIET_MS);
    EXPECT(peer_transfer(&request));
    return 0u;
}

/* Reads until the line has been quiet for 30 ms after the last of the expected characters. */
static void receive(stream_t *s, uint16_t count)
{
    uint32_t last = now_us();
    uint16_t received = s->received;

    while (now_us() - last < (s->received < count ? 1000000ul : 30000ul)) {
        stream_read(s, 16u);
        if (s->received != received) {
            received = s->received;
            last = now_us();
        }
    }
}

/* ---- Tests. Each returns 0 or the source line of the failure. ---- */

typedef struct {
    uint32_t           clock_hz;
    pl_serial_config_t config;
    bool               double_speed;
    uint16_t           divider; /* 0: not supported */
} rate_t;

static uint16_t test_configuration(void)
{
    static const rate_t rates[] = {
        {8000000ul, {.baud = 100ul, .data_bits = 8u}, false, 0u}, /* divider out of range */
        {8000000ul, {.baud = 300ul, .data_bits = 8u}, false, 1667u},
        {8000000ul, {.baud = 9600ul, .data_bits = 8u}, false, 52u},
        {8000000ul, {.baud = 38400ul, .data_bits = 8u}, false, 13u},
        {8000000ul, {.baud = 57600ul, .data_bits = 8u}, true, 17u}, /* deviation 2.1% */
        {8000000ul, {.baud = 76800ul, .data_bits = 8u}, true, 13u},
        {8000000ul, {.baud = 115200ul, .data_bits = 8u}, false, 0u}, /* 3.5% */
        {8000000ul, {.baud = 139500ul, .data_bits = 8u}, false, 0u}, /* 2.4% */
        {8000000ul, {.baud = 140000ul, .data_bits = 8u}, true, 7u},  /* 2.0% */
        {8000000ul, {.baud = 250000ul, .data_bits = 8u}, false, 2u},
        {8000000ul, {.baud = 500000ul, .data_bits = 8u}, false, 1u},
        {8000000ul, {.baud = 1000000ul, .data_bits = 8u}, true, 1u},
        {8000000ul, {.baud = 1100000ul, .data_bits = 8u}, false, 0u},
        {8000000ul, {.baud = UINT32_MAX, .data_bits = 8u}, false, 0u},
        {7372800ul, {.baud = 115200ul, .data_bits = 8u}, false, 4u},
        {14745600ul, {.baud = 115200ul, .data_bits = 8u}, false, 8u},
        {16000000ul, {.baud = 14400ul, .data_bits = 8u}, false, 69u},
        {16000000ul, {.baud = 57600ul, .data_bits = 8u}, true, 35u},
        {16000000ul, {.baud = 115200ul, .data_bits = 8u}, true, 17u},
        {16000000ul, {.baud = 1ul, .data_bits = 8u}, false, 0u},
        {16000000ul, {.baud = 2000000ul, .data_bits = 8u}, true, 1u},
    };
    static const pl_serial_config_t refused[] = {
        {.baud = BAUD, .data_bits = 8u, .parity = PL_SERIAL_PARITY_MARK},
        {.baud = BAUD, .data_bits = 8u, .parity = PL_SERIAL_PARITY_SPACE},
        {.baud = BAUD, .data_bits = 8u, .stop_bits = PL_SERIAL_STOP_BITS_0_5},
        {.baud = BAUD, .data_bits = 5u, .stop_bits = PL_SERIAL_STOP_BITS_1_5},
        {.baud = BAUD, .data_bits = 8u, .flow_tx = PL_SERIAL_FLOW_XON_XOFF},
        {.baud = BAUD, .data_bits = 8u, .flow_rx = PL_SERIAL_FLOW_XON_XOFF},
        {.baud = BAUD, .data_bits = 8u, .flow_tx = PL_SERIAL_FLOW_DTR_DSR},
        {.baud = BAUD, .data_bits = 8u, .flow_rx = PL_SERIAL_FLOW_DTR_DSR},
    };
    static const pl_serial_config_t flow_tx = {
        .baud = BAUD, .data_bits = 8u, .flow_tx = PL_SERIAL_FLOW_RTS_CTS};
    static const pl_serial_config_t flow_rx = {
        .baud = BAUD, .data_bits = 8u, .flow_rx = PL_SERIAL_FLOW_RTS_CTS};

    for (uint8_t i = 0; i < sizeof rates / sizeof rates[0]; ++i) {
        const rate_t            *r = &rates[i];
        const pl_serial_avr_hw_t hw = {.usart = 1u, .clock_hz = r->clock_hz};

        port_attach(&hw, RING);
        const pl_serial_status_t status = pl_serial_configure(&port, &r->config);

        put_number(i % 9u == 0u ? "\n      " : " ", r->config.baud);
        if (r->divider == 0u) {
            EXPECT(status == PL_SERIAL_ERR_UNSUPPORTED);
            continue;
        }
        EXPECT(status == PL_SERIAL_OK);
        EXPECT(((uint16_t)UBRR1H << 8 | UBRR1L) + 1u == r->divider);
        EXPECT(((UCSR1A & _BV(U2X1)) != 0) == r->double_speed);
    }
    put_text("\n");
    EXPECT(pl_serial_configure(&port, &flow_tx) == PL_SERIAL_ERR_UNSUPPORTED);
    EXPECT(pl_serial_configure(&port, &flow_rx) == PL_SERIAL_ERR_UNSUPPORTED);
    EXPECT(pl_serial_caps(&port) == (PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_ERRORS_EXACT));
    EXPECT(pl_serial_lines_available(&port) == 0u);

    port_attach(&hw_lines, 32u);
    for (uint8_t i = 0; i < sizeof refused / sizeof refused[0]; ++i) {
        EXPECT(pl_serial_configure(&port, &refused[i]) == PL_SERIAL_ERR_UNSUPPORTED);
    }
    EXPECT(pl_serial_configure(&port, &flow_tx) == PL_SERIAL_OK);
    EXPECT(pl_serial_configure(&port, &flow_rx) == PL_SERIAL_OK);
    EXPECT(pl_serial_start(&port) == PL_SERIAL_ERR_UNSUPPORTED); /* ring too small */
    EXPECT(pl_serial_caps(&port) ==
           (PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_ERRORS_EXACT | PL_SERIAL_CAP_LINES));
    port_attach(&hw_lines, RING);
    return 0u;
}

/* Echo of count characters. With flow control in both directions, at varying speed. */
static uint16_t echo(const pl_serial_config_t *config, uint16_t count)
{
    stream_t s = {.config = config};

    TRY(run_begin(peer_run(PEER_ECHO, config), config));
    uint32_t last = now_us();

    while (s.received < count && now_us() - last < 500000ul) {
        const uint16_t received = s.received;

        stream_write(&s, count, 16u);
        stream_read(&s, 16u);
        if (s.received != received) {
            last = now_us();
        }
    }
    receive(&s, count);
    EXPECT(s.mismatches == 0u);
    EXPECT(s.received == count);
    EXPECT(no_errors());
    EXPECT(get(&events.error) == 0u);
    TRY(run_end());
    EXPECT(peer.received == count);
    EXPECT(peer.framing == 0u && peer.parity == 0u && peer.overrun == 0u);
    return 0u;
}

static uint16_t test_formats(void)
{
    enum { COUNT = 200, COUNT_9_BITS = 600 }; /* above 256, so that the ninth bit changes */

    for (uint8_t data_bits = 5; data_bits <= 9u; ++data_bits) {
        for (uint8_t parity = PL_SERIAL_PARITY_NONE; parity <= PL_SERIAL_PARITY_ODD; ++parity) {
            for (uint8_t stop_bits = 1; stop_bits <= 2u; ++stop_bits) {
                const pl_serial_config_t config = {
                    .baud = BAUD,
                    .data_bits = data_bits,
                    .parity = (pl_serial_parity_t)parity,
                    .stop_bits = stop_bits == 2u ? PL_SERIAL_STOP_BITS_2 : PL_SERIAL_STOP_BITS_1,
                };
                TRY(echo(&config, data_bits == 9u ? COUNT_9_BITS : COUNT));

                /* The duration of a transmission verifies the number of stop bits. */
                TRY(run_begin(peer_run(PEER_RECEIVE, &config), &config));
                block_fill(&config, COUNT);
                EXPECT(pl_serial_write_all(&port, block, COUNT));
                const uint32_t start = now_us();

                EXPECT(wait_tx_idle(500u));
                EXPECT(get(&events.tx_idle) == 1u);
                const uint32_t duration = events.tx_idle_time - start;
                const uint8_t  bits = (uint8_t)(1u + data_bits + (parity != 0u) + stop_bits);
                /* A bit lasts 13 * 16 cycles of 1/8 us. */
                const uint32_t expected = (uint32_t)COUNT * bits * 13u * 16u / 8u;

                EXPECT(duration > expected - 200u && duration < expected + 200u);
                TRY(run_end());
                EXPECT(peer.received == COUNT && peer.mismatches == 0u);
                EXPECT(peer.framing == 0u && peer.parity == 0u && peer.overrun == 0u);
            }
        }
    }
    return 0u;
}

static uint16_t test_rates(void)
{
    static const struct {
        uint32_t baud;
        uint16_t count;
    } rates[] = {{1200u, 50u},    {9600u, 500u},   {19200u, 1000u},
                 {38400u, 4000u}, {57600u, 6000u}, {76800u, 8000u}};

    for (uint8_t i = 0; i < sizeof rates / sizeof rates[0]; ++i) {
        const pl_serial_config_t config = {.baud = rates[i].baud, .data_bits = 8u};

        TRY(echo(&config, rates[i].count));
    }
    return 0u;
}

/* The peer transmits 9 data bits, the last of which is the parity or the stop bit of the port. */
static uint16_t line_errors(uint8_t flag, uint16_t count, uint16_t interval)
{
    const pl_serial_config_t config = {
        .baud = BAUD,
        .data_bits = 8u,
        .parity = flag == PEER_PARITY ? PL_SERIAL_PARITY_EVEN : PL_SERIAL_PARITY_NONE,
    };
    const pl_serial_config_t nine = {.baud = BAUD, .data_bits = 9u};
    peer_request_t           request = peer_run(PEER_SEND, &nine);
    stream_t                 s = {.config = &config};

    request.flags = flag;
    request.period = period_of(8u);
    request.count = count;
    request.param = interval;
    TRY(run_begin(request, &config));
    receive(&s, count);
    EXPECT(s.received == count && s.mismatches == 0u);
    EXPECT(count_of(flag == PEER_PARITY ? PL_SERIAL_COUNT_PARITY : PL_SERIAL_COUNT_FRAMING) ==
           count / interval);
    EXPECT(count_of(flag == PEER_PARITY ? PL_SERIAL_COUNT_FRAMING : PL_SERIAL_COUNT_PARITY) == 0u);
    EXPECT(count_of(PL_SERIAL_COUNT_OVERRUN) == 0u && count_of(PL_SERIAL_COUNT_RX_FULL) == 0u);
    EXPECT(get(&events.error) == count / interval);
    TRY(run_end());
    return 0u;
}

static uint16_t test_line_errors(void)
{
    TRY(line_errors(PEER_PARITY, 1000u, 10u));
    TRY(line_errors(PEER_PARITY, 1000u, 1u));
    TRY(line_errors(PEER_STOP, 1000u, 10u));
    TRY(line_errors(PEER_STOP, 1000u, 1u));
    return 0u;
}

static uint16_t test_break(void)
{
    enum { COUNT = 20 };
    peer_request_t request = peer_run(PEER_BREAK, &control);
    uint8_t        zeros = 0;
    uint8_t        c;

    request.count = COUNT;
    request.param = 2000u;
    TRY(run_begin(request, &control));
    _delay_ms(PEER_START_MS + COUNT * 8);
    EXPECT(count_of(PL_SERIAL_COUNT_FRAMING) == COUNT);
    EXPECT(pl_serial_rx_count(&port) == COUNT);
    while (pl_serial_read(&port, &c, 1u) != 0u) {
        zeros += c == 0u;
    }
    EXPECT(zeros == COUNT);
    TRY(run_end());
    return 0u;
}

/* Interrupts are disabled repeatedly for a multiple of a tenth of a character time. */
static uint16_t latency(uint8_t tenths, uint16_t *lost, uint16_t *overruns)
{
    enum { COUNT = 1000 };
    peer_request_t request = peer_run(PEER_SEND, &control);
    stream_t       s = {.config = &control};

    request.count = COUNT;
    TRY(run_begin(request, &control));
    uint32_t last = now_us();

    while (now_us() - last < 60000ul) {
        const uint16_t received = s.received;

        cli();
        for (uint8_t i = 0; i < tenths; ++i) {
            _delay_us(CHAR_US / 10.0);
        }
        sei();
        _delay_us(4.0 * CHAR_US);
        stream_read(&s, 32u);
        if (s.received != received) {
            last = now_us();
        }
    }
    *lost = COUNT - s.received;
    *overruns = count_of(PL_SERIAL_COUNT_OVERRUN);
    EXPECT(s.mismatches <= *overruns);
    EXPECT(count_of(PL_SERIAL_COUNT_RX_FULL) == 0u && count_of(PL_SERIAL_COUNT_FRAMING) == 0u);
    TRY(run_end());
    return 0u;
}

static uint16_t test_latency(void)
{
    uint16_t lost;
    uint16_t overruns;

    for (uint8_t tenths = 18; tenths <= 50u; tenths = (uint8_t)(tenths + 8u)) {
        TRY(latency(tenths, &lost, &overruns));
        put_number("\n      ", tenths / 10u);
        put_number(".", tenths % 10u);
        put_number(" characters: lost ", lost);
        put_number(", overruns ", overruns);
        EXPECT((lost == 0u) == (overruns == 0u));
        EXPECT(lost >= overruns);
        EXPECT(tenths > 20u || lost == 0u);
        EXPECT(tenths < 40u || lost != 0u);
    }
    put_text("\n");
    return 0u;
}

static uint16_t test_full(void)
{
    enum { COUNT = 300, SIZE = 64 };
    static const pl_serial_config_t configs[] = {{.baud = BAUD, .data_bits = 8u},
                                                 {.baud = BAUD, .data_bits = 9u}};

    for (uint8_t i = 0; i < 2u; ++i) {
        const pl_serial_config_t *config = &configs[i];
        const uint16_t            capacity = SIZE / char_size(config);
        peer_request_t            request = peer_run(PEER_SEND, config);
        stream_t                  s = {.config = config};

        port_attach(&hw_lines, SIZE);
        request.count = COUNT;
        TRY(run_begin(request, config));
        _delay_ms(PEER_START_MS + 120);
        EXPECT(pl_serial_rx_count(&port) == capacity);
        EXPECT(count_of(PL_SERIAL_COUNT_RX_FULL) == COUNT - capacity);
        EXPECT(count_of(PL_SERIAL_COUNT_OVERRUN) == 0u);
        EXPECT(get(&events.rx) == capacity && get(&events.error) == COUNT - capacity);
        stream_read(&s, UINT8_MAX);
        EXPECT(s.received == capacity && s.mismatches == 0u);
        TRY(run_end());
    }
    port_attach(&hw_lines, RING);
    return 0u;
}

/* ---- Reading in the callback ---- */

static stream_t      callback_stream;
static volatile bool callback_changed;

static void read_in_callback(void *ctx, uint32_t bits)
{
    (void)ctx;
    if ((bits & PL_SERIAL_EVENT_RX) == 0) {
        return;
    }
    if (callback_stream.received % 64u == 10u) {
        /* The characters found do not change, although one and a half arrive. */
        const size_t before = pl_serial_rx_count(&port);

        _delay_us(1.5 * CHAR_US);
        callback_changed = callback_changed || pl_serial_rx_count(&port) != before || before != 1u;
    }
    while (pl_serial_rx_count(&port) != 0u) {
        stream_read(&callback_stream, 16u);
    }
}

static uint16_t test_callback(void)
{
    enum { COUNT = 2000 };
    peer_request_t request = peer_run(PEER_SEND, &control);

    request.count = COUNT;
    EXPECT(peer_transfer(&request));
    callback_stream = (stream_t){.config = &control};
    callback_changed = false;
    callback = read_in_callback;
    const pl_serial_status_t status = port_run(&control);

    callback = on_event;
    EXPECT(status == PL_SERIAL_OK);
    _delay_ms(PEER_START_MS + COUNT * 0.27);
    pl_serial_stop(&port);
    EXPECT(callback_stream.received == COUNT);
    EXPECT(callback_stream.mismatches == 0u);
    EXPECT(!callback_changed);
    EXPECT(no_errors());
    TRY(run_end());
    return 0u;
}

/* ---- Transmission ---- */

static uint16_t test_discard(void)
{
    block_fill(&control, 250u);

    /* During a transmission: the characters held by the USART are completed. */
    TRY(run_begin(peer_run(PEER_RECEIVE, &control), &control));
    EXPECT(pl_serial_write_all(&port, block, 250u));
    wait_us(20u * CHAR_US);
    pl_serial_tx_discard(&port);
    pl_serial_tx_discard(&port);
    EXPECT(pl_serial_tx_space(&port) == RING);
    EXPECT(!pl_serial_tx_idle(&port));
    EXPECT(get(&events.tx_idle) == 0u);
    EXPECT(wait_tx_idle(5u));
    EXPECT(get(&events.tx_idle) == 1u);
    TRY(run_end());
    EXPECT(peer.received >= 20u && peer.received <= 23u);
    EXPECT(peer.mismatches == 0u && peer.framing == 0u);

    /* Before the first character. */
    TRY(run_begin(peer_run(PEER_RECEIVE, &control), &control));
    cli();
    EXPECT(pl_serial_write_all(&port, block, 10u));
    pl_serial_tx_discard(&port);
    sei();
    EXPECT(pl_serial_tx_idle(&port));
    EXPECT(get(&events.tx_idle) == 1u);
    /* New characters are accepted immediately. */
    EXPECT(pl_serial_write_all(&port, block, 10u));
    EXPECT(wait_tx_idle(10u));
    EXPECT(get(&events.tx_idle) == 2u);
    TRY(run_end());
    EXPECT(peer.received == 10u && peer.mismatches == 0u);
    return 0u;
}

/* The next write happens at different times around the end of a transmission. */
static uint16_t test_restart_transmission(void)
{
    enum { ROUNDS = 400 };
    stream_t s = {.config = &control};

    TRY(run_begin(peer_run(PEER_RECEIVE, &control), &control));
    for (uint16_t i = 0; i < ROUNDS; ++i) {
        stream_write(&s, (uint16_t)(s.sent + 1u), 1u);
        wait_us((uint16_t)((i * 53u) % (2u * CHAR_US))); /* 0 to 2 character times */
        EXPECT(get(&events.tx_idle) <= i + 1u);
    }
    EXPECT(wait_tx_idle(5u));
    TRY(run_end());
    EXPECT(peer.received == ROUNDS && peer.mismatches == 0u && peer.framing == 0u);
    return 0u;
}

/*
 * The next character is written around the end of the preceding one. The completion of the
 * preceding character must not be reported as its own.
 */
static uint16_t test_transmit_complete(void)
{
    enum { ROUNDS = 4000 };
    stream_t s = {.config = &control};

    TRY(run_begin(peer_run(PEER_RECEIVE, &control), &control));
    for (uint16_t i = 0; i < ROUNDS; ++i) {
        stream_write(&s, (uint16_t)(s.sent + 1u), 1u);
        _delay_loop_2((uint16_t)(1u + i % 400u)); /* up to 200 us in steps of 4 cycles */
        const uint32_t start = now_us();

        stream_write(&s, (uint16_t)(s.sent + 1u), 1u);
        EXPECT(wait_tx_idle(5u));
        EXPECT(events.tx_idle_time - start >= CHAR_US);
    }
    /* In some rounds the first character ended before the second was written, in others not. */
    const uint16_t separate = get(&events.tx_idle) - ROUNDS;

    put_number(" ended before the write in ", separate);
    put_number(" of ", ROUNDS);
    EXPECT(separate > ROUNDS / 10u && separate < ROUNDS - ROUNDS / 10u);
    TRY(run_end());
    EXPECT(peer.received == 2u * ROUNDS && peer.mismatches == 0u && peer.framing == 0u);
    return 0u;
}

/* Characters that are written one by one, but in time, follow each other without a gap. */
static uint16_t test_continuous_transmission(void)
{
    enum { COUNT = 200 };
    stream_t s = {.config = &control};

    TRY(run_begin(peer_run(PEER_RECEIVE, &control), &control));
    const uint32_t start = now_us();

    while (s.sent < COUNT) {
        stream_write(&s, COUNT, 1u);
        while ((UCSR1B & _BV(UDRIE1)) != 0u) { /* until the last character is being transmitted */
        }
    }
    EXPECT(wait_tx_idle(5u));
    EXPECT(get(&events.tx_idle) == 1u);
    EXPECT(events.tx_idle_time - start < (COUNT + 1u) * CHAR_US);
    TRY(run_end());
    EXPECT(peer.received == COUNT && peer.mismatches == 0u && peer.framing == 0u);
    return 0u;
}

static uint16_t test_stop(void)
{
    enum { COUNT = 100 };
    peer_request_t request = peer_run(PEER_SEND, &control);
    stream_t       s = {.config = &control};

    /* The characters held by the USART at the stop remain readable. */
    request.count = COUNT;
    TRY(run_begin(request, &control));
    while (pl_serial_rx_count(&port) < COUNT / 2u) {
    }
    cli();
    _delay_us(1.8 * CHAR_US);
    pl_serial_stop(&port);
    sei();
    const size_t available = pl_serial_rx_count(&port);

    EXPECT(available >= COUNT / 2u + 1u);
    stream_read(&s, COUNT);
    EXPECT(s.received == available && s.mismatches == 0u);
    EXPECT(no_errors());
    _delay_ms(30);
    TRY(run_end());

    /* Repeated during a transmission: no interrupt remains active, the port works again. */
    TRY(run_begin(peer_run(PEER_RECEIVE, &control), &control));
    for (uint8_t i = 0; i < 100u; ++i) {
        s = (stream_t){.config = &control};
        stream_write(&s, 20u, 20u);
        _delay_us(300);
        pl_serial_stop(&port);
        EXPECT((UCSR1B & (_BV(RXCIE1) | _BV(TXCIE1) | _BV(UDRIE1) | _BV(RXEN1))) == 0u);
        EXPECT((EIMSK & 0xF0u) == 0u);
        EXPECT(pl_serial_start(&port) == PL_SERIAL_OK);
        EXPECT(pl_serial_tx_idle(&port));
    }
    TRY(run_end());
    TRY(echo(&control, 500u));
    return 0u;
}

/* ---- Flow control and lines ---- */

static uint16_t test_cts(void)
{
    enum { COUNT = 250 };
    static const pl_serial_config_t config = {
        .baud = BAUD, .data_bits = 8u, .flow_tx = PL_SERIAL_FLOW_RTS_CTS};
    uint16_t most = 0;

    block_fill(&config, COUNT);
    for (uint8_t i = 0; i < 10u; ++i) {
        peer_request_t request = peer_run(PEER_RECEIVE, &config);

        request.flags = PEER_PAUSE;
        request.param = (uint16_t)(50u + i);
        TRY(run_begin(request, &config));
        /* Written before the peer releases CTS, so that only the interrupt can stop the port. */
        EXPECT(pl_serial_write_all(&port, block, COUNT));
        EXPECT(wait_tx_idle(500u));
        EXPECT(get(&events.tx_idle) == 1u);
        TRY(run_end());
        EXPECT(peer.received == COUNT && peer.mismatches == 0u && peer.overrun == 0u);
        most = peer.extra > most ? peer.extra : most;
    }
    put_number(" at most ", most);
    put_text(" characters after CTS was released");
    EXPECT(most <= 2u);

    /* Paused from the beginning: nothing is transmitted, and a discard ends the transmission. */
    peer_request_t released = {.command = PEER_LINES, .lines = 0u};

    EXPECT(peer_transfer(&released));
    EXPECT(port_run(&config) == PL_SERIAL_OK);
    stream_t s = {.config = &config};

    stream_write(&s, 10u, 10u);
    _delay_ms(5);
    EXPECT(!pl_serial_tx_idle(&port));
    EXPECT(pl_serial_tx_space(&port) == RING - 10u);
    pl_serial_tx_discard(&port);
    EXPECT(pl_serial_tx_idle(&port));
    EXPECT(get(&events.tx_idle) == 1u);
    return 0u;
}

static uint16_t test_rts(void)
{
    static const struct {
        uint8_t  data_bits;
        uint8_t  late; /* characters transmitted after RTS has been released */
        uint16_t ring;
    } cases[] = {{8u, 0u, 64u}, {8u, 13u, 64u}, {9u, 13u, 128u}, {8u, 60u, 256u}};
    enum { COUNT = 1000 };

    for (uint8_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        const pl_serial_config_t config = {
            .baud = BAUD, .data_bits = cases[i].data_bits, .flow_rx = PL_SERIAL_FLOW_RTS_CTS};
        peer_request_t request = peer_run(PEER_SEND, &config);
        stream_t       s = {.config = &config};

        port_attach(&hw_lines, cases[i].ring);
        request.flags = PEER_FLOW;
        request.count = COUNT;
        request.param = cases[i].late;
        TRY(run_begin(request, &config));
        EXPECT((PORTC & PIN_RTS) == 0u);
        uint32_t last = now_us();

        while (now_us() - last < 100000ul) { /* half the speed of the peer */
            const uint16_t received = s.received;

            _delay_ms(4);
            stream_read(&s, 8u);
            if (s.received != received) {
                last = now_us();
            }
        }
        EXPECT(s.received == COUNT && s.mismatches == 0u);
        EXPECT(no_errors());
        pl_serial_stop(&port);
        EXPECT((PORTC & PIN_RTS) != 0u);
        TRY(run_end());
        EXPECT(peer.extra >= 2u); /* the peer has been paused */
    }
    port_attach(&hw_lines, RING);
    return 0u;
}

static uint16_t test_lines(void)
{
    static const uint32_t inputs[] = {PL_SERIAL_LINE_CTS, PL_SERIAL_LINE_DSR, PL_SERIAL_LINE_DCD,
                                      PL_SERIAL_LINE_RI};
    uint8_t               previous = 0x0Fu;
    peer_request_t        request = {.command = PEER_LINES, .lines = previous};
    uint32_t              lines;

    EXPECT(peer_transfer(&request));
    for (uint8_t i = 0; i < 32u; ++i) {
        const uint8_t  value = (uint8_t)((i * 7u) & 0x0Fu);
        const uint32_t outputs = i & 3u; /* DTR, RTS */
        uint32_t       expected = outputs;

        for (uint8_t k = 0; k < 4u; ++k) {
            expected |= (value & _BV(k)) != 0 ? inputs[k] : 0u;
        }
        EXPECT(pl_serial_lines_set(&port, PL_SERIAL_LINE_OUTPUTS, outputs) == PL_SERIAL_OK);
        request.lines = value;
        EXPECT(peer_transfer(&request)); /* starts the port, clears the events */
        _delay_us(100);
        EXPECT(get(&events.lines) == (uint8_t)__builtin_popcount(value ^ previous));
        EXPECT(pl_serial_lines_get(&port, &lines) == PL_SERIAL_OK && lines == expected);
        EXPECT(((peer.extra & PEER_LINE_DTR) != 0) == ((outputs & PL_SERIAL_LINE_DTR) != 0));
        EXPECT(((peer.extra & PEER_LINE_RTS) != 0) == ((outputs & PL_SERIAL_LINE_RTS) != 0));
        previous = value;
    }
    EXPECT(pl_serial_lines_set(&port, PL_SERIAL_LINE_OUTPUTS, PL_SERIAL_LINE_OUTPUTS) ==
           PL_SERIAL_OK);
    return 0u;
}

/* ---- RS-485 ---- */

static uint16_t test_rs485(void)
{
    static const pl_serial_rs485_t modes[] = {
        {.enabled = true, .receive_own = true},
        {.enabled = true, .receive_own = false},
        {.enabled = true, .active_low = true, .receive_own = true},
    };
    static const pl_serial_rs485_t delayed = {.enabled = true, .delay_after_us = 100u};
    int16_t                        lag_min = INT16_MAX;
    int16_t                        lag_max = INT16_MIN;

    port_attach(&hw_rs485, RING);
    EXPECT((pl_serial_caps(&port) & PL_SERIAL_CAP_RS485) != 0u);
    EXPECT(pl_serial_rs485_set(&port, &delayed) == PL_SERIAL_ERR_UNSUPPORTED);
    for (uint8_t i = 0; i < 30u; ++i) {
        const pl_serial_rs485_t *mode = &modes[i % 3u];
        peer_request_t           request = peer_run(PEER_DRIVER, &control);
        uint8_t                  zero_last[20];

        for (uint8_t k = 0; k < sizeof zero_last; ++k) {
            zero_last[k] = (uint8_t)(sizeof zero_last - 1u - k);
        }
        request.flags = mode->active_low ? PEER_LOW : 0u;
        if (pl_serial_running(&port)) {
            pl_serial_stop(&port);
        }
        EXPECT(pl_serial_rs485_set(&port, mode) == PL_SERIAL_OK);
        TRY(run_begin(request, &control));
        wait_us((uint16_t)(i * 7u));
        EXPECT(pl_serial_write_all(&port, zero_last, sizeof zero_last));
        EXPECT(wait_tx_idle(20u));
        EXPECT(((PORTC & PIN_DTR) != 0) == mode->active_low);
        TRY(run_end());
        EXPECT(peer.received == 1u);
        EXPECT(peer.lead < 0x8000u);
        const int16_t lag = (int16_t)peer.lag;

        lag_min = lag < lag_min ? lag : lag_min;
        lag_max = lag > lag_max ? lag : lag_max;
    }
    put_number(" disabled ", (uint32_t)(lag_min < 0 ? 0 : lag_min) / 2u);
    put_number(" to ", (uint32_t)(lag_max < 0 ? 0 : lag_max) / 2u);
    put_text(" us after the stop bit");
    EXPECT(lag_min >= 0);
    EXPECT(lag_max < 200); /* 100 us */

    /* The receiver is off during the transmission and works afterwards. */
    pl_serial_stop(&port);
    EXPECT(pl_serial_rs485_set(&port, &modes[1]) == PL_SERIAL_OK);
    TRY(run_begin(peer_run(PEER_ECHO, &control), &control));
    stream_t s = {.config = &control};

    stream_write(&s, 100u, 100u);
    EXPECT(wait_tx_idle(100u));
    _delay_ms(5);
    const uint16_t late = (uint16_t)pl_serial_rx_count(&port);

    EXPECT(late <= 3u);
    TRY(run_end());

    peer_request_t request = peer_run(PEER_SEND, &control);

    request.count = 100u;
    TRY(run_begin(request, &control));
    s = (stream_t){.config = &control};
    receive(&s, 100u);
    EXPECT(s.received == 100u && s.mismatches == 0u && no_errors());
    TRY(run_end());
    port_attach(&hw_lines, RING);
    return 0u;
}

/* ---- Load ---- */

/* Both ports transfer data at the same time. */
static uint16_t test_two_ports(void)
{
    enum { COUNT = 3000 };
    stream_t s = {.config = &control};
    uint16_t dots = 0;

    TRY(run_begin(peer_run(PEER_ECHO, &control), &control));
    put_text("\n      ");
    while (s.received < COUNT && s.mismatches == 0u && dots < 5000u) {
        stream_write(&s, COUNT, 16u);
        stream_read(&s, 16u);
        if (pl_serial_tx_space(&console) > 16u) {
            dots += (uint16_t)pl_serial_write(&console, dots % 71u == 70u ? "\n      " : ".",
                                              dots % 71u == 70u ? 7u : 1u);
        }
    }
    put_text("\n");
    console_wait_idle();
    EXPECT(s.received == COUNT && s.mismatches == 0u && no_errors());
    TRY(run_end());
    EXPECT(peer.received == COUNT && peer.overrun == 0u);
    return 0u;
}

/* Flow control in both directions, random block sizes, pauses and interrupt latencies. */
static uint16_t test_random(uint32_t seed)
{
    enum { COUNT = 6000 };
    static const pl_serial_config_t config = {.baud = 76800u,
                                              .data_bits = 8u,
                                              .flow_tx = PL_SERIAL_FLOW_RTS_CTS,
                                              .flow_rx = PL_SERIAL_FLOW_RTS_CTS};
    peer_request_t                  request = peer_run(PEER_ECHO, &config);
    stream_t                        s = {.config = &config};

    srandom(seed);
    port_attach(&hw_lines, 64u);
    request.flags = PEER_FLOW;
    request.param = 8u;
    TRY(run_begin(request, &config));
    uint32_t last = now_us();

    while (s.received < COUNT && now_us() - last < 500000ul) {
        const uint16_t received = s.received;
        const uint32_t r = (uint32_t)random();

        stream_write(&s, COUNT, (uint8_t)(r & 0x3Fu));
        stream_read(&s, (uint8_t)((r >> 6) & 0x3Fu));
        if (((r >> 12) & 7u) == 0u) {
            _delay_ms(5);
        }
        if (((r >> 15) & 3u) == 0u) {
            cli();
            for (uint8_t i = (uint8_t)((r >> 17) & 0x0Fu); i != 0u; --i) {
                _delay_us(12); /* at most 180 us, 1.4 characters */
            }
            sei();
        }
        if (s.received != received) {
            last = now_us();
        }
    }
    EXPECT(s.mismatches == 0u);
    EXPECT(no_errors());
    EXPECT(s.received == COUNT);
    TRY(run_end());
    EXPECT(peer.received == COUNT && peer.overrun == 0u && peer.framing == 0u);
    port_attach(&hw_lines, RING);
    return 0u;
}

static uint16_t test_random_transfers(void)
{
    for (uint8_t seed = 1; seed <= 10u; ++seed) {
        const uint16_t line = test_random(seed);

        if (line != 0u) {
            put_number(" seed ", seed);
            return line;
        }
    }
    return 0u;
}

/* Longest time that interrupts take from the main loop, in cycles, within a number of ms. */
static uint16_t longest_interrupt(uint8_t ms)
{
    uint16_t       longest = 0;
    uint16_t       idle = UINT16_MAX;
    const uint32_t end = now_us() + ms * 1000ul;

    while ((int32_t)(end - now_us()) > 0) {
        TIMSK &= (uint8_t)~_BV(TOIE1); /* the interrupt of Timer 1 is not part of the result */
        uint16_t last = TCNT3;

        for (uint8_t i = 0; i < 200u; ++i) {
            const uint16_t now = TCNT3;
            const uint16_t step = now - last;

            last = now;
            longest = step > longest ? step : longest;
            idle = step < idle ? step : idle;
        }
        TIMSK |= _BV(TOIE1);
    }
    return longest - idle;
}

static uint16_t test_load(void)
{
    peer_request_t request = peer_run(PEER_SEND, &control);

    TCCR3B = _BV(CS30);
    request.count = 100u;
    EXPECT(peer_transfer(&request));
    callback = NULL;
    const pl_serial_status_t status = port_run(&control);

    callback = on_event;
    EXPECT(status == PL_SERIAL_OK);
    const uint16_t rx = longest_interrupt(60u);

    TRY(run_end());
    TRY(run_begin(peer_run(PEER_RECEIVE, &control), &control));
    block_fill(&control, 200u);
    EXPECT(pl_serial_write_all(&port, block, 200u));
    const uint16_t tx = longest_interrupt(40u); /* ends before the end of the transmission */

    TRY(run_end());
    put_number(" longest: receive ", rx);
    put_number(" cycles, transmit ", tx);
    put_text(" cycles");
    EXPECT(rx < CHAR_US * (F_CPU / 1000000ul) / 2u);
    EXPECT(tx < CHAR_US * (F_CPU / 1000000ul) / 2u);
    return 0u;
}

int main(void)
{
    static const struct {
        const char *name;
        uint16_t (*run)(void);
    } tests[] = {
        {"configuration", test_configuration},
        {"formats, 30", test_formats},
        {"baud rates", test_rates},
        {"parity and framing errors", test_line_errors},
        {"break", test_break},
        {"interrupts disabled", test_latency},
        {"receive ring full", test_full},
        {"reading in the callback", test_callback},
        {"transmit discard", test_discard},
        {"writes at the end of transmission", test_restart_transmission},
        {"end of a character", test_transmit_complete},
        {"continuous transmission", test_continuous_transmission},
        {"stop and restart", test_stop},
        {"transmit flow control", test_cts},
        {"receive flow control", test_rts},
        {"modem lines", test_lines},
        {"RS-485", test_rs485},
        {"two ports", test_two_ports},
        {"random transfers", test_random_transfers},
        {"interrupt load", test_load},
    };
    const pl_serial_buffers_t console_buffers = {.rx = console_rx,
                                                 .rx_size = sizeof console_rx,
                                                 .tx = console_tx,
                                                 .tx_size = sizeof console_tx};
    uint8_t                   failures = 0;

    /* Outputs released, inputs with pull-up resistors. */
    PORTC |= PIN_RTS | PIN_DTR;
    DDRC |= PIN_RTS | PIN_DTR;
    PORTE |= _BV(4) | _BV(5) | _BV(6) | _BV(7);
    PORTD |= _BV(2);
    TCCR1B = _BV(CS11);
    TIMSK |= _BV(TOIE1);
    sei();

    pl_serial_avr_init(&console_backend, &hw_console);
    pl_serial_init(&console, &pl_serial_avr, &console_backend, &console_buffers);
    if (pl_serial_configure(&console, &control) != PL_SERIAL_OK ||
        pl_serial_start(&console) != PL_SERIAL_OK) {
        abort();
    }
    port_attach(&hw_lines, RING);
    _delay_ms(100);
    put_text("\npl-serial, ATmega128A\n");
    for (uint8_t i = 0; i < sizeof tests / sizeof tests[0]; ++i) {
        put_text(tests[i].name);
        put_text(":");
        console_wait_idle();
        const uint16_t line = tests[i].run();

        if (line != 0u) {
            ++failures;
            put_number(" FAIL, bench_target.c:", line);
            port_attach(&hw_lines, RING);
        } else {
            put_text(" pass");
        }
        put_text("\n");
    }
    put_number("", failures);
    put_text(" failed\n");
    for (;;) {
    }
}
