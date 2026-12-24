/**
 * @file  peer.c
 * @brief Peer of the port under test, for an Arduino Uno (ATmega328P, 16 MHz).
 *
 * Independent of pl-serial: the USART is polled, so that an error of the library cannot be
 * compensated by the same error here. Connections: see README.md.
 */
#include "peer_protocol.h"

#include <avr/io.h>
#include <stdbool.h>
#include <util/delay.h>

/* Pins of port D. */
#define PIN_RXD _BV(0)
#define PIN_TXD _BV(1)
#define PIN_RTS _BV(2)
#define PIN_CTS _BV(3)
#define PIN_DTR _BV(4) /* also the driver enable */
#define PIN_DSR _BV(5)
#define PIN_DCD _BV(6)
#define PIN_RI  _BV(7)

#define FRAME_8N1       (_BV(UCSZ01) | _BV(UCSZ00))
#define DIVIDER_CONTROL ((F_CPU / 8u + PEER_BAUD / 2u) / PEER_BAUD)

/* Timer 1 counts in units of 0.5 us and overflows every 32.8 ms. */
#define TICKS_PER_MS 2000u

enum { BUFFER = 512, BUFFER_HIGH = 256, BUFFER_LOW = 64 };

static uint16_t      buffer[BUFFER];
static peer_report_t report;

/* ---- Time ---- */

/* Restarts the measurement of a timeout. */
static void timeout_start(void)
{
    TCNT1 = 0;
    TIFR1 = _BV(TOV1);
}

/* Returns true once the given number of timer periods has passed. */
static bool timeout_expired(uint8_t *periods)
{
    if ((TIFR1 & _BV(TOV1)) != 0) {
        TIFR1 = _BV(TOV1);
        --*periods;
    }
    return *periods == 0;
}

/* ---- USART ---- */

static void usart_setup(uint16_t divider, uint8_t frame, bool nine)
{
    UCSR0B = 0;
    UBRR0 = divider - 1u;
    UCSR0A = _BV(U2X0);
    UCSR0C = frame;
    UCSR0B = (uint8_t)(_BV(RXEN0) | _BV(TXEN0) | (nine ? _BV(UCSZ02) : 0));
}

static bool rx_ready(void)
{
    return (UCSR0A & _BV(RXC0)) != 0;
}

/* Reads a character and counts its errors. */
static uint16_t rx_read(void)
{
    const uint8_t  status = UCSR0A;
    const uint16_t high = (UCSR0B & _BV(RXB80)) != 0 ? 0x100u : 0u;
    const uint16_t c = high | UDR0;

    report.framing += (status & _BV(FE0)) != 0;
    report.parity += (status & _BV(UPE0)) != 0;
    report.overrun += (status & _BV(DOR0)) != 0;
    return c;
}

static bool tx_ready(void)
{
    return (UCSR0A & _BV(UDRE0)) != 0;
}

static void tx_write(uint16_t c)
{
    if ((c & 0x100u) != 0) {
        UCSR0B |= _BV(TXB80);
    } else {
        UCSR0B &= (uint8_t)~_BV(TXB80);
    }
    UDR0 = (uint8_t)c;
    UCSR0A = _BV(U2X0) | _BV(TXC0); /* clears the flag of the preceding character */
}

static void tx_wait_complete(void)
{
    while ((UCSR0A & _BV(TXC0)) == 0) {
    }
}

/* ---- Protocol ---- */

static void send_report(uint8_t command)
{
    const uint8_t *bytes = (const uint8_t *)&report;

    report.magic = PEER_MAGIC;
    report.command = command;
    report.check = peer_check(&report, sizeof report);
    _delay_ms(1); /* a half-duplex port switches its receiver on */
    for (uint8_t i = 0; i < sizeof report; ++i) {
        while (!tx_ready()) {
        }
        tx_write(bytes[i]);
    }
    tx_wait_complete();
}

/* Waits for a valid request. Other characters are skipped. */
static void receive_request(peer_request_t *request)
{
    uint8_t *bytes = (uint8_t *)request;
    uint8_t  length = 0;

    for (;;) {
        while (!rx_ready()) {
        }
        bytes[length++] = (uint8_t)rx_read();
        if (length < sizeof *request) {
            continue;
        }
        if (request->magic == PEER_MAGIC &&
            request->check == peer_check(request, sizeof *request)) {
            return;
        }
        for (uint8_t i = 1; i < length; ++i) {
            bytes[i - 1u] = bytes[i];
        }
        --length;
    }
}

/* ---- Lines ---- */

static void lines_set(uint8_t lines)
{
    uint8_t port = PORTD & (uint8_t)~(PIN_CTS | PIN_DSR | PIN_DCD | PIN_RI);

    port |= (lines & PEER_LINE_CTS) != 0 ? 0 : PIN_CTS;
    port |= (lines & PEER_LINE_DSR) != 0 ? 0 : PIN_DSR;
    port |= (lines & PEER_LINE_DCD) != 0 ? 0 : PIN_DCD;
    port |= (lines & PEER_LINE_RI) != 0 ? 0 : PIN_RI;
    PORTD = port;
}

static uint8_t lines_get(void)
{
    return (uint8_t)(((PIND & PIN_RTS) != 0 ? 0 : PEER_LINE_RTS) |
                     ((PIND & PIN_DTR) != 0 ? 0 : PEER_LINE_DTR));
}

/* Flow control of the transmitter by RTS. */
typedef struct {
    uint16_t credit; /* characters that may follow after RTS has been released */
    bool     blocked;
} gate_t;

/* Returns true if the next character may be transmitted, which it then must be. */
static bool gate_open(const peer_request_t *request, gate_t *gate)
{
    if ((request->flags & PEER_FLOW) == 0) {
        return true;
    }
    if ((PIND & PIN_RTS) == 0) {
        gate->credit = request->param;
        gate->blocked = false;
        return true;
    }
    if (gate->credit != 0) {
        --gate->credit;
        return true;
    }
    report.extra += !gate->blocked;
    gate->blocked = true;
    return false;
}

/* ---- Runs ---- */

static uint8_t quiet_periods(bool started)
{
    return started ? 1u : 30u; /* 33 ms, 1 s */
}

static void run_echo(const peer_request_t *request)
{
    uint16_t head = 0;
    uint16_t tail = 0;
    gate_t   gate = {.credit = request->param};
    uint8_t  periods = quiet_periods(false);

    timeout_start();
    while (head != tail || !timeout_expired(&periods)) {
        if (rx_ready()) {
            const uint16_t c = rx_read();

            ++report.received;
            if ((uint16_t)(head - tail) < BUFFER) {
                buffer[head++ % BUFFER] = c;
            } else {
                ++report.overrun;
            }
            timeout_start();
            periods = quiet_periods(true);
        }
        if ((request->flags & PEER_FLOW) != 0) {
            const uint16_t used = head - tail;

            if (used > BUFFER_HIGH) {
                PORTD |= PIN_CTS;
            } else if (used < BUFFER_LOW) {
                PORTD &= (uint8_t)~PIN_CTS;
            }
        }
        if (head != tail && tx_ready() && gate_open(request, &gate)) {
            tx_write(buffer[tail++ % BUFFER]);
            timeout_start();
        }
    }
}

static void run_send(const peer_request_t *request)
{
    uint16_t value = 0;
    uint16_t until_error = request->param / 2u;
    gate_t   gate = {.credit = request->param};

    _delay_ms(PEER_START_MS);
    for (uint16_t i = 0; i < request->count;) {
        if (!tx_ready() || !gate_open(request, &gate)) {
            continue;
        }
        uint16_t c = value;

        if ((request->flags & (PEER_PARITY | PEER_STOP)) != 0) {
            const bool error = until_error == 0;

            until_error = error ? request->param - 1u : until_error - 1u;
            const bool bit8 =
                (request->flags & PEER_STOP) != 0 || __builtin_parity((uint8_t)value) != 0;

            c |= bit8 != error ? 0x100u : 0u;
        }
        tx_write(c);
        ++i;
        value = value + 1u == request->period ? 0u : value + 1u;
    }
    tx_wait_complete();
    report.received = request->count;
}

static void run_receive(const peer_request_t *request)
{
    uint16_t expected = 0;
    uint8_t  periods = quiet_periods(false);
    bool     paused = false;

    timeout_start();
    while (!timeout_expired(&periods)) {
        if (rx_ready()) {
            const uint16_t c = rx_read();

            report.mismatches += c != expected;
            expected = c + 1u >= request->period ? 0u : c + 1u;
            ++report.received;
            report.extra += paused;
            if ((request->flags & PEER_PAUSE) != 0 && report.received == request->param) {
                PORTD |= PIN_CTS;
                paused = true;
            }
            timeout_start();
            periods = quiet_periods(true);
        } else if (paused && TCNT1 > 20u * TICKS_PER_MS) {
            PORTD &= (uint8_t)~PIN_CTS;
            paused = false;
            timeout_start();
        }
    }
}

static void run_break(const peer_request_t *request)
{
    PORTD &= (uint8_t)~PIN_TXD;
    DDRD |= PIN_TXD;
    _delay_ms(PEER_START_MS);
    for (uint16_t i = 0; i < request->count; ++i) {
        UCSR0B &= (uint8_t)~_BV(TXEN0); /* the pin is an output at low level */
        for (uint16_t t = 0; t < request->param; ++t) {
            _delay_us(1);
        }
        UCSR0B |= _BV(TXEN0);
        _delay_ms(2);
    }
    DDRD &= (uint8_t)~PIN_TXD;
    PORTD |= PIN_TXD;
}

/* The last character must be 0, so that the last edge is the beginning of the stop bit. */
static void run_driver(const peer_request_t *request)
{
    const uint8_t enabled = (request->flags & PEER_LOW) != 0 ? 0 : PIN_DTR;
    const uint8_t bits = (request->frame & _BV(USBS0)) != 0 ? 2u : 1u;
    uint8_t       periods = quiet_periods(false);

    timeout_start();
    while ((PIND & PIN_DTR) != enabled) {
        if (timeout_expired(&periods)) {
            return;
        }
    }
    const uint16_t on = TCNT1;

    while ((PIND & PIN_RXD) != 0) {
        if (timeout_expired(&periods)) {
            return;
        }
    }
    const uint16_t start = TCNT1;
    uint16_t       last = start;
    uint8_t        previous = 0;
    uint8_t        pins;

    do {
        pins = PIND;
        const uint8_t level = pins & PIN_RXD;

        if (level != previous) {
            last = TCNT1;
            previous = level;
        }
        if (timeout_expired(&periods)) {
            return;
        }
    } while ((pins & PIN_DTR) == enabled);
    const uint16_t off = TCNT1;

    report.received = 1;
    report.lead = start - on;
    /* One bit lasts divider * 8 cycles, which is divider ticks. */
    report.lag = (uint16_t)(off - last - bits * request->divider);
}

int main(void)
{
    peer_request_t request;

    PORTD = PIN_RTS | PIN_DTR | PIN_RXD; /* pull-ups; the outputs are asserted */
    DDRD = PIN_CTS | PIN_DSR | PIN_DCD | PIN_RI;
    TCCR1B = _BV(CS11);
    usart_setup(DIVIDER_CONTROL, FRAME_8N1, false);
    for (;;) {
        receive_request(&request);
        if (request.command == PEER_RESULT) {
            send_report(report.command);
            continue;
        }
        report = (peer_report_t){.command = request.command};
        lines_set(request.lines);
        if (request.command == PEER_LINES) {
            _delay_us(20);
            report.extra = lines_get();
            send_report(request.command);
            continue;
        }
        send_report(request.command);
        usart_setup(request.divider, request.frame, request.nine != 0);
        switch (request.command) {
        case PEER_ECHO:
            run_echo(&request);
            break;
        case PEER_SEND:
            run_send(&request);
            break;
        case PEER_RECEIVE:
            run_receive(&request);
            break;
        case PEER_BREAK:
            run_break(&request);
            break;
        case PEER_DRIVER:
            run_driver(&request);
            break;
        default:
            break;
        }
        PORTD &= (uint8_t)~PIN_CTS;
        usart_setup(DIVIDER_CONTROL, FRAME_8N1, false);
    }
}
