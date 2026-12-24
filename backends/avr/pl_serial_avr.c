/**
 * @file  pl_serial_avr.c
 * @brief ATmega128A backend of pl_serial.
 *
 * Section and table numbers refer to the ATmega128A datasheet, 8151J.
 *
 * Reception: the receive complete interrupt stores one character. The error flags and the ninth
 * data bit belong to the character that the next read of the data register returns, so they are
 * read first (section 25.7.4).
 *
 * Transmission: the data register empty interrupt passes characters to the USART. When the ring is
 * empty, the transmit complete interrupt is enabled instead, which reports the end of the last stop
 * bit. At most one of the two is enabled, and none while characters wait for CTS.
 *
 * Modem inputs: an external interrupt detects either rising or falling edges (tables 17-1 and
 * 17-3). The handler therefore selects the edge that ends the present level.
 *
 * The application accesses the state shared with the interrupt handlers with interrupts disabled.
 */
#include "pl_serial_avr.h"
#include "pl_serial_backend.h"

#include <assert.h>
#include <stddef.h>

#if !defined(__AVR_ATmega128A__)
#error "device not supported"
#endif

/*
 * Maximum deviation of the baud rate in per mille.
 *
 * At normal speed it is the recommended maximum receiver error (table 25-2).
 *
 * At double speed, the last of the samples that decide the stop bit is taken 3/4 of a bit after its
 * beginning. In a continuous stream with one stop bit, the next start bit must not begin earlier.
 * The transmitter may therefore be faster by 2.6% with 8 data and parity bits, 2.3% with 9 and 2.1%
 * with 10. Table 25-3 permits more, but measurements with 8 and 9 bits agree with these values. The
 * limit includes 57600 baud at 8 MHz and 115200 baud at 16 MHz, which deviate by 2.12%.
 */
#define BAUD_ERROR_MAX_PERMILLE        15u
#define BAUD_ERROR_MAX_PERMILLE_DOUBLE 22u

/* Maximum baud rate divider, UBRR + 1 (section 25.3.1). */
#define BAUD_DIVIDER_MAX 4096u

/*
 * Minimum size of the receive ring in characters with receive flow control. RTS is released when 15
 * characters are free, which remain for a peer that then transmits the contents of its FIFO.
 */
#define FLOW_RX_RING_MIN 64u

/* The bits of both USARTs have the same positions (section 25.11). */
#define LINE_ERRORS (_BV(FE0) | _BV(DOR0) | _BV(UPE0))

/* Index of CTS in the array of modem inputs, and line bit number of the first input. */
#define CTS_INDEX   0u
#define INPUT_SHIFT 2u
_Static_assert(PL_SERIAL_LINE_CTS == 1u << (INPUT_SHIFT + CTS_INDEX), "index of CTS");
_Static_assert((PL_SERIAL_EVENT_RX | PL_SERIAL_EVENT_ERROR) <= UINT8_MAX, "events of rx_store()");
_Static_assert(PL_SERIAL_LINE_RI == 1u << (INPUT_SHIFT + PL_SERIAL_AVR_INPUTS - 1u), "last input");

/** Disables interrupts. Returns the previous state for irq_restore(). */
static uint8_t irq_disable(void)
{
    const uint8_t sreg = SREG;

    cli(); /* compiler barrier */
    return sreg;
}

static void irq_restore(uint8_t sreg)
{
    __asm__ volatile("" ::: "memory");
    SREG = sreg;
}

/** Sets or clears bits of a register. Interrupt context, or interrupts disabled. */
static void bits_write(volatile uint8_t *reg, uint8_t mask, bool on)
{
    const uint8_t value = *reg;

    *reg = on ? (uint8_t)(value | mask) : (uint8_t)(value & ~mask);
}

/* ---- Modem inputs ---- */

/** Returns the level of the pin of an external interrupt. */
static bool int_level(uint8_t n)
{
    const uint8_t pins = n < 4u ? PIND : PINE;

    return (pins & _BV(n)) != 0u;
}

/** Returns true if a connected input is asserted. */
static bool input_asserted(const pl_serial_avr_t *ctx, uint8_t index)
{
    return !int_level((uint8_t)(ctx->inputs[index] - 1u));
}

/**
 * Selects the edge that ends the present level. Interrupt context, or interrupts disabled.
 *
 * An edge before the flag is cleared is found by the second read of the level.
 */
static void int_arm(uint8_t n)
{
    volatile uint8_t *const control = n < 4u ? &EICRA : &EICRB;
    const uint8_t           shift = (uint8_t)((n % 4u) * 2u);
    bool                    level;

    do {
        level = int_level(n);
        const uint8_t sense = level ? 2u : 3u; /* falling or rising edge */

        *control = (uint8_t)((*control & ~(3u << shift)) | (sense << shift));
        EIFR = (uint8_t)_BV(n); /* changing the edge can set the flag (section 17.1.1) */
    } while (int_level(n) != level);
}

/** Enables the interrupts of the inputs that are used, or disables those of all inputs. */
static void inputs_enable(const pl_serial_avr_t *ctx, bool on)
{
    for (uint8_t i = 0; i < PL_SERIAL_AVR_INPUTS; ++i) {
        const bool used =
            (ctx->port->events & PL_SERIAL_EVENT_LINES) != 0u || (i == CTS_INDEX && ctx->flow_tx);

        if (ctx->inputs[i] != 0u && used) {
            const uint8_t n = (uint8_t)(ctx->inputs[i] - 1u);

            if (on) {
                int_arm(n);
            }
            bits_write(&EIMSK, (uint8_t)_BV(n), on);
        }
    }
}

/* ---- Reception ---- */

/** Asserts or releases RTS if it is used for flow control. */
static void rts_drive(const pl_serial_avr_t *ctx, bool on)
{
    if (ctx->flow_rx) {
        bits_write(ctx->rts.port, ctx->rts.mask, !on);
    }
}

/**
 * Pauses or resumes the peer according to the free space of the receive ring, with flow_rx set.
 * Interrupt context, or interrupts disabled.
 */
static void rts_update(const pl_serial_avr_t *ctx)
{
    const size_t space = pl_ringbuf_space(&ctx->port->rx);
    const size_t capacity = pl_ringbuf_capacity(&ctx->port->rx);

    if (space < capacity / 4u) {
        rts_drive(ctx, false);
    } else if (space >= capacity / 2u) {
        rts_drive(ctx, true);
    }
}

/** Counts the line errors of a character. */
static void count_line_errors(pl_serial_port_t *port, uint8_t status)
{
    if ((status & _BV(DOR0)) != 0u) {
        pl_serial_backend_count(port, PL_SERIAL_COUNT_OVERRUN, 1u);
    }
    if ((status & _BV(FE0)) != 0u) {
        pl_serial_backend_count(port, PL_SERIAL_COUNT_FRAMING, 1u);
    }
    if ((status & _BV(UPE0)) != 0u) {
        pl_serial_backend_count(port, PL_SERIAL_COUNT_PARITY, 1u);
    }
}

/**
 * Stores one received character. Returns the events to be reported, as 8 bits to save time in the
 * interrupt handler. Interrupt context, or interrupts disabled.
 */
static uint8_t rx_store(const pl_serial_avr_t *ctx)
{
    pl_serial_port_t *port = ctx->port;
    const uint8_t     status = *ctx->ucsra;
    const uint8_t     high = (*ctx->ucsrb & _BV(RXB80)) != 0u ? 1u : 0u;
    const uint8_t     low = *ctx->udr; /* last, advances the receive buffer */
    uint8_t           events = 0u;
    bool              stored;

    if ((status & LINE_ERRORS) != 0u) {
        count_line_errors(port, status);
        events |= PL_SERIAL_EVENT_ERROR;
    }
    if (ctx->char_size == sizeof(uint8_t)) {
        stored = pl_ringbuf_put(&port->rx, low);
    } else {
        const uint8_t character[sizeof(uint16_t)] = {low, high}; /* little-endian */

        stored = pl_ringbuf_write_all(&port->rx, character, sizeof character);
    }
    if (stored) {
        events |= PL_SERIAL_EVENT_RX;
    } else {
        pl_serial_backend_count(port, PL_SERIAL_COUNT_RX_FULL, 1u);
        events |= PL_SERIAL_EVENT_ERROR;
    }
    if (ctx->flow_rx) {
        rts_update(ctx);
    }
    return events;
}

/** Returns true if the USART holds a received character. */
static bool rx_pending(const pl_serial_avr_t *ctx)
{
    return (*ctx->ucsra & _BV(RXC0)) != 0u;
}

void pl_serial_avr_rx_irq_handler(pl_serial_avr_t *ctx)
{
    assert(ctx != NULL);

    pl_serial_backend_notify(ctx->port, rx_store(ctx));
}

/* ---- Transmission ---- */

/**
 * Enables or disables the RS-485 driver, and the receiver if it is off during transmission.
 * Interrupt context, or interrupts disabled.
 */
static void rs485_drive(const pl_serial_avr_t *ctx, bool on)
{
    if (!ctx->rs485.enabled) {
        return;
    }
    const bool switch_receiver = !ctx->rs485.receive_own && ctx->port != NULL;

    if (on && switch_receiver) {
        /* Characters that were received before the transmission are not lost. */
        while (rx_pending(ctx)) {
            pl_serial_backend_notify(ctx->port, rx_store(ctx));
        }
        bits_write(ctx->ucsrb, _BV(RXEN0), false);
    }
    bits_write(ctx->de.port, ctx->de.mask, on != ctx->rs485.active_low);
    if (!on && switch_receiver) {
        bits_write(ctx->ucsrb, _BV(RXEN0), true);
    }
}

/** Returns true if the peer has paused the transmitter. */
static bool tx_paused(const pl_serial_avr_t *ctx)
{
    return ctx->flow_tx && !input_asserted(ctx, CTS_INDEX);
}

/**
 * Enables the interrupt that continues or ends an active transmission, none while it is paused.
 * Interrupt context, or interrupts disabled.
 */
static void tx_schedule(pl_serial_avr_t *ctx)
{
    uint8_t enable = 0u;

    if (pl_ringbuf_count(&ctx->port->tx) != 0u) {
        enable = tx_paused(ctx) ? 0u : _BV(UDRIE0);
    } else if (ctx->tx_written) {
        enable = _BV(TXCIE0); /* pending if the last character has already left */
    } else {
        ctx->tx_active = false;
    }
    *ctx->ucsrb = (uint8_t)((*ctx->ucsrb & ~(_BV(UDRIE0) | _BV(TXCIE0))) | enable);
    if (!ctx->tx_active) {
        rs485_drive(ctx, false);
        pl_serial_backend_notify(ctx->port, PL_SERIAL_EVENT_TX_IDLE);
    }
}

/** Takes the next character from the ring. Returns false if the ring is empty. */
static bool tx_take(const pl_serial_avr_t *ctx, uint8_t *low, uint8_t *high)
{
    if (ctx->char_size == sizeof(uint8_t)) {
        return pl_ringbuf_get(&ctx->port->tx, low);
    }
    uint8_t character[sizeof(uint16_t)];

    if (pl_ringbuf_read(&ctx->port->tx, character, sizeof character) == 0u) {
        return false;
    }
    *low = character[0]; /* little-endian */
    *high = character[1];
    return true;
}

void pl_serial_avr_udre_irq_handler(pl_serial_avr_t *ctx)
{
    assert(ctx != NULL);

    uint8_t low = 0u;
    uint8_t high = 0u;

    if (!tx_take(ctx, &low, &high)) {
        tx_schedule(ctx);
        return;
    }
    if (ctx->char_size != sizeof(uint8_t)) {
        bits_write(ctx->ucsrb, _BV(TXB80), (high & 1u) != 0u);
    }
    *ctx->udr = low;
    /*
     * Clears the transmit complete flag. The flag can be set by the preceding character until the
     * data register has been written, so it must not be cleared earlier.
     */
    *ctx->ucsra = (uint8_t)((*ctx->ucsra & _BV(U2X0)) | _BV(TXC0));
    ctx->tx_written = true;
}

void pl_serial_avr_tx_irq_handler(pl_serial_avr_t *ctx)
{
    assert(ctx != NULL);

    /* The flag has been cleared by the execution of the interrupt (section 25.6.3). */
    ctx->tx_written = false;
    tx_schedule(ctx);
}

void pl_serial_avr_int_irq_handler(pl_serial_avr_t *ctx, uint8_t n)
{
    assert(ctx != NULL);
    assert(n < 8u);

    int_arm(n);
    if (ctx->tx_active && ctx->inputs[CTS_INDEX] == PL_SERIAL_AVR_INT(n)) {
        tx_schedule(ctx);
    }
    pl_serial_backend_notify(ctx->port, PL_SERIAL_EVENT_LINES);
}

/* ---- Configuration ---- */

/**
 * Calculates the baud rate divider for a number of samples per bit. Returns 0 if the baud rate is
 * not reached within the permitted deviation.
 */
static uint16_t divider_for(uint32_t clock, uint32_t baud, uint8_t samples, uint8_t permille)
{
    if (baud > clock / samples) {
        return 0u;
    }
    const uint32_t step = baud * samples;
    const uint32_t divider = (clock + step / 2u) / step;
    const uint32_t exact = divider * step; /* clock required for the exact baud rate */
    const uint32_t deviation = clock > exact ? clock - exact : exact - clock;

    /* deviation / exact <= permille / 1000, the second condition prevents an overflow. */
    return divider <= BAUD_DIVIDER_MAX && deviation < clock / 32u &&
                   deviation * 125u <= exact / 8u * permille
               ? (uint16_t)divider
               : 0u;
}

/** Returns true if the flow control is supported with the connected lines. */
static bool flow_supported(const pl_serial_avr_t *ctx, const pl_serial_config_t *config)
{
    return (config->flow_rx == PL_SERIAL_FLOW_NONE ||
            (config->flow_rx == PL_SERIAL_FLOW_RTS_CTS && ctx->rts.port != NULL)) &&
           (config->flow_tx == PL_SERIAL_FLOW_NONE ||
            (config->flow_tx == PL_SERIAL_FLOW_RTS_CTS && ctx->inputs[CTS_INDEX] != 0u));
}

static pl_serial_status_t avr_configure(void *ctx_, const pl_serial_config_t *config)
{
    pl_serial_avr_t *ctx = ctx_;
    const bool       parity = config->parity != PL_SERIAL_PARITY_NONE;

    if (config->parity == PL_SERIAL_PARITY_MARK || config->parity == PL_SERIAL_PARITY_SPACE ||
        config->stop_bits == PL_SERIAL_STOP_BITS_0_5 ||
        config->stop_bits == PL_SERIAL_STOP_BITS_1_5 || !flow_supported(ctx, config)) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    const bool wide = config->data_bits == 9u;
    /* Normal speed is preferred, because its receiver tolerates a larger deviation of the peer. */
    uint16_t   divider = divider_for(ctx->clock_hz, config->baud, 16u, BAUD_ERROR_MAX_PERMILLE);
    const bool double_speed = divider == 0u;

    if (double_speed) {
        divider = divider_for(ctx->clock_hz, config->baud, 8u, BAUD_ERROR_MAX_PERMILLE_DOUBLE);
    }
    if (divider == 0u) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    const uint8_t size = wide ? 3u : (uint8_t)(config->data_bits - 5u); /* UCSZ1:0 */
    const uint8_t parity_mode = !parity                                   ? 0u
                                : config->parity == PL_SERIAL_PARITY_EVEN ? _BV(UPM01)
                                                                          : _BV(UPM01) | _BV(UPM00);
    const uint8_t stop = config->stop_bits == PL_SERIAL_STOP_BITS_2 ? _BV(USBS0) : 0u;

    *ctx->ucsrb = (uint8_t)(_BV(TXEN0) | (wide ? _BV(UCSZ02) : 0u));
    *ctx->ucsra = double_speed ? _BV(U2X0) : 0u;
    *ctx->ucsrc = (uint8_t)(parity_mode | stop | (size << UCSZ00));
    *ctx->ubrrh = (uint8_t)((divider - 1u) >> 8);
    *ctx->ubrrl = (uint8_t)(divider - 1u); /* last, applies the divider (section 25.11.5) */

    ctx->char_size = wide ? sizeof(uint16_t) : sizeof(uint8_t);
    ctx->flow_tx = config->flow_tx == PL_SERIAL_FLOW_RTS_CTS;
    ctx->flow_rx = config->flow_rx == PL_SERIAL_FLOW_RTS_CTS;
    const uint8_t sreg = irq_disable();

    rts_drive(ctx, false);
    irq_restore(sreg);
    return PL_SERIAL_OK;
}

static pl_serial_status_t avr_start(void *ctx_, pl_serial_port_t *port)
{
    pl_serial_avr_t *ctx = ctx_;

    if (ctx->flow_rx && pl_ringbuf_capacity(&port->rx) / ctx->char_size < FLOW_RX_RING_MIN) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    const uint8_t sreg = irq_disable();

    ctx->port = port;
    ctx->tx_active = false;
    ctx->tx_written = false;
    inputs_enable(ctx, true);
    bits_write(ctx->ucsrb, _BV(RXEN0) | _BV(RXCIE0), true);
    rts_drive(ctx, true);
    irq_restore(sreg);
    return PL_SERIAL_OK;
}

static void avr_stop(void *ctx_)
{
    pl_serial_avr_t *ctx = ctx_;
    const uint8_t    sreg = irq_disable();

    /* Characters that have not caused an interrupt yet remain readable. */
    while (rx_pending(ctx)) {
        (void)rx_store(ctx);
    }
    rts_drive(ctx, false);
    inputs_enable(ctx, false);
    /* The transmitter remains enabled, so that the line stays idle. */
    bits_write(ctx->ucsrb, _BV(RXEN0) | _BV(RXCIE0) | _BV(UDRIE0) | _BV(TXCIE0), false);
    ctx->port = NULL;
    rs485_drive(ctx, false);
    irq_restore(sreg);
}

/* ---- Functions of a running port ---- */

static void avr_tx_start(void *ctx_)
{
    pl_serial_avr_t *ctx = ctx_;
    const uint8_t    sreg = irq_disable();

    /* The interrupt handler may have transmitted the characters since they were written. */
    if (pl_ringbuf_count(&ctx->port->tx) != 0u) {
        if (!ctx->tx_active) {
            ctx->tx_active = true;
            rs485_drive(ctx, true);
        }
        tx_schedule(ctx);
    }
    irq_restore(sreg);
}

static bool avr_tx_idle(void *ctx_)
{
    const pl_serial_avr_t *ctx = ctx_;
    const uint8_t          sreg = irq_disable();
    const bool             idle = !ctx->tx_active;

    irq_restore(sreg);
    return idle;
}

static void avr_tx_discard(void *ctx_)
{
    pl_serial_avr_t *ctx = ctx_;
    const uint8_t    sreg = irq_disable();

    pl_serial_backend_tx_clear(ctx->port);
    if (ctx->tx_active) {
        tx_schedule(ctx);
    }
    irq_restore(sreg);
}

static void avr_rx_consumed(void *ctx_)
{
    const pl_serial_avr_t *ctx = ctx_;

    if (ctx->flow_rx) {
        const uint8_t sreg = irq_disable();

        rts_update(ctx);
        irq_restore(sreg);
    }
}

/* ---- Lines ---- */

static uint32_t avr_lines_available(void *ctx_)
{
    const pl_serial_avr_t *ctx = ctx_;
    uint32_t               lines = 0u;

    if (ctx->dtr.port != NULL) {
        lines |= PL_SERIAL_LINE_DTR;
    }
    if (ctx->rts.port != NULL) {
        lines |= PL_SERIAL_LINE_RTS;
    }
    for (uint8_t i = 0; i < PL_SERIAL_AVR_INPUTS; ++i) {
        if (ctx->inputs[i] != 0u) {
            lines |= 1ul << (INPUT_SHIFT + i);
        }
    }
    return lines;
}

static uint32_t avr_caps(void *ctx_)
{
    const pl_serial_avr_t *ctx = ctx_;

    return PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_ERRORS_EXACT |
           (avr_lines_available(ctx_) != 0u ? PL_SERIAL_CAP_LINES : 0u) |
           (ctx->de.port != NULL ? PL_SERIAL_CAP_RS485 : 0u);
}

/** Returns true if a connected output is asserted. */
static bool output_asserted(const pl_serial_avr_pin_t *pin)
{
    return pin->port != NULL && (*pin->port & pin->mask) == 0u;
}

static pl_serial_status_t avr_lines_get(void *ctx_, uint32_t *lines)
{
    const pl_serial_avr_t *ctx = ctx_;

    *lines = (output_asserted(&ctx->dtr) ? PL_SERIAL_LINE_DTR : 0u) |
             (output_asserted(&ctx->rts) ? PL_SERIAL_LINE_RTS : 0u);
    for (uint8_t i = 0; i < PL_SERIAL_AVR_INPUTS; ++i) {
        if (ctx->inputs[i] != 0u && input_asserted(ctx, i)) {
            *lines |= 1ul << (INPUT_SHIFT + i);
        }
    }
    return PL_SERIAL_OK;
}

static pl_serial_status_t avr_lines_set(void *ctx_, uint32_t mask, uint32_t values)
{
    const pl_serial_avr_t *ctx = ctx_;
    const uint8_t          sreg = irq_disable();

    if ((mask & PL_SERIAL_LINE_DTR) != 0u) {
        bits_write(ctx->dtr.port, ctx->dtr.mask, (values & PL_SERIAL_LINE_DTR) == 0u);
    }
    if ((mask & PL_SERIAL_LINE_RTS) != 0u) {
        bits_write(ctx->rts.port, ctx->rts.mask, (values & PL_SERIAL_LINE_RTS) == 0u);
    }
    irq_restore(sreg);
    return PL_SERIAL_OK;
}

static pl_serial_status_t avr_rs485_set(void *ctx_, const pl_serial_rs485_t *rs485)
{
    pl_serial_avr_t *ctx = ctx_;

    ctx->rs485.enabled = false;
    if (rs485->enabled && (rs485->delay_before_us != 0u || rs485->delay_after_us != 0u)) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    ctx->rs485 = *rs485;
    const uint8_t sreg = irq_disable();

    rs485_drive(ctx, false);
    irq_restore(sreg);
    return PL_SERIAL_OK;
}

const pl_serial_backend_t pl_serial_avr = {
    .caps = avr_caps,
    .configure = avr_configure,
    .start = avr_start,
    .stop = avr_stop,
    .tx_start = avr_tx_start,
    .tx_idle = avr_tx_idle,
    .rx_consumed = avr_rx_consumed,
    .tx_discard = avr_tx_discard,
    .lines_available = avr_lines_available,
    .lines_get = avr_lines_get,
    .lines_set = avr_lines_set,
    .rs485_set = avr_rs485_set,
};

void pl_serial_avr_init(pl_serial_avr_t *ctx, const pl_serial_avr_hw_t *hw)
{
    assert(ctx != NULL);
    assert(hw != NULL);
    assert(hw->usart <= 1u);
    assert(hw->clock_hz != 0u);
    assert(hw->cts <= 8u && hw->dsr <= 8u && hw->dcd <= 8u && hw->ri <= 8u);

    *ctx = (pl_serial_avr_t){
        .clock_hz = hw->clock_hz,
        .dtr = hw->dtr,
        .rts = hw->rts,
        .de = hw->de,
        .inputs = {hw->cts, hw->dsr, hw->dcd, hw->ri},
    };
    if (hw->usart == 0u) {
        ctx->ucsra = &UCSR0A;
        ctx->ucsrb = &UCSR0B;
        ctx->ucsrc = &UCSR0C;
        ctx->ubrrh = &UBRR0H;
        ctx->ubrrl = &UBRR0L;
        ctx->udr = &UDR0;
    } else {
        ctx->ucsra = &UCSR1A;
        ctx->ucsrb = &UCSR1B;
        ctx->ucsrc = &UCSR1C;
        ctx->ubrrh = &UBRR1H;
        ctx->ubrrl = &UBRR1L;
        ctx->udr = &UDR1;
    }
}
