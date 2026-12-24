/**
 * @file  pl_serial_avr.h
 * @brief ATmega128A backend of pl_serial, interrupt-driven in both directions.
 *
 * Usage: pass the resources to pl_serial_avr_init(), then pass &pl_serial_avr and the context to
 * pl_serial_init(). The application defines the interrupt vectors with one macro per USART and one
 * per modem input that generates interrupts:
 *
 * @code
 * static pl_serial_avr_t ctx;
 *
 * PL_SERIAL_AVR_USART_ISR(1, &ctx)
 * PL_SERIAL_AVR_INT_ISR(4, &ctx)
 * @endcode
 *
 * Supported configurations:
 *
 *   baud rate      deviation at most 2.2%
 *   data bits      5 to 9
 *   parity         none, even, odd
 *   stop bits      1, 2
 *   flow control   RTS/CTS for the transmitter if an input is assigned to cts;
 *                  RTS/CTS for the receiver if a pin is assigned to rts
 *
 * With a clock of 8 MHz this includes 9600, 19200, 38400, 57600 and 76800 baud, but not 115200.
 *
 * At 57600 baud and 8 MHz, and at 115200 baud and 16 MHz, this device is 2.1% too fast. A peer that
 * is slower than its nominal baud rate may then receive corrupted characters, which are not counted
 * here. Peers with 8 samples per bit tolerate 0.4% with 8N1 and 0.2% with 8E1, those with 16
 * samples 1.7% and 1.3%. Two stop bits increase the tolerance.
 *
 * Capabilities:
 *
 *   PL_SERIAL_CAP_ERRORS, PL_SERIAL_CAP_ERRORS_EXACT
 *                           every parity and framing error is counted; an overrun count may
 *                           represent more than one lost character; a break is counted as
 *                           PL_SERIAL_COUNT_FRAMING and read as 0
 *   PL_SERIAL_CAP_LINES     at least one modem line is connected
 *   PL_SERIAL_CAP_RS485     a driver enable pin is connected; delays are not supported
 *
 * PL_SERIAL_EVENT_RX_IDLE is not supported, because the USART does not detect an idle line.
 * PL_SERIAL_EVENT_RX is reported for every character and can restart a timer of the application.
 *
 * Interrupt latency: the USART holds two received characters while a third one arrives. Characters
 * are lost and PL_SERIAL_COUNT_OVERRUN is incremented if interrupts are disabled for longer than
 * two character times, 520 us at 38400 baud. This includes the time of the notification callback
 * and of all other interrupt handlers. The interrupt vectors must not be interruptible
 * (ISR_NOBLOCK).
 *
 * CPU load: at 8 MHz, transfers in both directions occupy 37% of the CPU time at 38400 baud and 74%
 * at 76800 baud, without the time of the notification callback.
 *
 * Receive flow control: RTS is released when less than a quarter of the receive ring is free and
 * asserted when half of it is free. The ring must hold at least 64 characters, otherwise
 * pl_serial_start() returns PL_SERIAL_ERR_UNSUPPORTED. An application that waits for k characters
 * before it reads requires a ring of more than 4/3 k characters. RTS is released while the port is
 * stopped.
 *
 * Transmit flow control: up to two characters are transmitted after CTS has been released.
 *
 * pl_serial_stop() does not interrupt the transmission of the characters held by the USART, at most
 * two. pl_serial_configure() corrupts them if they are still being transmitted. To avoid this, wait
 * for pl_serial_tx_idle() before pl_serial_stop(). From the first call of pl_serial_configure() on,
 * the USART controls the level of the TXD pin.
 *
 * Programs that use this backend must be linked with an implementation of __atomic_load_2() and
 * __atomic_store_2(), which avr-libc does not provide.
 */
#ifndef PL_SERIAL_AVR_H
#define PL_SERIAL_AVR_H

#include "pl_serial.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <stdbool.h>
#include <stdint.h>

/** @brief Number of modem inputs: CTS, DSR, DCD, RI. */
#define PL_SERIAL_AVR_INPUTS 4

/**
 * @brief Modem input on an external interrupt pin.
 *
 * @param n  Number of the interrupt. INT0 to INT3 are PD0 to PD3, INT4 to INT7 are PE4 to PE7.
 */
#define PL_SERIAL_AVR_INT(n) ((uint8_t)((n) + 1))

/** @brief Output pin. */
typedef struct {
    volatile uint8_t *port; /**< PORTx register, NULL if not connected. */
    uint8_t           mask; /**< Bit of the pin. */
} pl_serial_avr_pin_t;

/**
 * @brief Hardware resources of a port.
 *
 * Modem lines are optional and active low. The application configures the direction of the pins and
 * the pull-up resistors of the inputs. The backend configures the external interrupts of the inputs
 * and enables them while the port is running, if CTS is used for flow control or
 * PL_SERIAL_EVENT_LINES is requested. A vector must be defined for every interrupt it enables.
 */
typedef struct {
    uint8_t             usart;    /**< 0 or 1. */
    uint32_t            clock_hz; /**< CPU clock. */
    pl_serial_avr_pin_t dtr;
    pl_serial_avr_pin_t rts;
    uint8_t             cts; /**< PL_SERIAL_AVR_INT(), 0 if not connected. */
    uint8_t             dsr;
    uint8_t             dcd;
    uint8_t             ri;
    pl_serial_avr_pin_t de; /**< RS-485 driver enable. */
} pl_serial_avr_hw_t;

/**
 * @brief Backend context. All fields are private.
 *
 * While the port is running, tx_active and tx_written are accessed by the interrupt handlers, and
 * by the application only with interrupts disabled.
 */
typedef struct {
    volatile uint8_t   *ucsra;
    volatile uint8_t   *ucsrb;
    volatile uint8_t   *ucsrc;
    volatile uint8_t   *ubrrh;
    volatile uint8_t   *ubrrl;
    volatile uint8_t   *udr;
    uint32_t            clock_hz;
    pl_serial_avr_pin_t dtr;
    pl_serial_avr_pin_t rts;
    pl_serial_avr_pin_t de;
    uint8_t             inputs[PL_SERIAL_AVR_INPUTS]; /**< CTS, DSR, DCD, RI. */
    pl_serial_rs485_t   rs485;
    bool                flow_tx;    /**< The transmitter is paused by CTS. */
    bool                flow_rx;    /**< The peer is paused by RTS. */
    uint8_t             char_size;  /**< Bytes per character. */
    pl_serial_port_t   *port;       /**< NULL if stopped. */
    bool                tx_active;  /**< Transmitter in use, up to the last stop bit. */
    bool                tx_written; /**< Characters were passed to the USART since the last end of
                                         transmission. */
} pl_serial_avr_t;

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Backend interface. The context type is pl_serial_avr_t. */
extern const pl_serial_backend_t pl_serial_avr;

/**
 * @brief Initializes a backend context. The hardware is not accessed.
 *
 * @param[out] ctx  Backend context.
 * @param      hw   Hardware resources. The structure is copied.
 */
void pl_serial_avr_init(pl_serial_avr_t *ctx, const pl_serial_avr_hw_t *hw);

/**
 * @name Interrupt handlers
 *
 * Called by the vectors that PL_SERIAL_AVR_USART_ISR() and PL_SERIAL_AVR_INT_ISR() define.
 */
/** @{ */

/** @brief Receive complete. */
void pl_serial_avr_rx_irq_handler(pl_serial_avr_t *ctx);

/** @brief Data register empty. */
void pl_serial_avr_udre_irq_handler(pl_serial_avr_t *ctx);

/** @brief Transmit complete. */
void pl_serial_avr_tx_irq_handler(pl_serial_avr_t *ctx);

/**
 * @brief Edge on a modem input.
 *
 * @param ctx  Context of the port the input belongs to.
 * @param n    Number of the external interrupt, 0 to 7.
 */
void pl_serial_avr_int_irq_handler(pl_serial_avr_t *ctx, uint8_t n);

/** @} */

#ifdef __cplusplus
}
#endif

/**
 * @brief Defines the three interrupt vectors of a USART.
 *
 * @param n    USART, 0 or 1.
 * @param ctx  Pointer to the context, with static storage duration.
 */
#define PL_SERIAL_AVR_USART_ISR(n, ctx)                                                            \
    ISR(USART##n##_RX_vect)                                                                        \
    {                                                                                              \
        pl_serial_avr_rx_irq_handler(ctx);                                                         \
    }                                                                                              \
    ISR(USART##n##_UDRE_vect)                                                                      \
    {                                                                                              \
        pl_serial_avr_udre_irq_handler(ctx);                                                       \
    }                                                                                              \
    ISR(USART##n##_TX_vect)                                                                        \
    {                                                                                              \
        pl_serial_avr_tx_irq_handler(ctx);                                                         \
    }

/**
 * @brief Defines the interrupt vector of a modem input.
 *
 * @param n    External interrupt, 0 to 7.
 * @param ctx  Pointer to the context, with static storage duration.
 */
#define PL_SERIAL_AVR_INT_ISR(n, ctx)                                                              \
    ISR(INT##n##_vect)                                                                             \
    {                                                                                              \
        pl_serial_avr_int_irq_handler(ctx, n);                                                     \
    }

#endif /* PL_SERIAL_AVR_H */
