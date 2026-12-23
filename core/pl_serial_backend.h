/**
 * @file  pl_serial_backend.h
 * @brief Backend interface of pl_serial.
 *
 * A backend is a constant function table and a context per port. All functions of the table are
 * called from the application context. The callback may call rx_poll() and rx_consumed() as well,
 * during pl_serial_backend_notify() and pl_serial_backend_fault(). No characters may be added to
 * port->rx during these two functions, so that a callback that reads until none are left ends.
 * Between start() and the return of stop(), the backend context produces into port->rx and consumes
 * from port->tx through the pl_ringbuf functions. With 9 data bits, characters are uint16_t and must
 * be committed and consumed as a whole.
 */
#ifndef PL_SERIAL_BACKEND_H
#define PL_SERIAL_BACKEND_H

#include "pl_serial.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Backend function table. Port states and argument ranges are checked by the core. */
struct pl_serial_backend {
    /** Returns the PL_SERIAL_CAP_ bits of the context. The value must be constant. */
    uint32_t (*caps)(void *ctx);

    /** Applies a configuration. Returns PL_SERIAL_ERR_UNSUPPORTED if it cannot be met exactly. */
    pl_serial_status_t (*configure)(void *ctx, const pl_serial_config_t *config);

    /** Starts data transfer. Both rings are empty. On failure no transfer is active. */
    pl_serial_status_t (*start)(void *ctx, pl_serial_port_t *port);

    /** Stops data transfer and ends a break. The port is not accessed after return. */
    void (*stop)(void *ctx);

    /**
     * Starts transmission of port->tx if the transmitter is idle. The check and the start must be
     * atomic with respect to the backend context. port->tx is empty if the backend context has
     * transmitted the characters since they were written.
     */
    void (*tx_start)(void *ctx);

    /** Returns true if all characters consumed from port->tx have left the line. */
    bool (*tx_idle)(void *ctx);

    /**
     * Commits received characters that the backend context has not committed yet. Commits none
     * during pl_serial_backend_notify() and pl_serial_backend_fault(). Must be safe against the
     * backend context. NULL if not applicable.
     */
    void (*rx_poll)(void *ctx);

    /**
     * Called after the application has removed characters from port->rx, for example to resume a
     * peer paused by flow control. Must be safe against the backend context. NULL if not applicable.
     */
    void (*rx_consumed)(void *ctx);

    /**
     * Clears port->tx with pl_serial_backend_tx_clear() and aborts the active transfer if possible.
     * Must be safe against the backend context. PL_SERIAL_EVENT_TX_IDLE is reported once the
     * transmitter is idle.
     */
    void (*tx_discard)(void *ctx);

    /**
     * Discards received characters held by the platform that rx_poll() does not commit, such as the
     * input queue of a driver. NULL if not applicable.
     */
    void (*rx_discard)(void *ctx);

    /** Returns the available PL_SERIAL_LINE_ bits. The value must be constant. */
    uint32_t (*lines_available)(void *ctx);

    /** Reads the line levels. Also called on a stopped port. */
    pl_serial_status_t (*lines_get)(void *ctx, uint32_t *lines);

    /** Sets the outputs in mask. Also called on a stopped port. */
    pl_serial_status_t (*lines_set)(void *ctx, uint32_t mask, uint32_t values);

    /** Applies an RS-485 configuration. On failure RS-485 mode is disabled. */
    pl_serial_status_t (*rs485_set)(void *ctx, const pl_serial_rs485_t *rs485);

    /** PL_SERIAL_LINE_ bit of the RS-485 driver enable, 0 if it is not a modem line. */
    uint32_t rs485_line;

    /** Starts or ends a break. Started only while the transmitter is idle. */
    pl_serial_status_t (*break_set)(void *ctx, bool on);
};

/*
 * Functions called by the backend between start() and the return of stop().
 */

/**
 * @brief Adds to an error counter. Backend context only.
 *
 * Must be called before the affected characters are committed to port->rx.
 *
 * @param port  Port instance.
 * @param kind  Counter.
 * @param n     Number of errors.
 */
void pl_serial_backend_count(pl_serial_port_t *port, pl_serial_count_t kind, uint16_t n);

/**
 * @brief Clears port->tx.
 *
 * The caller must exclude concurrent consumers, by a lock or by masking interrupts.
 *
 * @param port  Port instance.
 */
void pl_serial_backend_tx_clear(pl_serial_port_t *port);

/**
 * @brief Reports events to the application. Backend context only.
 *
 * Events that are not in port->events are ignored. A backend does not have to detect them.
 *
 * The reported state must be visible before the call: characters committed, errors counted, and
 * port->tx empty for PL_SERIAL_EVENT_TX_IDLE. Faults are reported by pl_serial_backend_fault().
 *
 * @param port    Port instance.
 * @param events  Combination of PL_SERIAL_EVENT_ bits.
 */
void pl_serial_backend_notify(pl_serial_port_t *port, uint32_t events);

/**
 * @brief Sets the fault state and reports PL_SERIAL_EVENT_FAULT once. Backend context only.
 *
 * The platform error code must be stored in the backend context before the call.
 *
 * @param port  Port instance.
 */
void pl_serial_backend_fault(pl_serial_port_t *port);

#ifdef __cplusplus
}
#endif

#endif /* PL_SERIAL_BACKEND_H */
