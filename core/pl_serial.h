/**
 * @file  pl_serial.h
 * @brief Portable serial port interface.
 *
 * A port combines a receive ring, a transmit ring and a backend. The backend transfers data between
 * the rings and the hardware from its own context: an interrupt handler, a DMA callback or an I/O
 * thread. All functions are non-blocking.
 *
 * Port states:
 *
 *   pl_serial_init()        stopped, not configured
 *   pl_serial_configure()   stopped, configured
 *   pl_serial_start()       running
 *   pl_serial_stop()        stopped, configured
 *
 * All functions of a port are called from one context, the main loop or a single thread. The
 * exception is reading in the callback, see pl_serial_callback_t. Pointer arguments and the required
 * port state are checked by assertions.
 */
#ifndef PL_SERIAL_H
#define PL_SERIAL_H

#include "pl_atomic.h"
#include "pl_ringbuf.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Status codes. Errors are negative. */
typedef enum {
    PL_SERIAL_OK = 0,
    PL_SERIAL_ERR_UNSUPPORTED = -1, /**< Not supported by this port. */
    PL_SERIAL_ERR_INVALID = -2,     /**< Argument out of range. */
    PL_SERIAL_ERR_IO = -3,          /**< Platform error; the backend context holds the code. */
    PL_SERIAL_ERR_BUSY = -4,        /**< Resource in use by the port. */
} pl_serial_status_t;

/** @brief Parity bit. */
typedef enum {
    PL_SERIAL_PARITY_NONE,
    PL_SERIAL_PARITY_EVEN,
    PL_SERIAL_PARITY_ODD,
    PL_SERIAL_PARITY_MARK,  /**< Parity bit always 1. */
    PL_SERIAL_PARITY_SPACE, /**< Parity bit always 0. */
} pl_serial_parity_t;

/** @brief Number of stop bits. */
typedef enum {
    PL_SERIAL_STOP_BITS_1,
    PL_SERIAL_STOP_BITS_0_5,
    PL_SERIAL_STOP_BITS_1_5,
    PL_SERIAL_STOP_BITS_2,
} pl_serial_stop_bits_t;

/** @brief Flow control method of one direction. */
typedef enum {
    PL_SERIAL_FLOW_NONE,
    PL_SERIAL_FLOW_RTS_CTS,
    PL_SERIAL_FLOW_DTR_DSR,
    PL_SERIAL_FLOW_XON_XOFF, /**< XON (0x11) and XOFF (0x13), removed from the data. */
} pl_serial_flow_t;

/**
 * @brief Port configuration.
 *
 * Characters are stored as uint8_t with 5 to 8 data bits and as uint16_t with 9 data bits.
 */
typedef struct {
    uint32_t              baud;      /**< Bits per second, greater than 0. */
    uint8_t               data_bits; /**< 5 to 9. */
    pl_serial_parity_t    parity;
    pl_serial_stop_bits_t stop_bits;
    pl_serial_flow_t      flow_tx; /**< Transmitter, paused by CTS, DSR or a received XOFF. */
    pl_serial_flow_t      flow_rx; /**< Receiver, pauses the peer by RTS, DTR or a sent XOFF. */
} pl_serial_config_t;

/** @name Capabilities, returned by pl_serial_caps(). */
/** @{ */
#define PL_SERIAL_CAP_ERRORS       (1u << 0) /**< Line errors are counted. */
#define PL_SERIAL_CAP_ERRORS_EXACT (1u << 1) /**< Every line error is counted individually. */
#define PL_SERIAL_CAP_RX_IDLE      (1u << 2) /**< PL_SERIAL_EVENT_RX_IDLE is reported. */
#define PL_SERIAL_CAP_LINES        (1u << 3) /**< Modem lines, see pl_serial_lines_available(). */
#define PL_SERIAL_CAP_RS485        (1u << 4) /**< RS-485 mode. */
#define PL_SERIAL_CAP_BREAK        (1u << 5) /**< Break transmission. */
/** @} */

/**
 * @name Modem lines
 *
 * A set bit denotes an asserted line. An output is controlled either by the port configuration or
 * by the application:
 *
 *   RTS   by the port if flow_rx is PL_SERIAL_FLOW_RTS_CTS
 *   DTR   by the port if flow_rx is PL_SERIAL_FLOW_DTR_DSR
 *   the driver enable of RS-485, if the backend uses a modem line for it
 *
 * All other outputs are controlled by the application. They are asserted by default and keep the
 * level set by pl_serial_lines_set() across configuration changes.
 */
/** @{ */
#define PL_SERIAL_LINE_DTR     (1u << 0) /**< Data terminal ready, output. */
#define PL_SERIAL_LINE_RTS     (1u << 1) /**< Request to send, output. */
#define PL_SERIAL_LINE_CTS     (1u << 2) /**< Clear to send, input. */
#define PL_SERIAL_LINE_DSR     (1u << 3) /**< Data set ready, input. */
#define PL_SERIAL_LINE_DCD     (1u << 4) /**< Data carrier detect, input. */
#define PL_SERIAL_LINE_RI      (1u << 5) /**< Ring indicator, input. */
#define PL_SERIAL_LINE_OUTPUTS (PL_SERIAL_LINE_DTR | PL_SERIAL_LINE_RTS)
/** @} */

/** @brief Error counters. */
typedef enum {
    PL_SERIAL_COUNT_OVERRUN, /**< Characters lost in the hardware or its driver. */
    PL_SERIAL_COUNT_RX_FULL, /**< Characters lost because the receive ring was full. */
    PL_SERIAL_COUNT_FRAMING, /**< Missing stop bit. */
    PL_SERIAL_COUNT_PARITY,  /**< Parity mismatch. */
    PL_SERIAL_COUNT_NOISE,   /**< Noise detected within a frame. */
    PL_SERIAL_COUNT_BREAK,   /**< Break received. */
    PL_SERIAL_COUNTS         /**< Number of counters. */
} pl_serial_count_t;

/**
 * @brief Snapshot of the error counters.
 *
 * Counters are cleared by pl_serial_start() and wrap at 65536. The number of errors between two
 * snapshots is the difference modulo 2^16.
 */
typedef struct {
    uint16_t count[PL_SERIAL_COUNTS]; /**< Indexed by pl_serial_count_t. */
} pl_serial_stats_t;

/** @brief RS-485 configuration. The driver enable is asserted for the time of a transmission. */
typedef struct {
    bool     enabled;         /**< If false, all other fields are ignored. */
    bool     active_low;      /**< Driver enable is active low. */
    bool     receive_own;     /**< Keep the receiver on during transmission. */
    uint32_t delay_before_us; /**< Driver enable to first start bit, in microseconds. */
    uint32_t delay_after_us;  /**< Last stop bit to driver disable, in microseconds. */
} pl_serial_rs485_t;

/** @name Events, passed to the notification callback. */
/** @{ */
#define PL_SERIAL_EVENT_RX      (1u << 0) /**< Characters received. */
#define PL_SERIAL_EVENT_RX_IDLE (1u << 1) /**< Line idle for one character time after reception. */
#define PL_SERIAL_EVENT_TX_IDLE (1u << 2) /**< Transmission complete or discarded. */
#define PL_SERIAL_EVENT_ERROR   (1u << 3) /**< Error counter incremented. */
#define PL_SERIAL_EVENT_FAULT   (1u << 4) /**< Port fault, see pl_serial_fault(). */
#define PL_SERIAL_EVENT_LINES   (1u << 5) /**< Modem input changed. */
/** @} */

/**
 * @brief Notification callback.
 *
 * Called from the backend context, which may be an interrupt handler. The callback must return
 * promptly. It may call the following functions of the port and no others:
 *
 *   pl_serial_rx_count()   only if no other context calls these functions or pl_serial_rx_discard()
 *   pl_serial_read()       while the port is running
 *   pl_serial_stats()
 *   pl_serial_fault()
 *
 * Reading in the callback allows received characters to be assigned a time of arrival: the time is
 * taken after the read, as the read may include characters that arrived during the callback. For
 * the same reason, a later PL_SERIAL_EVENT_RX may find no characters. Characters received during
 * pl_serial_stop() are not reported and can be read after it has returned.
 *
 * The callback reads the number of characters returned by a single call of pl_serial_rx_count(). A
 * loop that reads until no characters are left may not end while the peer transmits, because
 * characters that arrive in the meantime are added. They are reported by a further event.
 * Characters that the callback leaves for another reason are not reported before further ones
 * arrive, which a peer paused by receive flow control does not transmit.
 *
 * @param ctx     Context pointer passed to pl_serial_callback_set().
 * @param events  Combination of PL_SERIAL_EVENT_ bits.
 */
typedef void (*pl_serial_callback_t)(void *ctx, uint32_t events);

/** @brief Backend interface, defined in pl_serial_backend.h. */
typedef struct pl_serial_backend pl_serial_backend_t;

/**
 * @brief Ring storage, provided by the caller for the lifetime of the port.
 *
 * Sizes are in bytes and must be powers of two. With 9 data bits the storage must be aligned to
 * uint16_t and hold at least one character.
 */
typedef struct {
    uint8_t *rx;
    size_t   rx_size;
    uint8_t *tx;
    size_t   tx_size;
} pl_serial_buffers_t;

/** @brief Port instance. All fields are private. */
typedef struct {
    pl_ringbuf_t               rx; /**< Producer: backend. Consumer: application. */
    pl_ringbuf_t               tx; /**< Producer: application. Consumer: backend. */
    pl_serial_buffers_t        buffers;
    const pl_serial_backend_t *backend;
    void                      *backend_ctx;
    uint8_t                    char_size;  /**< Bytes per character, 0 if not configured. */
    uint32_t                   lines_out;  /**< Output levels requested by the application. */
    uint32_t                   flow_line;  /**< Output controlled by flow control. */
    uint32_t                   rs485_line; /**< Output controlled by RS-485. */
    bool                       running;
    bool                       break_active;
    uint32_t                   events; /**< Events to report, 0 without a callback. */
    pl_serial_callback_t       callback;
    void                      *callback_ctx;
    PL_ATOMIC(uint16_t) counts[PL_SERIAL_COUNTS]; /**< Written by the backend while running. */
    PL_ATOMIC(bool) faulted;                      /**< Set by the backend, cleared at start. */
} pl_serial_port_t;

/**
 * @brief Initializes a port. The port is stopped and not configured.
 *
 * @param port         Port instance.
 * @param backend      Backend interface.
 * @param backend_ctx  Backend context, passed to every backend function.
 * @param buffers      Ring storage. The structure is copied.
 */
void pl_serial_init(pl_serial_port_t *port, const pl_serial_backend_t *backend, void *backend_ctx,
                    const pl_serial_buffers_t *buffers);

/**
 * @brief Configures a stopped port.
 *
 * Unsupported values are rejected, never approximated. Both rings are cleared. If the call fails,
 * the port is left unconfigured.
 *
 * @param port    Stopped port.
 * @param config  Configuration.
 * @retval PL_SERIAL_OK               Configuration applied.
 * @retval PL_SERIAL_ERR_INVALID      Value out of range.
 * @retval PL_SERIAL_ERR_UNSUPPORTED  Value not supported by this port.
 * @retval PL_SERIAL_ERR_BUSY         flow_rx requires the line used as RS-485 driver enable.
 * @retval PL_SERIAL_ERR_IO           Platform error.
 */
pl_serial_status_t pl_serial_configure(pl_serial_port_t *port, const pl_serial_config_t *config);

/**
 * @brief Configures RS-485 mode on a stopped port.
 *
 * Delays that cannot be represented exactly are rejected. If the call fails, RS-485 mode is
 * disabled.
 *
 * @note If the driver enable is a modem line, call this function before pl_serial_configure().
 *       pl_serial_configure() asserts all outputs controlled by the application, which would enable
 *       the driver.
 *
 * @param port   Stopped port.
 * @param rs485  RS-485 configuration.
 * @retval PL_SERIAL_OK               Configuration applied.
 * @retval PL_SERIAL_ERR_UNSUPPORTED  No RS-485 support, or value not supported.
 * @retval PL_SERIAL_ERR_BUSY         The driver enable line is used by flow control.
 * @retval PL_SERIAL_ERR_IO           Platform error.
 */
pl_serial_status_t pl_serial_rs485_set(pl_serial_port_t *port, const pl_serial_rs485_t *rs485);

/**
 * @brief Returns the capabilities of a port.
 *
 * @param port  Port instance.
 * @return Combination of PL_SERIAL_CAP_ bits, constant for the lifetime of the port.
 */
uint32_t pl_serial_caps(const pl_serial_port_t *port);

/**
 * @brief Sets the notification callback of a stopped port.
 *
 * Only the events in @p events are reported. A backend may have to poll for an event, so events
 * that are not used should not be requested. Events that the port does not support do not occur,
 * see pl_serial_caps().
 *
 * @param port      Stopped port.
 * @param events    Combination of PL_SERIAL_EVENT_ bits, not 0. Ignored if @p callback is NULL.
 * @param callback  Callback, or NULL to disable notifications.
 * @param ctx       Context pointer passed to the callback.
 */
void pl_serial_callback_set(pl_serial_port_t *port, uint32_t events, pl_serial_callback_t callback,
                            void *ctx);

/**
 * @brief Starts a configured port.
 *
 * Clears both rings, the error counters and the fault state. On failure the port remains stopped.
 *
 * @param port  Stopped, configured port.
 * @retval PL_SERIAL_OK               Port running.
 * @retval PL_SERIAL_ERR_UNSUPPORTED  The receive ring is too small for flow_rx.
 * @retval PL_SERIAL_ERR_IO           Platform error.
 */
pl_serial_status_t pl_serial_start(pl_serial_port_t *port);

/**
 * @brief Stops a running port and ends an active break.
 *
 * The backend does not access the port after this function returns. Received characters remain
 * available to pl_serial_read(). Queued characters are discarded; to transmit them, wait for
 * pl_serial_tx_idle() before the call.
 *
 * The function waits for the end of a callback that is being executed. It must therefore not be
 * called with a lock held that the callback uses.
 *
 * @param port  Running port.
 */
void pl_serial_stop(pl_serial_port_t *port);

/**
 * @brief Returns whether a port is running.
 *
 * @param port  Port instance.
 */
bool pl_serial_running(const pl_serial_port_t *port);

/**
 * @brief Queues characters for transmission.
 *
 * @param port   Running port.
 * @param src    Characters to send. May be NULL if @p count is 0.
 * @param count  Number of characters.
 * @return Number of characters queued. Less than @p count if the queue is full, 0 during a break or
 *         after a fault. The caller must repeat the call for the remaining characters.
 */
size_t pl_serial_write(pl_serial_port_t *port, const void *src, size_t count);

/**
 * @brief Queues a block of characters for transmission, completely or not at all.
 *
 * @param port   Running port.
 * @param src    Characters to send. May be NULL if @p count is 0.
 * @param count  Number of characters.
 * @retval true   All characters queued.
 * @retval false  Insufficient space, break active or fault. No characters queued.
 */
bool pl_serial_write_all(pl_serial_port_t *port, const void *src, size_t count);

/**
 * @brief Reads received characters.
 *
 * May be called on a stopped port to read characters received before the stop.
 *
 * @param port   Port instance.
 * @param dst    Destination. May be NULL if @p count is 0.
 * @param count  Maximum number of characters.
 * @return Number of characters read, 0 if none are available.
 */
size_t pl_serial_read(pl_serial_port_t *port, void *dst, size_t count);

/**
 * @brief Returns the number of characters available to pl_serial_read().
 *
 * Includes characters held by the hardware that have not been reported by an event yet.
 *
 * @param port  Port instance.
 */
size_t pl_serial_rx_count(pl_serial_port_t *port);

/**
 * @brief Returns the free space of the transmit queue in characters, 0 during a break or after a
 *        fault.
 *
 * @param port  Port instance.
 */
size_t pl_serial_tx_space(const pl_serial_port_t *port);

/**
 * @brief Discards received characters, including those held by the hardware or its driver.
 *
 * Characters received during the call may be retained.
 *
 * @param port  Port instance.
 */
void pl_serial_rx_discard(pl_serial_port_t *port);

/**
 * @brief Discards the transmit queue.
 *
 * Characters already passed to the hardware or its driver may still be transmitted. The queue is
 * empty on return and accepts new characters immediately.
 *
 * @param port  Running port.
 */
void pl_serial_tx_discard(pl_serial_port_t *port);

/**
 * @brief Returns whether transmission is complete, including the last stop bit.
 *
 * The result is limited to what the platform reports. After a fault the function may return false
 * permanently, so waiting loops must also check pl_serial_fault().
 *
 * @param port  Running port.
 */
bool pl_serial_tx_idle(const pl_serial_port_t *port);

/**
 * @brief Starts or ends a break condition.
 *
 * The caller controls the duration. No characters can be queued during a break.
 *
 * @param port  Running port.
 * @param on    true to start, false to end the break.
 * @retval PL_SERIAL_OK               Done.
 * @retval PL_SERIAL_ERR_BUSY         Transmission in progress, see pl_serial_tx_idle().
 * @retval PL_SERIAL_ERR_UNSUPPORTED  No break support.
 * @retval PL_SERIAL_ERR_IO           Platform error.
 */
pl_serial_status_t pl_serial_break_set(pl_serial_port_t *port, bool on);

/**
 * @brief Reads the error counters.
 *
 * An error is counted before the affected character becomes readable. A snapshot taken after
 * reading a character therefore includes its errors.
 *
 * @param      port   Port instance.
 * @param[out] stats  Snapshot.
 */
void pl_serial_stats(const pl_serial_port_t *port, pl_serial_stats_t *stats);

/**
 * @brief Returns the fault state of a port.
 *
 * A fault indicates that the device has stopped transferring data, for example after an adapter was
 * disconnected. The state is retained until the next pl_serial_start(). The port remains in the
 * running state and received characters can still be read.
 *
 * To recover, stop the port, reopen and reconfigure the device if the backend requires it, and
 * start the port.
 *
 * @param port  Port instance.
 * @retval PL_SERIAL_OK      No fault.
 * @retval PL_SERIAL_ERR_IO  Device failed. The backend context holds the platform error code.
 */
pl_serial_status_t pl_serial_fault(const pl_serial_port_t *port);

/**
 * @brief Returns the modem lines of a port.
 *
 * @param port  Port instance.
 * @return Combination of PL_SERIAL_LINE_ bits, 0 without PL_SERIAL_CAP_LINES.
 */
uint32_t pl_serial_lines_available(const pl_serial_port_t *port);

/**
 * @brief Reads the levels of the modem lines. May be called on a stopped port.
 *
 * @param      port   Port instance.
 * @param[out] lines  Combination of PL_SERIAL_LINE_ bits, set for asserted lines.
 * @retval PL_SERIAL_OK               Done.
 * @retval PL_SERIAL_ERR_UNSUPPORTED  No modem lines.
 * @retval PL_SERIAL_ERR_IO           Platform error.
 */
pl_serial_status_t pl_serial_lines_get(pl_serial_port_t *port, uint32_t *lines);

/**
 * @brief Sets modem outputs. May be called on a stopped port.
 *
 * Except for PL_SERIAL_ERR_IO, no output changes if the call fails.
 *
 * @param port    Port instance.
 * @param mask    Outputs to set.
 * @param values  Levels of the outputs in @p mask.
 * @retval PL_SERIAL_OK               Done.
 * @retval PL_SERIAL_ERR_INVALID      @p mask contains an input.
 * @retval PL_SERIAL_ERR_UNSUPPORTED  Output not available on this port.
 * @retval PL_SERIAL_ERR_BUSY         Output controlled by the port configuration.
 * @retval PL_SERIAL_ERR_IO           Platform error.
 */
pl_serial_status_t pl_serial_lines_set(pl_serial_port_t *port, uint32_t mask, uint32_t values);

#ifdef __cplusplus
}
#endif

#endif /* PL_SERIAL_H */
