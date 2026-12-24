/**
 * @file  pl_serial_posix.h
 * @brief Linux backend of pl_serial, based on termios and one I/O thread per port.
 *
 * Usage: open the device with pl_serial_posix_open(), then pass &pl_serial_posix and the context to
 * pl_serial_init(). A reopened device must be configured again before the port is started.
 *
 * Supported configurations:
 *
 *   data bits      5 to 8
 *   parity         none, even, odd; mark and space if supported by the driver
 *   stop bits      1, 2
 *   flow control   XON/XOFF per direction, RTS/CTS for both directions only
 *
 * The configuration is read back from the driver and rejected if it differs from the request. A
 * character received with a parity or framing error is read as 0 (termios(3), INPCK).
 *
 * Capabilities, determined by pl_serial_posix_open():
 *
 *   PL_SERIAL_CAP_BREAK          always reported; not all drivers implement it
 *   PL_SERIAL_CAP_ERRORS,
 *   PL_SERIAL_CAP_ERRORS_EXACT   driver supports TIOCGICOUNT; some adapters report no errors to the
 *                                driver, in which case the counters remain 0
 *   PL_SERIAL_CAP_LINES          driver supports TIOCMGET; if PL_SERIAL_EVENT_LINES is requested,
 *                                inputs are sampled every 10 ms, which occupies the I/O thread for
 *                                approx. 0.4 ms with a USB adapter
 *   PL_SERIAL_CAP_RS485          driver supports TIOCGRS485; the driver enable is RTS, delays are
 *                                whole milliseconds; an RS-485 mode already enabled in the driver
 *                                remains active until pl_serial_rs485_set() is called
 *
 * Without receive flow control, characters that do not fit into the receive ring are counted as
 * PL_SERIAL_COUNT_RX_FULL. If the I/O thread is not executed until the input queue of the kernel is
 * full, which takes approx. 40 ms at 921600 baud and 340 ms at 115200 baud, characters may be lost
 * in the device. One PL_SERIAL_COUNT_OVERRUN is then counted, whether or not the driver reports a
 * loss.
 *
 * The device is locked while it is open (TIOCEXCL): a further open() by any program fails with
 * EBUSY. Otherwise, each program would receive a part of the data without an indication. The lock
 * does not affect programs that have opened the device before, and processes with the capability
 * CAP_SYS_ADMIN, such as services running as root (TIOCEXCL(2const)).
 *
 * The I/O thread has the scheduling policy and priority of the thread that calls pl_serial_start(),
 * unless that thread has set SCHED_RESET_ON_FORK. The callback is executed in the I/O thread. For
 * short delays on a busy system, the port is started from a thread with SCHED_FIFO or SCHED_RR, which
 * requires a permission (RLIMIT_RTPRIO, sched(7)).
 *
 * Linux asserts DTR and RTS when the device is opened. pl_serial_tx_idle() reports the state of the
 * driver's output queue and does not cover characters buffered in a USB adapter.
 */
#ifndef PL_SERIAL_POSIX_H
#define PL_SERIAL_POSIX_H

#include "pl_atomic.h"
#include "pl_serial.h"

#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Number of error counters read from the driver. */
#define PL_SERIAL_POSIX_ERROR_KINDS 5

/** @brief Backend context. All fields except error are private. */
typedef struct {
    int fd;               /**< Device, -1 if closed. */
    int wake[2];          /**< Pipe that wakes the I/O thread. */
    PL_ATOMIC(int) error; /**< errno of the last failed operation. */
    uint32_t          caps;
    bool              configured; /**< Device configured since it was opened. */
    bool              flow_rx;    /**< Receive flow control is configured. */
    pl_serial_port_t *port;       /**< Set by start(). */
    pthread_t         thread;
    PL_ATOMIC(bool) stopping;  /**< Requests the I/O thread to exit. */
    pthread_mutex_t lock;      /**< Serializes thread I/O and discards. */
    bool            tx_active; /**< PL_SERIAL_EVENT_TX_IDLE pending. Protected by lock. */
    int counted[PL_SERIAL_POSIX_ERROR_KINDS]; /**< Last driver counts. I/O thread only. */
    int lines;                                /**< Last modem line state. I/O thread only. */
} pl_serial_posix_t;

/** @brief Backend interface. The context type is pl_serial_posix_t. */
extern const pl_serial_backend_t pl_serial_posix;

/**
 * @brief Opens and locks a terminal device.
 *
 * @param[out] ctx   Backend context.
 * @param      path  Device path, for example "/dev/ttyUSB0".
 * @retval PL_SERIAL_OK      Device opened.
 * @retval PL_SERIAL_ERR_IO  Open failed. ctx->error holds errno and the context is closed. EBUSY:
 *                           the device is locked by another port or program.
 */
pl_serial_status_t pl_serial_posix_open(pl_serial_posix_t *ctx, const char *path);

/**
 * @brief Closes the device. The port using it must be stopped.
 *
 * @param ctx  Open context.
 */
void pl_serial_posix_close(pl_serial_posix_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* PL_SERIAL_POSIX_H */
