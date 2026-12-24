/**
 * @file  pl_serial_posix.c
 * @brief Linux backend of pl_serial.
 *
 * The I/O thread waits in poll() for the device and for a pipe. The application writes to the pipe
 * after queueing or discarding characters and to stop the port. Two conditions cannot be waited for
 * with poll() and are checked every IO_STEP_MS while relevant: free space in a full receive ring,
 * and an empty output queue in the driver.
 *
 * The input queue of the kernel is limited, and characters lost behind it are not reported by all
 * drivers. Without receive flow control, the thread therefore reads at any time and counts the
 * characters that do not fit into the receive ring. With receive flow control, they remain in the
 * kernel, which pauses the peer.
 */
#include "pl_serial_posix.h"
#include "pl_serial_backend.h"

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/serial.h>
#include <poll.h>
#include <signal.h>
#include <stdatomic.h>
#include <stddef.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

/*
 * speed_t values are unspecified in POSIX. Arbitrary rates require values equal to the rate, as
 * provided by glibc 2.42 and later.
 */
#if B115200 != 115200
#error "speed_t values are not baud rates with this C library"
#endif

/* Polling interval of the I/O thread: one full-speed USB frame. */
#define IO_STEP_MS 1

/*
 * Number of characters in the input queue at which the kernel stops the driver, which can cause
 * losses in the device: N_TTY_BUF_SIZE - TTY_THRESHOLD_THROTTLE (Linux, drivers/tty/n_tty.c).
 */
#define INPUT_QUEUE_LIMIT (4096 - 128)

/* Sampling interval of the modem inputs. */
#define LINES_STEP_MS 10

/* Flow control characters, see PL_SERIAL_FLOW_XON_XOFF. */
#define XON  0x11u
#define XOFF 0x13u

/* Counter of each value returned by read_counts(). */
static const pl_serial_count_t error_kinds[PL_SERIAL_POSIX_ERROR_KINDS] = {
    PL_SERIAL_COUNT_FRAMING, PL_SERIAL_COUNT_PARITY,  PL_SERIAL_COUNT_BREAK,
    PL_SERIAL_COUNT_OVERRUN, PL_SERIAL_COUNT_OVERRUN,
};

/** Reads the error counters of the driver. Returns false if not supported. */
static bool read_counts(int fd, int counts[PL_SERIAL_POSIX_ERROR_KINDS])
{
    struct serial_icounter_struct ic;

    if (ioctl(fd, TIOCGICOUNT, &ic) != 0) {
        return false;
    }
    counts[0] = ic.frame;
    counts[1] = ic.parity;
    counts[2] = ic.brk;
    counts[3] = ic.overrun;
    counts[4] = ic.buf_overrun; /* driver buffer overrun */
    return true;
}

/** Stores errno in the context and returns PL_SERIAL_ERR_IO. */
static pl_serial_status_t io_error(pl_serial_posix_t *ctx)
{
    atomic_store(&ctx->error, errno);
    return PL_SERIAL_ERR_IO;
}

/** Wakes the I/O thread. */
static void wake(const pl_serial_posix_t *ctx)
{
    const char byte = 0;

    if (write(ctx->wake[1], &byte, 1u) < 0) {
        /* Pipe full: a wake-up is already pending. */
    }
}

static void drain_wakes(const pl_serial_posix_t *ctx)
{
    char bytes[16];

    while (read(ctx->wake[0], bytes, sizeof bytes) > 0) {
    }
}

/** Returns true if the output queue of the driver is empty, false also on error. */
static bool output_empty(const pl_serial_posix_t *ctx)
{
    int queued = 0;

    return ioctl(ctx->fd, TIOCOUTQ, &queued) == 0 && queued == 0;
}

/** Transfers new driver error counts to the port. Returns the resulting events. */
static uint32_t count_errors(pl_serial_posix_t *ctx)
{
    int      now[PL_SERIAL_POSIX_ERROR_KINDS];
    uint32_t events = 0u;

    if ((ctx->caps & PL_SERIAL_CAP_ERRORS) == 0u || !read_counts(ctx->fd, now)) {
        return 0u;
    }
    for (size_t i = 0; i < PL_SERIAL_POSIX_ERROR_KINDS; ++i) {
        /* Difference modulo 2^16, matching the counters of the port. */
        const uint16_t n = (uint16_t)((unsigned)now[i] - (unsigned)ctx->counted[i]);
        if (n != 0u) {
            pl_serial_backend_count(ctx->port, error_kinds[i], n);
            events = PL_SERIAL_EVENT_ERROR;
        }
        ctx->counted[i] = now[i];
    }
    return events;
}

/** Returns true if a read() or write() result is a permanent error. */
static bool failed(ssize_t n)
{
    return n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR;
}

/** Returns the number of characters in the input queue of the kernel, 0 on error. */
static int input_queued(const pl_serial_posix_t *ctx)
{
    int queued = 0;

    return ioctl(ctx->fd, FIONREAD, &queued) == 0 ? queued : 0;
}

/** Counts lost characters. Returns the resulting event. */
static uint32_t count_lost(pl_serial_posix_t *ctx, pl_serial_count_t kind, size_t n)
{
    pl_serial_backend_count(ctx->port, kind, (uint16_t)n);
    return PL_SERIAL_EVENT_ERROR;
}

/**
 * Reads a block from the device into the receive ring. If the ring is full, the characters are
 * discarded and counted. Returns the number of characters read. Adds to *events; *error is set to
 * errno on failure.
 */
static size_t receive(pl_serial_posix_t *ctx, uint32_t *events, int *error)
{
    uint8_t    excess[256];
    uint8_t   *dst = NULL;
    size_t     room = pl_ringbuf_reserve(&ctx->port->rx, &dst);
    const bool full = room == 0u;

    if (full) {
        dst = excess;
        room = sizeof excess;
    }
    /* If the peer is paused by flow control, a full input queue does not indicate a loss. */
    const bool stopped = !ctx->flow_rx && input_queued(ctx) > INPUT_QUEUE_LIMIT;
    /* The device is non-blocking, so the lock is held for the duration of one system call. */
    /* NOLINTNEXTLINE(clang-analyzer-unix.BlockInCriticalSection) */
    const ssize_t n = read(ctx->fd, dst, room);

    if (failed(n)) {
        *error = errno;
    }
    /* Errors are counted before the affected characters are committed. */
    *events |= count_errors(ctx);
    if (stopped) {
        *events |= count_lost(ctx, PL_SERIAL_COUNT_OVERRUN, 1u);
    }
    if (n <= 0) {
        return 0u;
    }
    if (full) {
        *events |= count_lost(ctx, PL_SERIAL_COUNT_RX_FULL, (size_t)n);
    } else {
        pl_ringbuf_commit(&ctx->port->rx, (size_t)n);
        *events |= PL_SERIAL_EVENT_RX;
    }
    return (size_t)n;
}

/** Writes from the transmit ring to the device. *error is set to errno on failure. */
static void transmit(pl_serial_posix_t *ctx, int *error)
{
    const uint8_t *src = NULL;
    const size_t   run = pl_ringbuf_peek(&ctx->port->tx, &src);
    const ssize_t  n = run == 0u ? 0 : write(ctx->fd, src, run);

    if (failed(n)) {
        *error = errno;
    }
    if (n > 0) {
        pl_ringbuf_consume(&ctx->port->tx, (size_t)n);
        ctx->tx_active = true;
    }
}

/** Performs one I/O pass after poll(). Called with the lock held. */
static uint32_t io_pass(pl_serial_posix_t *ctx, short revents, int *error)
{
    uint32_t events = 0u;

    if ((revents & POLLIN) != 0) {
        (void)receive(ctx, &events, error);
    } else {
        events |= count_errors(ctx); /* breaks and overruns may occur without data */
    }
    if ((revents & POLLOUT) != 0) {
        transmit(ctx, error);
    }
    if ((revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        *error = EIO;
    }
    if (*error == 0 && ctx->tx_active && pl_ringbuf_count(&ctx->port->tx) == 0u &&
        output_empty(ctx)) {
        ctx->tx_active = false;
        events |= PL_SERIAL_EVENT_TX_IDLE;
    }
    return events;
}

/** Returns true if changes of the modem inputs have to be reported. */
static bool lines_watched(const pl_serial_posix_t *ctx)
{
    return (ctx->port->events & PL_SERIAL_EVENT_LINES) != 0u &&
           (ctx->caps & PL_SERIAL_CAP_LINES) != 0u;
}

/** Returns true if a modem input has changed since the last call. */
static bool lines_changed(pl_serial_posix_t *ctx)
{
    const int inputs = TIOCM_CTS | TIOCM_DSR | TIOCM_CAR | TIOCM_RNG;
    const int before = ctx->lines;

    return ioctl(ctx->fd, TIOCMGET, &ctx->lines) == 0 && ((ctx->lines ^ before) & inputs) != 0;
}

/** Returns a monotonic time in milliseconds. */
static int64_t now_ms(void)
{
    struct timespec t;

    (void)clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/** Blocks until stop() is called. */
static void wait_for_stop(const pl_serial_posix_t *ctx)
{
    struct pollfd fd = {.fd = ctx->wake[0], .events = POLLIN};

    while (!atomic_load(&ctx->stopping)) {
        (void)poll(&fd, 1u, -1);
        drain_wakes(ctx);
    }
}

static void *io_thread(void *arg)
{
    pl_serial_posix_t *ctx = arg;
    pl_serial_port_t  *port = ctx->port;
    const bool         watch_lines = lines_watched(ctx);
    int64_t            lines_due = now_ms() + LINES_STEP_MS;
    int                error = 0;

    while (error == 0 && !atomic_load(&ctx->stopping)) {
        struct pollfd fds[2] = {{.fd = ctx->fd}, {.fd = ctx->wake[0], .events = POLLIN}};
        int           timeout = -1;

        if (watch_lines) {
            const int64_t left = lines_due - now_ms();
            timeout = left > 0 ? (int)left : 0;
        }
        (void)pthread_mutex_lock(&ctx->lock);
        /* With flow control, characters that do not fit into the ring remain in the kernel. */
        const bool room = !ctx->flow_rx || pl_ringbuf_space(&port->rx) != 0u;
        const bool pending = pl_ringbuf_count(&port->tx) != 0u;
        if (!room || (ctx->tx_active && !pending)) {
            timeout = IO_STEP_MS;
        }
        (void)pthread_mutex_unlock(&ctx->lock);
        fds[0].events = (short)((room ? POLLIN : 0) | (pending ? POLLOUT : 0));

        if (poll(fds, 2u, timeout) < 0) {
            continue; /* EINTR is the only possible error */
        }
        if ((fds[1].revents & POLLIN) != 0) {
            drain_wakes(ctx);
        }
        (void)pthread_mutex_lock(&ctx->lock);
        const uint32_t events = io_pass(ctx, fds[0].revents, &error);
        (void)pthread_mutex_unlock(&ctx->lock);
        if (events != 0u) {
            pl_serial_backend_notify(port, events);
        }

        /* USB adapters require a transfer, approx. 0.4 ms: not under the lock, and after the other
         * events have been reported. */
        if (watch_lines && error == 0 && now_ms() >= lines_due) {
            if (lines_changed(ctx)) {
                pl_serial_backend_notify(port, PL_SERIAL_EVENT_LINES);
            }
            lines_due = now_ms() + LINES_STEP_MS;
        }
    }
    if (error != 0) {
        atomic_store(&ctx->error, error);
        pl_serial_backend_fault(port);
        wait_for_stop(ctx);
    }
    return NULL;
}

static uint32_t posix_caps(void *ctx_)
{
    const pl_serial_posix_t *ctx = ctx_;

    return ctx->caps;
}

/** Sets data bits, parity and stop bits. Returns false if not supported by termios. */
static bool set_frame(struct termios *t, const pl_serial_config_t *config)
{
    static const tcflag_t sizes[] = {CS5, CS6, CS7, CS8};
    /* CMSPAR selects mark parity with PARODD and space parity without (termios(3)). */
    static const tcflag_t parities[] = {
        [PL_SERIAL_PARITY_NONE] = 0u,
        [PL_SERIAL_PARITY_EVEN] = PARENB,
        [PL_SERIAL_PARITY_ODD] = PARENB | PARODD,
        [PL_SERIAL_PARITY_MARK] = PARENB | CMSPAR | PARODD,
        [PL_SERIAL_PARITY_SPACE] = PARENB | CMSPAR,
    };

    if (config->data_bits > 8u || (config->stop_bits != PL_SERIAL_STOP_BITS_1 &&
                                   config->stop_bits != PL_SERIAL_STOP_BITS_2)) {
        return false;
    }
    t->c_cflag &= ~(tcflag_t)(CSIZE | PARENB | PARODD | CMSPAR | CSTOPB);
    t->c_cflag |= sizes[config->data_bits - 5u] | parities[config->parity];
    if (config->stop_bits == PL_SERIAL_STOP_BITS_2) {
        t->c_cflag |= CSTOPB;
    }
    return true;
}

/** Sets flow control. Returns false if not supported by termios. */
static bool set_flow(struct termios *t, const pl_serial_config_t *config)
{
    const bool tx_cts = config->flow_tx == PL_SERIAL_FLOW_RTS_CTS;
    const bool rx_rts = config->flow_rx == PL_SERIAL_FLOW_RTS_CTS;

    /* CRTSCTS applies to both directions. */
    if (tx_cts != rx_rts || config->flow_tx == PL_SERIAL_FLOW_DTR_DSR ||
        config->flow_rx == PL_SERIAL_FLOW_DTR_DSR) {
        return false;
    }
    t->c_cflag &= ~(tcflag_t)CRTSCTS;
    t->c_iflag &= ~(tcflag_t)(IXON | IXOFF);
    if (tx_cts) {
        t->c_cflag |= CRTSCTS;
    }
    if (config->flow_tx == PL_SERIAL_FLOW_XON_XOFF) {
        t->c_iflag |= IXON; /* output paused by a received XOFF */
    }
    if (config->flow_rx == PL_SERIAL_FLOW_XON_XOFF) {
        t->c_iflag |= IXOFF; /* XOFF sent when the input queue fills up */
    }
    t->c_cc[VSTART] = XON;
    t->c_cc[VSTOP] = XOFF;
    return true;
}

static pl_serial_status_t posix_configure(void *ctx_, const pl_serial_config_t *config)
{
    const tcflag_t cflags = CSIZE | PARENB | PARODD | CMSPAR | CSTOPB | CRTSCTS;
    const tcflag_t iflags = IXON | IXOFF;
    const speed_t  speed = (speed_t)config->baud;

    pl_serial_posix_t *ctx = ctx_;
    struct termios     t;
    struct termios     got;

    ctx->configured = false;
    if (tcgetattr(ctx->fd, &t) != 0) {
        return io_error(ctx);
    }
    if (!set_frame(&t, config) || !set_flow(&t, config) || cfsetispeed(&t, speed) != 0 ||
        cfsetospeed(&t, speed) != 0) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    /*
     * POSIX: tcsetattr() succeeds if any change was made and fails with EINVAL if none was. The
     * result is therefore verified by reading the settings back.
     */
    if ((tcsetattr(ctx->fd, TCSANOW, &t) != 0 && errno != EINVAL) ||
        tcgetattr(ctx->fd, &got) != 0) {
        return io_error(ctx);
    }
    ctx->flow_rx = config->flow_rx != PL_SERIAL_FLOW_NONE;
    ctx->configured = cfgetospeed(&got) == speed && cfgetispeed(&got) == speed &&
                      ((got.c_cflag ^ t.c_cflag) & cflags) == 0u &&
                      ((got.c_iflag ^ t.c_iflag) & iflags) == 0u;
    return ctx->configured ? PL_SERIAL_OK : PL_SERIAL_ERR_UNSUPPORTED;
}

/** Creates the I/O thread with all signals blocked. */
static int create_thread(pl_serial_posix_t *ctx)
{
    sigset_t all;
    sigset_t before;

    (void)sigfillset(&all);
    (void)pthread_sigmask(SIG_SETMASK, &all, &before);
    const int rc = pthread_create(&ctx->thread, NULL, io_thread, ctx);
    (void)pthread_sigmask(SIG_SETMASK, &before, NULL);
    return rc;
}

static pl_serial_status_t posix_start(void *ctx_, pl_serial_port_t *port)
{
    pl_serial_posix_t *ctx = ctx_;

    /* A reopened device has default settings and must be configured again. */
    assert(ctx->configured);

    ctx->port = port;
    ctx->tx_active = false;
    atomic_store(&ctx->stopping, false);
    /* Discard data buffered by the driver before the start. */
    if (tcflush(ctx->fd, TCIOFLUSH) != 0) {
        return io_error(ctx);
    }
    drain_wakes(ctx);
    if ((ctx->caps & PL_SERIAL_CAP_ERRORS) != 0u && !read_counts(ctx->fd, ctx->counted)) {
        return io_error(ctx);
    }
    if (lines_watched(ctx) && ioctl(ctx->fd, TIOCMGET, &ctx->lines) != 0) {
        return io_error(ctx);
    }
    errno = create_thread(ctx);
    return errno == 0 ? PL_SERIAL_OK : io_error(ctx);
}

static void posix_stop(void *ctx_)
{
    pl_serial_posix_t *ctx = ctx_;

    atomic_store(&ctx->stopping, true);
    wake(ctx);
    (void)pthread_join(ctx->thread, NULL);
    /* Characters already received by the kernel remain readable or are counted. */
    uint32_t events = 0u;
    int      error = 0;
    size_t   n = 1u;

    for (size_t left = (size_t)input_queued(ctx); left != 0u && n != 0u;
         left -= n < left ? n : left) {
        n = receive(ctx, &events, &error);
    }
    (void)ioctl(ctx->fd, TIOCCBRK); /* no effect without a break */
}

static void posix_tx_start(void *ctx)
{
    wake(ctx);
}

static bool posix_tx_idle(void *ctx)
{
    return output_empty(ctx);
}

static void posix_tx_discard(void *ctx_)
{
    pl_serial_posix_t *ctx = ctx_;

    (void)pthread_mutex_lock(&ctx->lock);
    if (pl_ringbuf_count(&ctx->port->tx) != 0u) {
        pl_serial_backend_tx_clear(ctx->port);
        ctx->tx_active = true; /* triggers PL_SERIAL_EVENT_TX_IDLE */
    }
    (void)pthread_mutex_unlock(&ctx->lock);
    wake(ctx);
}

static void posix_rx_discard(void *ctx_)
{
    pl_serial_posix_t *ctx = ctx_;

    /* The lock ensures that no character is in transit between driver and ring. */
    (void)pthread_mutex_lock(&ctx->lock);
    (void)tcflush(ctx->fd, TCIFLUSH);
    (void)pthread_mutex_unlock(&ctx->lock);
}

/* Modem lines and the corresponding TIOCM bits. */
static const struct {
    uint32_t line;
    int      tiocm;
} modem_lines[] = {
    {PL_SERIAL_LINE_DTR, TIOCM_DTR}, {PL_SERIAL_LINE_RTS, TIOCM_RTS},
    {PL_SERIAL_LINE_CTS, TIOCM_CTS}, {PL_SERIAL_LINE_DSR, TIOCM_DSR},
    {PL_SERIAL_LINE_DCD, TIOCM_CAR}, {PL_SERIAL_LINE_RI, TIOCM_RNG},
};
#define MODEM_LINES (sizeof modem_lines / sizeof modem_lines[0])

static uint32_t posix_lines_available(void *ctx)
{
    uint32_t lines = 0u;

    (void)ctx;
    for (size_t i = 0; i < MODEM_LINES; ++i) {
        lines |= modem_lines[i].line;
    }
    return lines;
}

static pl_serial_status_t posix_lines_get(void *ctx_, uint32_t *lines)
{
    pl_serial_posix_t *ctx = ctx_;
    int                bits = 0;

    if (ioctl(ctx->fd, TIOCMGET, &bits) != 0) {
        return io_error(ctx);
    }
    *lines = 0u;
    for (size_t i = 0; i < MODEM_LINES; ++i) {
        *lines |= (bits & modem_lines[i].tiocm) != 0 ? modem_lines[i].line : 0u;
    }
    return PL_SERIAL_OK;
}

static pl_serial_status_t posix_lines_set(void *ctx_, uint32_t mask, uint32_t values)
{
    pl_serial_posix_t *ctx = ctx_;
    int                on = 0;
    int                off = 0;

    for (size_t i = 0; i < MODEM_LINES; ++i) {
        on |= (mask & values & modem_lines[i].line) != 0u ? modem_lines[i].tiocm : 0;
        off |= (mask & ~values & modem_lines[i].line) != 0u ? modem_lines[i].tiocm : 0;
    }
    if ((on != 0 && ioctl(ctx->fd, TIOCMBIS, &on) != 0) ||
        (off != 0 && ioctl(ctx->fd, TIOCMBIC, &off) != 0)) {
        return io_error(ctx);
    }
    return PL_SERIAL_OK;
}

/* struct serial_rs485 specifies delays in milliseconds. */
#define US_PER_MS 1000u

/** Disables RS-485 mode and returns status. */
static pl_serial_status_t rs485_reject(const pl_serial_posix_t *ctx, pl_serial_status_t status)
{
    struct serial_rs485 off;

    (void)memset(&off, 0, sizeof off);
    (void)ioctl(ctx->fd, TIOCSRS485, &off);
    return status;
}

static pl_serial_status_t posix_rs485_set(void *ctx_, const pl_serial_rs485_t *rs485)
{
    const uint32_t flags = SER_RS485_ENABLED | SER_RS485_RTS_ON_SEND | SER_RS485_RTS_AFTER_SEND |
                           SER_RS485_RX_DURING_TX;

    pl_serial_posix_t  *ctx = ctx_;
    struct serial_rs485 want;
    struct serial_rs485 got;

    (void)memset(&want, 0, sizeof want);
    if (rs485->enabled) {
        if (rs485->delay_before_us % US_PER_MS != 0u || rs485->delay_after_us % US_PER_MS != 0u) {
            return rs485_reject(ctx, PL_SERIAL_ERR_UNSUPPORTED);
        }
        /* RTS level during transmission; the inverse level applies otherwise. */
        want.flags = SER_RS485_ENABLED |
                     (rs485->active_low ? SER_RS485_RTS_AFTER_SEND : SER_RS485_RTS_ON_SEND) |
                     (rs485->receive_own ? SER_RS485_RX_DURING_TX : 0u);
        want.delay_rts_before_send = rs485->delay_before_us / US_PER_MS;
        want.delay_rts_after_send = rs485->delay_after_us / US_PER_MS;
    }
    if (ioctl(ctx->fd, TIOCSRS485, &want) != 0 || ioctl(ctx->fd, TIOCGRS485, &got) != 0) {
        return rs485_reject(ctx, io_error(ctx));
    }
    /* Drivers may modify delays and flags. If disabled, only the enable flag is relevant. */
    if (((got.flags ^ want.flags) & (rs485->enabled ? flags : SER_RS485_ENABLED)) != 0u ||
        (rs485->enabled && (got.delay_rts_before_send != want.delay_rts_before_send ||
                            got.delay_rts_after_send != want.delay_rts_after_send))) {
        return rs485_reject(ctx, PL_SERIAL_ERR_UNSUPPORTED);
    }
    return PL_SERIAL_OK;
}

static pl_serial_status_t posix_break_set(void *ctx_, bool on)
{
    pl_serial_posix_t *ctx = ctx_;

    return ioctl(ctx->fd, on ? TIOCSBRK : TIOCCBRK) == 0 ? PL_SERIAL_OK : io_error(ctx);
}

const pl_serial_backend_t pl_serial_posix = {
    .caps = posix_caps,
    .configure = posix_configure,
    .start = posix_start,
    .stop = posix_stop,
    .tx_start = posix_tx_start,
    .tx_idle = posix_tx_idle,
    .rx_poll = NULL, /* characters are committed by the I/O thread */
    .tx_discard = posix_tx_discard,
    .rx_discard = posix_rx_discard,
    .lines_available = posix_lines_available,
    .lines_get = posix_lines_get,
    .lines_set = posix_lines_set,
    .rs485_set = posix_rs485_set,
    .rs485_line = PL_SERIAL_LINE_RTS,
    .break_set = posix_break_set,
};

/** Creates the non-blocking wake-up pipe. */
static bool make_wake_pipe(pl_serial_posix_t *ctx)
{
    if (pipe(ctx->wake) != 0) {
        return false;
    }
    for (size_t i = 0; i < 2u; ++i) {
        if (fcntl(ctx->wake[i], F_SETFL, O_NONBLOCK) != 0 ||
            fcntl(ctx->wake[i], F_SETFD, FD_CLOEXEC) != 0) {
            return false;
        }
    }
    return true;
}

/** Disables all input and output processing and selects non-blocking reads. */
static bool make_raw(int fd)
{
    struct termios t;

    if (tcgetattr(fd, &t) != 0) {
        return false;
    }
    t.c_iflag &= ~(tcflag_t)(IGNBRK | BRKINT | IGNPAR | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL |
                             IXON | IXOFF | IXANY);
    /* Required without parity as well: cp210x reports line errors only if INPCK is set. */
    t.c_iflag |= INPCK;
    t.c_oflag &= ~(tcflag_t)OPOST;
    t.c_lflag &= ~(tcflag_t)(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    t.c_cflag |= CREAD | CLOCAL;
    t.c_cflag &= ~(tcflag_t)HUPCL; /* keep DTR and RTS on close */
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 0;
    return tcsetattr(fd, TCSANOW, &t) == 0;
}

/** Determines the capabilities supported by the driver. */
static uint32_t find_caps(int fd)
{
    int                 counts[PL_SERIAL_POSIX_ERROR_KINDS];
    int                 lines = 0;
    struct serial_rs485 rs485;
    uint32_t            caps = PL_SERIAL_CAP_BREAK;

    caps |= read_counts(fd, counts) ? PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_ERRORS_EXACT : 0u;
    caps |= ioctl(fd, TIOCMGET, &lines) == 0 ? PL_SERIAL_CAP_LINES : 0u;
    caps |= ioctl(fd, TIOCGRS485, &rs485) == 0 ? PL_SERIAL_CAP_RS485 : 0u;
    return caps;
}

pl_serial_status_t pl_serial_posix_open(pl_serial_posix_t *ctx, const char *path)
{
    assert(ctx != NULL);
    assert(path != NULL);

    ctx->wake[0] = -1;
    ctx->wake[1] = -1;
    ctx->port = NULL;
    ctx->configured = false;
    ctx->flow_rx = false;
    ctx->tx_active = false;
    ctx->lines = 0;
    (void)memset(ctx->counted, 0, sizeof ctx->counted);
    atomic_init(&ctx->error, 0);
    atomic_init(&ctx->stopping, false);
    (void)pthread_mutex_init(&ctx->lock, NULL); /* cannot fail with default attributes on Linux */

    ctx->fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    /* Locked before the settings are changed. */
    if (ctx->fd < 0 || ioctl(ctx->fd, TIOCEXCL) != 0 || !make_raw(ctx->fd) ||
        !make_wake_pipe(ctx)) {
        const pl_serial_status_t status = io_error(ctx);
        pl_serial_posix_close(ctx);
        return status;
    }
    ctx->caps = find_caps(ctx->fd);
    return PL_SERIAL_OK;
}

void pl_serial_posix_close(pl_serial_posix_t *ctx)
{
    assert(ctx != NULL);

    int *const fds[] = {&ctx->fd, &ctx->wake[0], &ctx->wake[1]};

    /* The lock belongs to the device and otherwise remains while any other program has it open. */
    if (ctx->fd >= 0) {
        (void)ioctl(ctx->fd, TIOCNXCL);
    }
    for (size_t i = 0; i < sizeof fds / sizeof fds[0]; ++i) {
        if (*fds[i] >= 0) {
            (void)close(*fds[i]);
        }
        *fds[i] = -1;
    }
    (void)pthread_mutex_destroy(&ctx->lock);
}
