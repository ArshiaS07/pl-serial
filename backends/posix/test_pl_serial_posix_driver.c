/**
 * @file  test_pl_serial_posix_driver.c
 * @brief Linux backend tests with a simulated serial driver.
 *
 * The program defines ioctl(), read(), tcgetattr() and tcsetattr(), which take precedence over the
 * C library at link time. The simulation adds frame formats, error counters, an output queue, modem
 * lines, an RS-485 mode and breaks to a pseudo-terminal, which transfers the data.
 */
#include "test_posix_port.h"

#include <dlfcn.h>
#include <linux/serial.h>
#include <pthread.h>
#include <stdarg.h>
#include <sys/ioctl.h>
#include <sys/syscall.h>
#include <termios.h>

/* Blocks read() after characters have been read. */
#define HOLD_READ 1ul

/* State of the simulated driver, shared with the I/O thread. */
static struct {
    pthread_mutex_t               lock;
    bool                          no_counts;
    bool                          no_lines;
    bool                          no_rs485;
    struct serial_icounter_struct counts;
    unsigned long                 hold;       /* blocked ioctl() request, HOLD_READ, or 0 */
    unsigned                      held;       /* number of blocked calls */
    unsigned                      samples;    /* calls of TIOCMGET */
    int                           queued;     /* characters in the output queue */
    int                           input;      /* characters in the input queue */
    int                           read_errno; /* error returned by read(), 0 for none */
    int                           lines;      /* TIOCM bits */
    bool                          loopback;   /* RTS connected to CTS, DTR to DSR and DCD */
    struct serial_rs485           rs485;
    unsigned                      rs485_enables;    /* number of times the mode was enabled */
    uint32_t                      rs485_lost_flags; /* flags not supported by the driver */
    uint32_t                      rs485_max_delay;  /* limit in milliseconds */
    bool                          break_active;
    bool                          has_termios; /* attributes set by tcsetattr() */
    struct termios                termios;
    int                           set_errno;   /* error returned by tcsetattr(), 0 for none */
    tcflag_t                      lost_cflags; /* c_cflag bits not supported by the driver */
} drv = {.lock = PTHREAD_MUTEX_INITIALIZER};

/* Resets the driver: all features available, no errors, all lines off. */
static void reset_driver(void)
{
    (void)pthread_mutex_lock(&drv.lock);
    drv.no_counts = false;
    drv.no_lines = false;
    drv.no_rs485 = false;
    (void)memset(&drv.counts, 0, sizeof drv.counts);
    drv.hold = 0u;
    drv.held = 0u;
    drv.samples = 0u;
    drv.queued = 0;
    drv.input = 0;
    drv.read_errno = 0;
    drv.lines = 0;
    drv.loopback = false;
    (void)memset(&drv.rs485, 0, sizeof drv.rs485);
    drv.rs485_enables = 0u;
    drv.rs485_lost_flags = 0u;
    drv.rs485_max_delay = 100u; /* limit of the Linux serial core */
    drv.break_active = false;
    drv.has_termios = false;
    drv.set_errno = 0;
    drv.lost_cflags = 0u;
    (void)pthread_mutex_unlock(&drv.lock);
}

/* Executes statements with the driver lock held. */
#define WITH_DRIVER(...)                                                                           \
    do {                                                                                           \
        (void)pthread_mutex_lock(&drv.lock);                                                       \
        __VA_ARGS__;                                                                               \
        (void)pthread_mutex_unlock(&drv.lock);                                                     \
    } while (0)

/* Returns a value of the driver state. */
static int driver_int(const int *value)
{
    int v = 0;

    WITH_DRIVER(v = *value);
    return v;
}

static int not_supported(void)
{
    errno = ENOTTY;
    return -1;
}

static int driver_set_rs485(const struct serial_rs485 *want)
{
    if (drv.no_rs485) {
        return not_supported();
    }
    drv.rs485 = *want;
    drv.rs485.flags &= ~drv.rs485_lost_flags;
    if (drv.rs485.delay_rts_before_send > drv.rs485_max_delay) {
        drv.rs485.delay_rts_before_send = drv.rs485_max_delay;
    }
    if (drv.rs485.delay_rts_after_send > drv.rs485_max_delay) {
        drv.rs485.delay_rts_after_send = drv.rs485_max_delay;
    }
    drv.rs485_enables += (want->flags & SER_RS485_ENABLED) != 0u ? 1u : 0u;
    return 0;
}

/* Returns the line levels, including the loopback connection. */
static int line_levels(void)
{
    if (!drv.loopback) {
        return drv.lines;
    }
    return (drv.lines & (TIOCM_DTR | TIOCM_RTS)) | ((drv.lines & TIOCM_RTS) != 0 ? TIOCM_CTS : 0) |
           ((drv.lines & TIOCM_DTR) != 0 ? TIOCM_DSR | TIOCM_CD : 0);
}

/* Handles a request. *handled is false for requests of the pseudo-terminal. */
static int driver_ioctl(unsigned long request, void *arg, bool *handled)
{
    *handled = true;
    switch (request) {
    case TIOCGICOUNT:
        *(struct serial_icounter_struct *)arg = drv.counts;
        return drv.no_counts ? not_supported() : 0;
    case TIOCOUTQ:
        *(int *)arg = drv.queued;
        return 0;
    case FIONREAD:
        *(int *)arg = drv.input;
        return 0;
    case TIOCMGET:
        ++drv.samples;
        *(int *)arg = line_levels();
        return drv.no_lines ? not_supported() : 0;
    case TIOCMBIS:
        drv.lines |= *(const int *)arg;
        return drv.no_lines ? not_supported() : 0;
    case TIOCMBIC:
        drv.lines &= ~*(const int *)arg;
        return drv.no_lines ? not_supported() : 0;
    case TIOCSRS485:
        return driver_set_rs485(arg);
    case TIOCGRS485:
        *(struct serial_rs485 *)arg = drv.rs485;
        return drv.no_rs485 ? not_supported() : 0;
    case TIOCSBRK:
    case TIOCCBRK:
        drv.break_active = request == TIOCSBRK;
        return 0;
    default:
        *handled = false;
        return 0;
    }
}

/* Blocks while the request is held. */
static void wait_while_held(unsigned long request)
{
    bool hold = false;

    WITH_DRIVER(hold = drv.hold == request; drv.held += hold ? 1u : 0u);
    while (hold) {
        sleep_ms(1);
        WITH_DRIVER(hold = drv.hold == request);
    }
}

/* Waits until a call is blocked. */
static void wait_until_held(void)
{
    unsigned held = 0u;

    for (int waited = 0; held == 0u && waited < WAIT_MS; ++waited) {
        sleep_ms(1);
        WITH_DRIVER(held = drv.held);
    }
    PL_CHECK_EQ(held, 1);
}

int ioctl(int fd, unsigned long request, ...)
{
    va_list args;
    bool    handled = false;
    int     result = 0;

    va_start(args, request);
    void *arg = va_arg(args, void *);
    va_end(args);
    wait_while_held(request);
    WITH_DRIVER(result = driver_ioctl(request, arg, &handled));
    return handled ? result : (int)syscall(SYS_ioctl, fd, request, arg);
}

ssize_t read(int fd, void *dst, size_t size)
{
    const int error = driver_int(&drv.read_errno);

    if (error != 0) {
        errno = error;
        return -1;
    }

    const ssize_t n = (ssize_t)syscall(SYS_read, fd, dst, size);

    if (n > 0) {
        wait_while_held(HOLD_READ);
    }
    return n;
}

int tcsetattr(int fd, int actions, const struct termios *t)
{
    int (*real)(int, int, const struct termios *) = NULL;

    if (drv.set_errno != 0) {
        errno = drv.set_errno;
        return -1;
    }
    *(void **)&real = dlsym(RTLD_NEXT, "tcsetattr");
    WITH_DRIVER(drv.termios = *t; drv.termios.c_cflag &= ~drv.lost_cflags; drv.has_termios = true);
    (void)real(fd, actions, t); /* fails for frame formats not supported by pseudo-terminals */
    return 0;
}

int tcgetattr(int fd, struct termios *t)
{
    int (*real)(int, struct termios *) = NULL;
    bool has = false;

    WITH_DRIVER(has = drv.has_termios; if (has) { *t = drv.termios; });
    *(void **)&real = dlsym(RTLD_NEXT, "tcgetattr");
    return has ? 0 : real(fd, t);
}

/* Initializes a port on the simulated driver. */
static void set_up_on_driver(posix_port_t *p)
{
    reset_driver();
    set_up(p);
}

#define ALL_CAPS                                                                                   \
    (PL_SERIAL_CAP_BREAK | PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_ERRORS_EXACT |                     \
     PL_SERIAL_CAP_LINES | PL_SERIAL_CAP_RS485)

static void test_caps(void)
{
    static posix_port_t p;

    set_up_on_driver(&p);
    PL_CHECK_EQ(pl_serial_caps(&p.port), ALL_CAPS);
    tear_down(&p);

    reset_driver();
    drv.no_counts = true;
    set_up(&p);
    PL_CHECK_EQ(pl_serial_caps(&p.port),
                ALL_CAPS & ~(PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_ERRORS_EXACT));
    tear_down(&p);
    reset_driver();
    drv.no_lines = true;
    set_up(&p);
    PL_CHECK_EQ(pl_serial_caps(&p.port), ALL_CAPS & ~PL_SERIAL_CAP_LINES);
    PL_CHECK_EQ(pl_serial_lines_available(&p.port), 0);
    tear_down(&p);
    reset_driver();
    drv.no_rs485 = true;
    set_up(&p);
    PL_CHECK_EQ(pl_serial_caps(&p.port), ALL_CAPS & ~PL_SERIAL_CAP_RS485);
    tear_down(&p);
}

static void test_configure_frame_formats(void)
{
    static const tcflag_t sizes[] = {CS5, CS6, CS7, CS8};
    static const struct {
        pl_serial_parity_t parity;
        tcflag_t           cflags;
    } parities[] = {
        {PL_SERIAL_PARITY_NONE, 0u},
        {PL_SERIAL_PARITY_EVEN, PARENB},
        {PL_SERIAL_PARITY_ODD, PARENB | PARODD},
        {PL_SERIAL_PARITY_MARK, PARENB | PARODD | CMSPAR},
        {PL_SERIAL_PARITY_SPACE, PARENB | CMSPAR},
    };
    static posix_port_t p;
    set_up_on_driver(&p);

    for (unsigned bits = 5u; bits <= 8u; ++bits) {
        for (size_t i = 0; i < sizeof parities / sizeof parities[0]; ++i) {
            pl_serial_config_t c = config_8n1;
            c.data_bits = (uint8_t)bits;
            c.parity = parities[i].parity;
            PL_CHECK_EQ(pl_serial_configure(&p.port, &c), PL_SERIAL_OK);
            PL_CHECK_EQ(drv.termios.c_cflag & (CSIZE | PARENB | PARODD | CMSPAR),
                        sizes[bits - 5u] | parities[i].cflags);
            PL_CHECK((drv.termios.c_iflag & INPCK) != 0u);
        }
    }

    /* Without CMSPAR, mark parity would become odd parity. */
    pl_serial_config_t mark = config_8n1;
    mark.parity = PL_SERIAL_PARITY_MARK;
    drv.lost_cflags = CMSPAR;
    PL_CHECK_EQ(pl_serial_configure(&p.port, &mark), PL_SERIAL_ERR_UNSUPPORTED);
    drv.set_errno = EIO;
    PL_CHECK_EQ(pl_serial_configure(&p.port, &config_8n1), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(p.ctx.error, EIO);
    tear_down(&p);
}

static const struct {
    uint32_t line;
    int      tiocm;
} lines[] = {
    {PL_SERIAL_LINE_DTR, TIOCM_DTR}, {PL_SERIAL_LINE_RTS, TIOCM_RTS},
    {PL_SERIAL_LINE_CTS, TIOCM_CTS}, {PL_SERIAL_LINE_DSR, TIOCM_DSR},
    {PL_SERIAL_LINE_DCD, TIOCM_CD},  {PL_SERIAL_LINE_RI, TIOCM_RI},
};
enum { LINES = sizeof lines / sizeof lines[0] };

static void test_lines_get_set(void)
{
    static posix_port_t p;
    uint32_t            all = 0u;
    uint32_t            got = 0u;
    set_up_on_driver(&p);

    for (size_t i = 0; i < LINES; ++i) {
        all |= lines[i].line;
        WITH_DRIVER(drv.lines = lines[i].tiocm);
        PL_CHECK_EQ(pl_serial_lines_get(&p.port, &got), PL_SERIAL_OK);
        PL_CHECK_EQ(got, lines[i].line);
    }
    PL_CHECK_EQ(pl_serial_lines_available(&p.port), all);

    /* Outputs are set individually, inputs are unaffected. */
    WITH_DRIVER(drv.lines = TIOCM_CTS);
    PL_CHECK_EQ(pl_serial_configure(&p.port, &config_8n1), PL_SERIAL_OK);
    PL_CHECK_EQ(driver_int(&drv.lines), TIOCM_CTS | TIOCM_DTR | TIOCM_RTS);
    PL_CHECK_EQ(pl_serial_lines_set(&p.port, PL_SERIAL_LINE_OUTPUTS, PL_SERIAL_LINE_RTS),
                PL_SERIAL_OK);
    PL_CHECK_EQ(driver_int(&drv.lines), TIOCM_CTS | TIOCM_RTS);
    PL_CHECK_EQ(pl_serial_lines_set(&p.port, PL_SERIAL_LINE_OUTPUTS, PL_SERIAL_LINE_DTR),
                PL_SERIAL_OK);
    PL_CHECK_EQ(driver_int(&drv.lines), TIOCM_CTS | TIOCM_DTR);

    WITH_DRIVER(drv.no_lines = true); /* driver failure */
    PL_CHECK_EQ(pl_serial_lines_get(&p.port, &got), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(p.ctx.error, ENOTTY);
    PL_CHECK_EQ(pl_serial_lines_set(&p.port, PL_SERIAL_LINE_DTR, 0u), PL_SERIAL_ERR_IO);
    tear_down(&p);
}

static void test_lines_event(void)
{
    static posix_port_t p;
    unsigned            events = 0u;
    set_up_on_driver(&p);

    WITH_DRIVER(drv.lines = TIOCM_DSR); /* asserted before the start */
    run(&p, &config_8n1);
    PL_CHECK_EQ(pl_serial_lines_set(&p.port, PL_SERIAL_LINE_RTS, 0u), PL_SERIAL_OK);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_LINES), 0); /* output change */

    for (size_t i = 2; i < LINES; ++i) {
        WITH_DRIVER(drv.lines ^= lines[i].tiocm);
        ++events;
        WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_LINES) == events);
    }
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_LINES), events);
    tear_down(&p);
}

/* The lines are sampled at a fixed interval, also while characters are received. */
static void test_lines_sampling_interval(void)
{
    enum { CHARACTERS = 200, STEP_MS = 10 };
    static posix_port_t p;
    struct timespec     start;
    struct timespec     end;
    unsigned            before = 0u;
    unsigned            samples = 0u;
    set_up_on_driver(&p);

    run(&p, &config_8n1);
    (void)clock_gettime(CLOCK_MONOTONIC, &start);
    WITH_DRIVER(before = drv.samples);
    for (unsigned i = 1u; i <= CHARACTERS; ++i) {
        peer_write(&p, "x", 1u);
        WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_RX) == i);
    }
    WITH_DRIVER(samples = drv.samples - before);
    (void)clock_gettime(CLOCK_MONOTONIC, &end);

    const long ms = (end.tv_sec - start.tv_sec) * 1000 + (end.tv_nsec - start.tv_nsec) / 1000000;
    PL_CHECK(samples >= 2u);
    PL_CHECK(samples <= (unsigned)(ms / STEP_MS) + 1u);
    pl_serial_stop(&p.port);

    /* Not sampled unless requested. */
    pl_serial_callback_set(&p.port, EVENTS & ~PL_SERIAL_EVENT_LINES, record_events, &p);
    WITH_DRIVER(before = drv.samples);
    run(&p, &config_8n1);
    peer_write(&p, "x", 1u);
    WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_RX) == CHARACTERS + 1u);
    sleep_ms(QUIET_MS);
    WITH_DRIVER(samples = drv.samples - before);
    PL_CHECK_EQ(samples, 0);
    tear_down(&p);
}

/* Received characters are reported before a sample that is due at the same time. */
static void test_lines_sampling_after_events(void)
{
    static posix_port_t p;
    set_up_on_driver(&p);

    run(&p, &config_8n1);
    WITH_DRIVER(drv.hold = HOLD_READ);
    peer_write(&p, "x", 1u);
    wait_until_held();
    sleep_ms(QUIET_MS); /* the sample is due */
    WITH_DRIVER(drv.lines ^= TIOCM_CTS; drv.held = 0u; drv.hold = TIOCMGET);
    wait_until_held();
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_RX), 1);
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_LINES), 0);
    WITH_DRIVER(drv.hold = 0u);
    WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_LINES) == 1u);
    tear_down(&p);
}

/* Outputs are looped back to the inputs. */
static void test_lines_loopback(void)
{
    const uint32_t      by_dtr = PL_SERIAL_LINE_DTR | PL_SERIAL_LINE_DSR | PL_SERIAL_LINE_DCD;
    const uint32_t      by_rts = PL_SERIAL_LINE_RTS | PL_SERIAL_LINE_CTS;
    static posix_port_t p;
    pl_serial_config_t  c = config_8n1;
    uint32_t            got = 0u;
    set_up_on_driver(&p);

    drv.loopback = true;
    run(&p, &c);
    PL_CHECK_EQ(pl_serial_lines_get(&p.port, &got), PL_SERIAL_OK);
    PL_CHECK_EQ(got, by_dtr | by_rts);
    PL_CHECK_EQ(pl_serial_lines_set(&p.port, PL_SERIAL_LINE_RTS, 0u), PL_SERIAL_OK);
    WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_LINES) == 1u);
    PL_CHECK_EQ(pl_serial_lines_get(&p.port, &got), PL_SERIAL_OK);
    PL_CHECK_EQ(got, by_dtr);
    PL_CHECK_EQ(pl_serial_lines_set(&p.port, PL_SERIAL_LINE_OUTPUTS, PL_SERIAL_LINE_RTS),
                PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_lines_get(&p.port, &got), PL_SERIAL_OK);
    PL_CHECK_EQ(got, by_rts);
    pl_serial_stop(&p.port);

    /* RTS is controlled by flow control, DTR by the application. */
    c.flow_tx = PL_SERIAL_FLOW_RTS_CTS;
    c.flow_rx = PL_SERIAL_FLOW_RTS_CTS;
    run(&p, &c);
    PL_CHECK((drv.termios.c_cflag & CRTSCTS) != 0u);
    PL_CHECK_EQ(pl_serial_lines_set(&p.port, PL_SERIAL_LINE_RTS, 0u), PL_SERIAL_ERR_BUSY);
    PL_CHECK_EQ(pl_serial_lines_set(&p.port, PL_SERIAL_LINE_DTR, PL_SERIAL_LINE_DTR), PL_SERIAL_OK);
    PL_CHECK_EQ(pl_serial_lines_get(&p.port, &got), PL_SERIAL_OK);
    PL_CHECK_EQ(got & by_dtr, by_dtr);
    tear_down(&p);
}

static void test_error_counters(void)
{
    static posix_port_t p;
    pl_serial_stats_t   s;
    set_up_on_driver(&p);

    WITH_DRIVER(drv.counts.frame = 1000; drv.counts.brk = 1000); /* before the start */
    run(&p, &config_8n1);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_ERROR), 0);

    WITH_DRIVER(drv.counts.frame += 1; drv.counts.parity += 2; drv.counts.brk += 3;
                drv.counts.overrun += 4; drv.counts.buf_overrun += 5);
    WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_ERROR) == 1u);
    pl_serial_stats(&p.port, &s);
    PL_CHECK_EQ(s.count[PL_SERIAL_COUNT_FRAMING], 1);
    PL_CHECK_EQ(s.count[PL_SERIAL_COUNT_PARITY], 2);
    PL_CHECK_EQ(s.count[PL_SERIAL_COUNT_BREAK], 3);
    PL_CHECK_EQ(s.count[PL_SERIAL_COUNT_OVERRUN], 4 + 5);
    PL_CHECK_EQ(s.count[PL_SERIAL_COUNT_RX_FULL], 0);
    PL_CHECK_EQ(s.count[PL_SERIAL_COUNT_NOISE], 0);
    tear_down(&p);
}

/* The input queue has reached the limit at which the kernel stops the driver. */
static void test_input_queue_limit(void)
{
    static const struct {
        int              queued;
        pl_serial_flow_t flow_rx;
        unsigned         overruns;
    } cases[] = {
        {3968, PL_SERIAL_FLOW_NONE, 0u},
        {3969, PL_SERIAL_FLOW_NONE, 1u},
        {3969, PL_SERIAL_FLOW_XON_XOFF, 0u}, /* the peer has been paused */
    };

    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        static posix_port_t p;
        pl_serial_config_t  c = config_8n1;
        pl_serial_stats_t   s;
        set_up_on_driver(&p);

        c.flow_rx = cases[i].flow_rx;
        run(&p, &c);
        WITH_DRIVER(drv.input = cases[i].queued);
        peer_write(&p, "x", 1u);
        WAIT_FOR(pl_serial_rx_count(&p.port) == 1u);
        pl_serial_stats(&p.port, &s);
        PL_CHECK_EQ(s.count[PL_SERIAL_COUNT_OVERRUN], cases[i].overruns);
        WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_RX) == 1u);
        PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_ERROR), cases[i].overruns);
        WITH_DRIVER(drv.input = 0);
        tear_down(&p);
    }
}

/* A read error that is not permanent has no effect, any other one is a fault. */
static void test_read_error(void)
{
    static posix_port_t p;
    set_up_on_driver(&p);

    run(&p, &config_8n1);
    WITH_DRIVER(drv.read_errno = EINTR);
    peer_write(&p, "x", 1u);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(pl_serial_fault(&p.port), PL_SERIAL_OK);
    WITH_DRIVER(drv.read_errno = 0);
    WAIT_FOR(pl_serial_rx_count(&p.port) == 1u);

    WITH_DRIVER(drv.read_errno = EIO);
    peer_write(&p, "y", 1u);
    WAIT_FOR(pl_serial_fault(&p.port) == PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(p.ctx.error, EIO);
    WITH_DRIVER(drv.read_errno = 0);
    tear_down(&p);
}

/* An error is visible as soon as the affected character is readable. */
static void test_error_counted_before_data(void)
{
    enum { TIMES = 300 };
    static posix_port_t p;
    pl_serial_stats_t   s;
    unsigned            late = 0u;
    uint8_t             byte = 0u;
    set_up_on_driver(&p);

    run(&p, &config_8n1);
    for (unsigned i = 1u; i <= TIMES; ++i) {
        WITH_DRIVER(++drv.counts.frame);
        peer_write(&p, "x", 1u);
        for (long spins = 0; pl_serial_read(&p.port, &byte, 1u) == 0u && spins < 100000000;
             ++spins) {
        }
        pl_serial_stats(&p.port, &s);
        late += s.count[PL_SERIAL_COUNT_FRAMING] < i ? 1u : 0u;
    }
    PL_CHECK_EQ(late, 0);
    tear_down(&p);
}

/*
 * The event requires an empty ring and an empty driver queue. Modem lines are disabled so that the
 * I/O thread is not woken by line sampling.
 */
static void test_tx_idle_driver_queue(void)
{
    static posix_port_t p;
    pl_serial_config_t  c = config_8n1;
    uint8_t             got = 0u;
    reset_driver();
    drv.no_lines = true;
    set_up(&p);

    c.flow_tx = PL_SERIAL_FLOW_XON_XOFF;
    run(&p, &c);
    WITH_DRIVER(drv.queued = 1);
    PL_CHECK_EQ(pl_serial_write(&p.port, "a", 1u), 1);
    PL_CHECK_EQ(peer_read(&p, &got, 1u), 1);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_TX_IDLE), 0);
    PL_CHECK(!pl_serial_tx_idle(&p.port));
    WITH_DRIVER(drv.queued = 0);
    WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_TX_IDLE) == 1u);
    PL_CHECK(pl_serial_tx_idle(&p.port));

    /* Driver queue empty, ring not empty because output is paused. */
    WITH_DRIVER(drv.queued = 1);
    PL_CHECK_EQ(pl_serial_write(&p.port, "b", 1u), 1);
    PL_CHECK_EQ(peer_read(&p, &got, 1u), 1);
    peer_write(&p, XOFF, 1u);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(pl_serial_write(&p.port, "c", 1u), 1);
    sleep_ms(QUIET_MS);
    WITH_DRIVER(drv.queued = 0);
    peer_write(&p, "x", 1u); /* wake the I/O thread */
    WAIT_FOR(pl_serial_rx_count(&p.port) == 1u);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(event_count(&p, PL_SERIAL_EVENT_TX_IDLE), 1);
    PL_CHECK(!pl_serial_tx_idle(&p.port));
    peer_write(&p, XON, 1u);
    PL_CHECK_EQ(peer_read(&p, &got, 1u), 1);
    PL_CHECK_EQ(got, 'c');
    WAIT_FOR(event_count(&p, PL_SERIAL_EVENT_TX_IDLE) == 2u);
    tear_down(&p);
}

static void *discard_thread(void *port)
{
    pl_serial_rx_discard(port);
    return NULL;
}

/*
 * Characters read from the driver but not yet committed to the ring are discarded. The I/O thread
 * is blocked between the two steps while another thread calls pl_serial_rx_discard().
 */
static void test_rx_discard_in_transit(void)
{
    static posix_port_t p;
    pthread_t           discarder;
    set_up_on_driver(&p);

    pl_serial_callback_set(&p.port, 0u, NULL, NULL); /* no line sampling */
    run(&p, &config_8n1);
    WITH_DRIVER(drv.hold = TIOCGICOUNT);
    peer_write(&p, "x", 1u);
    wait_until_held();
    PL_CHECK_EQ(pthread_create(&discarder, NULL, discard_thread, &p.port), 0);
    sleep_ms(QUIET_MS);
    WITH_DRIVER(drv.hold = 0u);
    PL_CHECK_EQ(pthread_join(discarder, NULL), 0);
    sleep_ms(QUIET_MS);
    PL_CHECK_EQ(pl_serial_rx_count(&p.port), 0);
    tear_down(&p);
}

/* Simultaneous errors in the application and the I/O thread. */
static void test_concurrent_errors(void)
{
    static posix_port_t p;
    uint32_t            got = 0u;
    set_up_on_driver(&p);

    run(&p, &config_8n1);
    WITH_DRIVER(drv.no_lines = true);
    (void)close(p.peer);
    p.peer = -1;
    for (int waited = 0; pl_serial_fault(&p.port) == PL_SERIAL_OK && waited < WAIT_MS; ++waited) {
        PL_CHECK_EQ(pl_serial_lines_get(&p.port, &got), PL_SERIAL_ERR_IO);
        sleep_ms(1);
    }
    PL_CHECK_EQ(pl_serial_fault(&p.port), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(pl_serial_lines_get(&p.port, &got), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(p.ctx.error, ENOTTY);
    tear_down(&p);
}

/* Driver features lost between open and start. */
static void test_start_failure(void)
{
    static posix_port_t p;
    set_up_on_driver(&p);

    PL_CHECK_EQ(pl_serial_configure(&p.port, &config_8n1), PL_SERIAL_OK);
    WITH_DRIVER(drv.no_counts = true);
    PL_CHECK_EQ(pl_serial_start(&p.port), PL_SERIAL_ERR_IO);
    WITH_DRIVER(drv.no_counts = false; drv.no_lines = true);
    PL_CHECK_EQ(pl_serial_start(&p.port), PL_SERIAL_ERR_IO);
    WITH_DRIVER(drv.no_lines = false);
    PL_CHECK_EQ(pl_serial_start(&p.port), PL_SERIAL_OK);
    tear_down(&p);
}

static void test_rs485_set(void)
{
    static posix_port_t p;
    pl_serial_rs485_t   r = {.enabled = true, .delay_before_us = 1000u, .delay_after_us = 2000u};
    set_up_on_driver(&p);

    PL_CHECK_EQ(pl_serial_rs485_set(&p.port, &r), PL_SERIAL_OK);
    PL_CHECK_EQ(drv.rs485.flags, SER_RS485_ENABLED | SER_RS485_RTS_ON_SEND);
    PL_CHECK_EQ(drv.rs485.delay_rts_before_send, 1);
    PL_CHECK_EQ(drv.rs485.delay_rts_after_send, 2);
    PL_CHECK_EQ(pl_serial_lines_set(&p.port, PL_SERIAL_LINE_RTS, 0u), PL_SERIAL_ERR_BUSY);

    r.active_low = true;
    r.receive_own = true;
    PL_CHECK_EQ(pl_serial_rs485_set(&p.port, &r), PL_SERIAL_OK);
    PL_CHECK_EQ(drv.rs485.flags,
                SER_RS485_ENABLED | SER_RS485_RTS_AFTER_SEND | SER_RS485_RX_DURING_TX);

    r.enabled = false;
    PL_CHECK_EQ(pl_serial_rs485_set(&p.port, &r), PL_SERIAL_OK);
    PL_CHECK_EQ(drv.rs485.flags, 0);
    PL_CHECK_EQ(pl_serial_lines_set(&p.port, PL_SERIAL_LINE_RTS, 0u), PL_SERIAL_OK);
    tear_down(&p);
}

static void test_rs485_unsupported(void)
{
    static const pl_serial_rs485_t good = {.enabled = true, .receive_own = true};
    static posix_port_t            p;
    pl_serial_rs485_t              r = good;
    set_up_on_driver(&p);

    /* Delays that are not whole milliseconds. */
    PL_CHECK_EQ(pl_serial_rs485_set(&p.port, &good), PL_SERIAL_OK);
    r.delay_before_us = 1500u;
    PL_CHECK_EQ(pl_serial_rs485_set(&p.port, &r), PL_SERIAL_ERR_UNSUPPORTED);
    PL_CHECK_EQ(drv.rs485.flags, 0);
    r = good;
    r.delay_after_us = 999u;
    PL_CHECK_EQ(pl_serial_rs485_set(&p.port, &r), PL_SERIAL_ERR_UNSUPPORTED);
    PL_CHECK_EQ(drv.rs485_enables, 1);

    /* Delays and flags modified by the driver. */
    r = good;
    r.delay_before_us = 101000u;
    PL_CHECK_EQ(pl_serial_rs485_set(&p.port, &r), PL_SERIAL_ERR_UNSUPPORTED);
    PL_CHECK_EQ(drv.rs485.flags, 0);
    r = good;
    r.delay_after_us = 101000u;
    PL_CHECK_EQ(pl_serial_rs485_set(&p.port, &r), PL_SERIAL_ERR_UNSUPPORTED);
    PL_CHECK_EQ(drv.rs485.flags, 0);
    drv.rs485_lost_flags = SER_RS485_RX_DURING_TX;
    PL_CHECK_EQ(pl_serial_rs485_set(&p.port, &good), PL_SERIAL_ERR_UNSUPPORTED);
    PL_CHECK_EQ(drv.rs485.flags, 0);
    drv.rs485_lost_flags = 0u;

    drv.no_rs485 = true;
    PL_CHECK_EQ(pl_serial_rs485_set(&p.port, &good), PL_SERIAL_ERR_IO);
    PL_CHECK_EQ(p.ctx.error, ENOTTY);
    tear_down(&p);
}

static void test_break(void)
{
    static posix_port_t p;
    set_up_on_driver(&p);

    run(&p, &config_8n1);
    PL_CHECK_EQ(pl_serial_break_set(&p.port, true), PL_SERIAL_OK);
    PL_CHECK(drv.break_active);
    PL_CHECK_EQ(pl_serial_break_set(&p.port, false), PL_SERIAL_OK);
    PL_CHECK(!drv.break_active);
    PL_CHECK_EQ(pl_serial_break_set(&p.port, true), PL_SERIAL_OK);
    pl_serial_stop(&p.port);
    PL_CHECK(!drv.break_active);
    tear_down(&p);
}

int main(void)
{
    test_caps();
    test_configure_frame_formats();
    test_lines_get_set();
    test_lines_event();
    test_lines_sampling_interval();
    test_lines_sampling_after_events();
    test_lines_loopback();
    test_error_counters();
    test_input_queue_limit();
    test_read_error();
    test_error_counted_before_data();
    test_tx_idle_driver_queue();
    test_rx_discard_in_transit();
    test_concurrent_errors();
    test_start_failure();
    test_rs485_set();
    test_rs485_unsupported();
    test_break();
    return PL_CHECK_RESULT();
}
