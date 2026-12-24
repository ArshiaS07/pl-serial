/**
 * @file  bench_protocol.h
 * @brief Control protocol between the hardware test bench and the firmware on the target.
 *
 * The host sends a request and the target answers with a report. Both are transmitted over the port
 * under test with the control configuration, 115200 baud 8N1. They consist of little-endian 32-bit
 * fields, begin with BENCH_MAGIC and end with a CRC-16/MODBUS of all preceding fields.
 *
 * BENCH_RUN: the target acknowledges the request, applies the requested configuration, performs the
 * data transfer and returns to the control configuration after BENCH_QUIET_MS without reception.
 * The host reads the result with BENCH_RESULT.
 *
 * Self-tests: executed by the target without participation of the host. The report is sent after
 * completion.
 */
#ifndef BENCH_PROTOCOL_H
#define BENCH_PROTOCOL_H

#include "pl_crc.h"
#include "pl_serial.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    BENCH_BAUD = 115200,   /* control configuration */
    BENCH_QUIET_MS = 250,  /* end of a run */
    BENCH_START_MS = 2000, /* end of a run without any reception */
    BENCH_RX_RING = 1024,  /* receive ring of the target */
    BENCH_RX_BUFFER = 256, /* DMA buffer of the target */
    BENCH_RESTARTS = 400,  /* restarts in a run with BENCH_RESTART */
    BENCH_VERSION = 8,     /* incremented with every change of the protocol */
};

#define BENCH_MAGIC 0x48434E42u /* "BNCH" */

typedef enum {
    BENCH_RUN,
    BENCH_RESULT,
    BENCH_TEST_CONFIG,   /* rejection of unsupported configurations */
    BENCH_TEST_QUIET,    /* no transmission caused by configuration, start and stop */
    BENCH_TEST_LOOPBACK, /* all frame formats, transmitter connected to receiver */
    BENCH_TEST_FULL,     /* receive ring full with 9 data bits */
    BENCH_TEST_POLL,     /* reception and overrun detection with interrupts disabled */
    BENCH_TEST_PREEMPT,  /* copy of the DMA buffer interrupted */
    BENCH_TEST_FLAGS,    /* time of events, flags cleared by a coinciding access */
    BENCH_TEST_DISCARD,  /* transmit discard */
    BENCH_TEST_RESTART,  /* stop during a transfer, release of the UART */
    BENCH_TEST_TX_IDLE,  /* time from the last stop bit to PL_SERIAL_EVENT_TX_IDLE */
    BENCH_TEST_LINES,    /* modem lines */
    BENCH_TEST_FLOW,     /* receive flow control by RTS */
    BENCH_TEST_RS485,    /* driver enable and receiver control */
    BENCH_TEST_FAULT,    /* fault detection and recovery */
    BENCH_TEST_DELAY,    /* transmission ends before pl_serial_write() returns */
    BENCH_TEST_CALLBACK, /* reading in the callback */
    BENCH_TEST_DISCARDS, /* two transmit discards in succession */
    BENCH_TEST_RANDOM,   /* random operations and interrupts */
    BENCH_TEST_CTS,      /* transmit flow control by CTS */
} bench_command_t;

/* Flags of BENCH_RUN. */
#define BENCH_ECHO     (1u << 0) /* transmit received characters */
#define BENCH_BIT8     (1u << 1) /* bit 8 of all received characters is 1 */
#define BENCH_TIME     (1u << 2) /* measure the delay of PL_SERIAL_EVENT_RX_IDLE */
#define BENCH_CALLBACK (1u << 3) /* read in the callback, excludes the flags above */
#define BENCH_RESTART  (1u << 4) /* with BENCH_CALLBACK: stop and start during the reception */

typedef struct {
    uint32_t magic;
    uint32_t command; /* bench_command_t */
    uint32_t flags;
    uint32_t baud;
    uint32_t data_bits;
    uint32_t parity;    /* pl_serial_parity_t */
    uint32_t stop_bits; /* pl_serial_stop_bits_t */
    uint32_t mask_us;   /* time with interrupts disabled in every pass of the main loop */
    uint32_t pause_ms;  /* time without reading after the first character */
    uint32_t crc;
} bench_request_t;

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint32_t command;
    uint32_t failed_line;              /* self-test: source line of the failure, 0 if passed */
    uint32_t status;                   /* pl_serial_status_t of the configuration, negated */
    uint32_t fault;                    /* port fault */
    uint32_t received;                 /* characters */
    uint32_t mismatches;               /* characters out of sequence */
    uint32_t restarts;                 /* BENCH_RESTART: number of restarts */
    uint32_t missed;                   /* BENCH_RESTART: characters missing after the restarts */
    uint32_t counts[PL_SERIAL_COUNTS]; /* error counters */
    uint32_t idle_events;              /* PL_SERIAL_EVENT_RX_IDLE */
    uint32_t error_events;             /* PL_SERIAL_EVENT_ERROR */
    uint32_t samples;                  /* time measurements, in cycles */
    uint32_t cycles_min;
    uint32_t cycles_max;
    uint32_t cycles_sum;
    uint32_t handler_max;      /* longest interrupt handler, in cycles */
    uint32_t handler_permille; /* share of the time spent in interrupt handlers */
    uint32_t clock_hz;
    uint32_t crc;
} bench_report_t;

/* Returns the CRC of a request or report of the given size. */
static inline uint32_t bench_crc(const void *frame, size_t size)
{
    return pl_crc_compute(&pl_crc_16_modbus, frame, size - sizeof(uint32_t));
}

/*
 * Test sequence: a counter modulo a prime below 2^data_bits. The period is not a divisor of the
 * buffer sizes, so the loss of a complete buffer is detected.
 */
static inline uint32_t bench_period(uint32_t data_bits)
{
    return data_bits == 7u ? 127u : data_bits == 9u ? 509u : 251u;
}

#endif /* BENCH_PROTOCOL_H */
