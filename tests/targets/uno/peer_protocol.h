/**
 * @file  peer_protocol.h
 * @brief Control protocol between the ATmega128A under test and the Arduino Uno as its peer.
 *
 * The device under test sends a request and the peer answers with a report, both over the port
 * under test with the control configuration, 38400 baud 8N1. All commands except PEER_RESULT and
 * PEER_LINES start a run: the peer acknowledges the request, applies the requested frame format,
 * performs the run and returns to the control configuration. The result is read with PEER_RESULT.
 *
 * Both devices are little-endian AVRs with the same structure layout. A frame ends with the two's
 * complement of the sum of all preceding bytes.
 */
#ifndef PEER_PROTOCOL_H
#define PEER_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#define PEER_BAUD 38400ul /* of the control configuration */

enum {
    PEER_MAGIC = 0xA5,
    PEER_START_MS = 20, /* acknowledgment to the first character of PEER_SEND and PEER_BREAK */
    PEER_QUIET_MS = 35, /* the peer ends a run after 33 ms without reception */
};

typedef enum {
    PEER_RESULT,  /* report of the last run */
    PEER_LINES,   /* set the outputs to lines, report the inputs in extra */
    PEER_ECHO,    /* return all received characters */
    PEER_SEND,    /* transmit count characters of the sequence */
    PEER_RECEIVE, /* check the received sequence */
    PEER_BREAK,   /* transmit count breaks of param microseconds */
    PEER_DRIVER,  /* measure the time of the driver enable relative to the received characters */
} peer_command_t;

/* Flags. */
#define PEER_FLOW                                                                                  \
    (1u << 0) /* ECHO, SEND: transmit only while RTS is asserted, param more after it
                                 is released. ECHO: release CTS when the buffer fills */
#define PEER_PARITY (1u << 1) /* SEND, 9 bits: bit 8 is the even parity, incorrect once per param */
#define PEER_STOP   (1u << 2) /* SEND, 9 bits: bit 8 is 1, 0 once per param */
#define PEER_PAUSE                                                                                 \
    (1u << 3)              /* RECEIVE: release CTS after param characters until the line is idle */
#define PEER_LOW (1u << 4) /* DRIVER: the driver enable is active low */

/* Lines, 1 = asserted (low level). The names are those of the device under test. */
#define PEER_LINE_CTS (1u << 0) /* output of the peer */
#define PEER_LINE_DSR (1u << 1) /* output */
#define PEER_LINE_DCD (1u << 2) /* output */
#define PEER_LINE_RI  (1u << 3) /* output */
#define PEER_LINE_RTS (1u << 4) /* input */
#define PEER_LINE_DTR (1u << 5) /* input */

typedef struct {
    uint8_t  magic;
    uint8_t  command; /* peer_command_t */
    uint8_t  flags;
    uint8_t  lines;
    uint8_t  frame;   /* UCSRnC */
    uint8_t  nine;    /* 9 data bits */
    uint16_t divider; /* UBRR + 1 at double speed and 16 MHz */
    uint16_t period;  /* the sequence is a counter modulo period */
    uint16_t count;
    uint16_t param;
    uint8_t  reserved;
    uint8_t  check;
} peer_request_t;

typedef struct {
    uint8_t  magic;
    uint8_t  command;
    uint16_t received;   /* characters */
    uint16_t mismatches; /* characters out of sequence */
    uint16_t framing;
    uint16_t parity;
    uint16_t overrun; /* includes a full buffer of the peer */
    uint16_t extra;   /* LINES: inputs. RECEIVE: characters after CTS was released. SEND, ECHO:
                         number of times RTS was found released */
    uint16_t lead;    /* DRIVER: enable to first start bit, in 0.5 us */
    uint16_t lag;     /* DRIVER: last stop bit to disable, in 0.5 us, signed */
    uint8_t  reserved;
    uint8_t  check;
} peer_report_t;

/* Returns the last byte of a frame of the given size. */
static inline uint8_t peer_check(const void *frame, size_t size)
{
    const uint8_t *bytes = (const uint8_t *)frame;
    uint8_t        sum = 0;

    for (size_t i = 0; i + 1u < size; ++i) {
        sum = (uint8_t)(sum + bytes[i]);
    }
    return (uint8_t)-sum;
}

#endif /* PEER_PROTOCOL_H */
