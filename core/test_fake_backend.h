/**
 * @file  test_fake_backend.h
 * @brief Backend stub for the core tests.
 *
 * Records all calls and returns configurable results. No data is transferred; tests access the
 * rings of the port directly.
 */
#ifndef TEST_FAKE_BACKEND_H
#define TEST_FAKE_BACKEND_H

#include "pl_serial_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t           caps;             /* result of caps() */
    pl_serial_status_t configure_result; /* result of configure() */
    unsigned           configure_calls;
    pl_serial_config_t config;       /* last argument of configure() */
    pl_serial_status_t start_result; /* result of start() */
    uint32_t           start_events; /* reported before start() returns */
    unsigned           start_calls;
    unsigned           stop_calls;
    pl_serial_port_t  *port; /* argument of start() */
    unsigned           tx_starts;
    bool               in_flight; /* inverse result of tx_idle() */
    uint16_t           held[4];   /* characters committed by the next rx_poll() */
    size_t             held_bytes;
    uint32_t           lines_available; /* result of lines_available() */
    uint32_t           lines;           /* line levels */
    pl_serial_status_t lines_result;    /* result of lines_get() and lines_set() */
    unsigned           lines_set_calls;
    uint32_t           lines_mask;   /* last argument of lines_set() */
    pl_serial_status_t rs485_result; /* result of rs485_set() */
    unsigned           rs485_calls;
    pl_serial_rs485_t  rs485;        /* last argument of rs485_set() */
    pl_serial_status_t break_result; /* result of break_set() */
    unsigned           break_calls;
    bool               break_active;
    unsigned           rx_discards;
    unsigned           rx_consumed; /* calls of rx_consumed() */
    size_t             rx_left;     /* bytes in the receive ring at the last call */
    unsigned           tx_discards;
} fake_backend_t;

/** Function table with RTS as RS-485 driver enable. The context must be zero-initialized. */
extern const pl_serial_backend_t fake_backend;

#ifdef __cplusplus
}
#endif

#endif /* TEST_FAKE_BACKEND_H */
