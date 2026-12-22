/**
 * @file  bench_target.h
 * @brief Test firmware for the hardware test bench.
 */
#ifndef BENCH_TARGET_H
#define BENCH_TARGET_H

/** Executes the requests of the host. Called from main() after initialization, does not return. */
void bench_target_run(void);

/** Measure the execution time of an interrupt handler. Called at its beginning and end. */
void bench_handler_enter(void);
void bench_handler_exit(void);

/** Interrupt handler of the UART. */
void bench_uart_irq_handler(void);

#endif /* BENCH_TARGET_H */
