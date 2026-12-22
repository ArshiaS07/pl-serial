/**
 * @file  pl_serial_stm32.h
 * @brief STM32 backend of pl_serial, based on the STM32Cube HAL with DMA in both directions.
 *
 * The UART, its pins, DMA streams and interrupts are initialized by code generated with
 * STM32CubeMX. Required settings:
 *
 *   UART              asynchronous mode, receive and transmit, global interrupt enabled
 *   receive stream    circular mode, FIFO disabled
 *   transmit stream   normal mode
 *   interrupts        UART, both DMA streams and the EXTI lines of the modem inputs with the same
 *                     preemption priority; SysTick with a higher priority than the application
 *   project           Advanced Settings, Register Callback: UART enabled
 *
 * Usage: pass the resources to pl_serial_stm32_init(), then pass &pl_serial_stm32 and the context
 * to pl_serial_init(). Call pl_serial_stm32_exti() from HAL_GPIO_EXTI_Callback() if modem inputs
 * are connected.
 *
 * Supported configurations:
 *
 *   baud rate      up to 1/16 of the UART clock, deviation at most 1.5%
 *   data bits      7 with parity, 8, 9 without parity
 *   parity         none, even, odd
 *   stop bits      1, 2
 *   flow control   RTS/CTS for the transmitter if CTS is enabled in the generated configuration;
 *                  none for the receiver
 *
 * Capabilities:
 *
 *   PL_SERIAL_CAP_ERRORS    a break is counted as PL_SERIAL_COUNT_FRAMING and read as 0; an overrun
 *                           count may represent more than one lost character
 *   PL_SERIAL_CAP_RX_IDLE   always reported
 *   PL_SERIAL_CAP_LINES     at least one modem line is connected
 *   PL_SERIAL_CAP_RS485     a driver enable pin is connected; delays are not supported
 *
 * The HAL aborts reception on every line error and the backend restarts it. If the restart takes
 * longer than one character, up to two characters after the affected one are lost, and
 * PL_SERIAL_EVENT_RX_IDLE may not be reported if the affected character is followed by an idle
 * line.
 *
 * Only the STM32F4 series is supported.
 */
#ifndef PL_SERIAL_STM32_H
#define PL_SERIAL_STM32_H

#include "pl_serial.h"

/* HAL header of the device series, for example "stm32f4xx_hal.h". */
#include PL_SERIAL_STM32_HAL_HEADER

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Number of modem lines. */
#define PL_SERIAL_STM32_LINES 6

/** @brief GPIO pin. */
typedef struct {
    GPIO_TypeDef *port; /**< NULL if not connected. */
    uint16_t      pin;  /**< GPIO_PIN_ mask. */
} pl_serial_stm32_pin_t;

/**
 * @brief Hardware resources of a port.
 *
 * The receive buffer is written by the DMA controller. It must be located in memory accessible to
 * it, which excludes CCM RAM, and aligned to uint16_t. The size is a multiple of 4, at most 65532
 * bytes. Half of the buffer must hold the characters received during the longest interrupt latency:
 * 256 bytes correspond to 1.39 ms at 921600 baud and to 11.1 ms at 115200 baud.
 *
 * Modem lines are optional and active low. Outputs are configured as push-pull or open-drain
 * outputs, inputs as external interrupts on both edges. A line connected to the UART itself for
 * hardware flow control is not listed here.
 */
typedef struct {
    UART_HandleTypeDef   *huart; /**< Initialized by the generated code. */
    uint8_t              *rx_buffer;
    size_t                rx_buffer_size;
    pl_serial_stm32_pin_t dtr;
    pl_serial_stm32_pin_t rts;
    pl_serial_stm32_pin_t cts;
    pl_serial_stm32_pin_t dsr;
    pl_serial_stm32_pin_t dcd;
    pl_serial_stm32_pin_t ri;
    pl_serial_stm32_pin_t de; /**< RS-485 driver enable, output. */
} pl_serial_stm32_hw_t;

/**
 * @brief Backend context. All fields except error are private.
 *
 * While the port is running, the fields from port to tx_aborting are accessed by the interrupt
 * handlers, and by the application only with interrupts disabled.
 */
typedef struct pl_serial_stm32_ctx {
    uint32_t                    error; /**< HAL_UART_ERROR_ bits of the last failed operation. */
    struct pl_serial_stm32_ctx *next;
    UART_HandleTypeDef         *huart;
    uint8_t                    *rx_buffer;
    size_t                      rx_buffer_size;
    pl_serial_stm32_pin_t       lines[PL_SERIAL_STM32_LINES]; /**< Indexed by line bit number. */
    pl_serial_stm32_pin_t       de;
    bool                        cts_connected; /**< CTS is connected to the UART. */
    pl_serial_rs485_t           rs485;
    uint8_t                     char_size;   /**< Bytes per character. */
    bool                        strip_bit7;  /**< 7 data bits: bit 7 holds the parity bit. */
    pl_serial_port_t           *port;        /**< NULL if stopped. */
    uint16_t                    rx_length;   /**< Receive buffer size in characters. */
    uint16_t                    rx_position; /**< Next character to be copied. */
    uint32_t                    rx_events;   /**< Events not reported yet. */
    bool                        rx_active;   /**< Characters received since the last idle line. */
    uint16_t                    tx_length;   /**< Characters of the current DMA transfer. */
    bool                        tx_active;   /**< Transmitter in use, up to the last stop bit. */
    bool                        tx_aborting; /**< Discard in progress. */
} pl_serial_stm32_t;

/** @brief Backend interface. The context type is pl_serial_stm32_t. */
extern const pl_serial_backend_t pl_serial_stm32;

/**
 * @brief Initializes a backend context.
 *
 * The UART must have been initialized by the generated code. The context must remain valid for the
 * lifetime of the program. A second call for the same UART replaces the previous context, whose
 * port must be stopped.
 *
 * @param[out] ctx  Backend context.
 * @param      hw   Hardware resources. The structure is copied.
 * @retval PL_SERIAL_OK               Context initialized.
 * @retval PL_SERIAL_ERR_UNSUPPORTED  A DMA stream is missing or not configured as required.
 */
pl_serial_status_t pl_serial_stm32_init(pl_serial_stm32_t *ctx, const pl_serial_stm32_hw_t *hw);

/**
 * @brief Reports an edge on a modem input. Interrupt context.
 *
 * Pins that are not modem inputs of the port are ignored, so that the function can be called for
 * every external interrupt.
 *
 * @param ctx  Initialized context.
 * @param pin  GPIO_PIN_ mask passed to HAL_GPIO_EXTI_Callback().
 */
void pl_serial_stm32_exti(pl_serial_stm32_t *ctx, uint16_t pin);

#ifdef __cplusplus
}
#endif

#endif /* PL_SERIAL_STM32_H */
