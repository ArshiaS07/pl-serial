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
 *   code generation   NVIC, "Call HAL handler" disabled for the interrupt of the UART
 *   project           Advanced Settings, Register Callback: UART enabled
 *
 * Usage: pass the resources to pl_serial_stm32_init(), then pass &pl_serial_stm32 and the context
 * to pl_serial_init(). Two calls are added to the generated project:
 *
 *   pl_serial_stm32_irq_handler()     in the interrupt handler of the UART
 *   pl_serial_stm32_exti_callback()   in HAL_GPIO_EXTI_Callback(), if modem inputs are connected
 *
 * Supported configurations:
 *
 *   baud rate      from 1/65535 to 1/16 of the UART clock, deviation at most 2.2%
 *   data bits      7 with parity, 8, 9 without parity
 *   parity         none, even, odd
 *   stop bits      1, 2
 *   flow control   RTS/CTS for the transmitter if CTS is enabled in the generated configuration;
 *                  RTS/CTS for the receiver if a pin is assigned to rts
 *
 * The limit of the deviation assumes a UART clock derived from a crystal. The internal oscillator
 * (HSI) can exceed the tolerance of the receiver on its own.
 *
 * Capabilities:
 *
 *   PL_SERIAL_CAP_ERRORS    parity errors are counted individually; framing and noise errors that
 *                           occur before the interrupt is served are counted as one; an overrun
 *                           count may represent more than one lost character; a break is counted as
 *                           PL_SERIAL_COUNT_FRAMING and read as 0
 *   PL_SERIAL_CAP_RX_IDLE   always reported
 *   PL_SERIAL_CAP_LINES     at least one modem line is connected
 *   PL_SERIAL_CAP_RS485     a driver enable pin is connected; delays are not supported
 *
 * Receive flow control: with n as the capacity of the DMA buffer in characters, RTS is released when
 * fewer than 1.5 n characters are free in the receive ring and asserted when 2 n are free. The peer
 * may transmit n/2 more characters after RTS has been released. The ring must hold at least 2 n
 * characters, otherwise pl_serial_start() returns PL_SERIAL_ERR_UNSUPPORTED. An application that
 * waits for k characters before it reads requires a ring of k + 2 n characters. RTS is released
 * while the port is stopped and after a fault.
 *
 * Transmit flow control: up to two characters remain in the UART while CTS is released. They are
 * transmitted when CTS is asserted, also after pl_serial_tx_discard() or pl_serial_stop().
 *
 * pl_serial_stop() ends both transfers. The UART remains initialized and the port can be started or
 * configured again at any time. To release the UART, stop the port and call HAL_UART_DeInit(). To
 * use the port again, call the generated initialization function and pl_serial_configure().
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
 * 256 bytes correspond to 1.39 ms at 921600 baud and to 11.1 ms at 115200 baud. Characters with 9
 * data bits, or with 8 data bits and parity, occupy two bytes, which halves these times.
 *
 * Modem lines are optional and active low. Outputs are configured as push-pull or open-drain
 * outputs, inputs as external interrupts on both edges. RTS is always a GPIO output, also if it is
 * used for flow control. CTS is not listed here if it is connected to the UART for flow control.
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
    bool                        flow_rx;   /**< The peer is paused by RTS. */
    uint8_t                     char_size; /**< Bytes per character. */
    pl_serial_parity_t          parity;
    uint8_t                     data_mask;   /**< Data bits of a character with parity. */
    uint8_t                     rx_width;    /**< Bytes per character in the receive buffer. */
    pl_serial_port_t           *port;        /**< NULL if stopped. */
    uint16_t                    rx_length;   /**< Receive buffer size in characters. */
    uint16_t                    rx_position; /**< Next character to be copied. */
    uint32_t                    rx_events;   /**< Events not reported yet. */
    bool                        notifying;   /**< The callback is being called. */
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
 * @brief Interrupt handler of the UART.
 *
 * Replaces HAL_UART_IRQHandler(), which aborts reception on every line error. If the latter is
 * called, the port enters the fault state. In projects generated by STM32CubeMX, disable "Call HAL
 * handler" for the interrupt and add the call:
 *
 * @code
 * void USART3_IRQHandler(void)
 * {
 *   pl_serial_stm32_irq_handler(&serial);
 * }
 * @endcode
 *
 * @param ctx  Initialized context.
 */
void pl_serial_stm32_irq_handler(pl_serial_stm32_t *ctx);

/**
 * @brief Reports an edge on a modem input. Interrupt context.
 *
 * Pins that are not modem inputs of the port are ignored, so that the function can be called for
 * every external interrupt.
 *
 * @param ctx  Initialized context.
 * @param pin  GPIO_PIN_ mask passed to HAL_GPIO_EXTI_Callback().
 */
void pl_serial_stm32_exti_callback(pl_serial_stm32_t *ctx, uint16_t pin);

#ifdef __cplusplus
}
#endif

#endif /* PL_SERIAL_STM32_H */
