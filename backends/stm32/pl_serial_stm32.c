/**
 * @file  pl_serial_stm32.c
 * @brief STM32 backend of pl_serial.
 *
 * Reception: the DMA controller writes continuously into a circular buffer. The half transfer,
 * transfer complete and idle line interrupts copy new characters into the receive ring. The
 * position of the DMA controller is derived from DMA_SxNDTR, which is decremented after the
 * character has been stored (RM0090 Rev 23 section 10.3.2).
 *
 * UART interrupts: HAL_UART_IRQHandler() aborts reception if it finds an error flag, although the
 * USART continues to receive. It is therefore replaced by pl_serial_stm32_irq_handler(). All
 * conditions are taken from a single read of the status register, because the next access to the
 * data register clears the flags.
 *
 * Parity: the parity error flag is not used, because it is also cleared by the next correct
 * character (measured on revision 2 of the STM32F407, contrary to RM0090 Rev 23 section 30.6.1) and
 * by a transmission (ES0182 section 2.11.2). An error would be missed if the interrupt is served
 * later than that. The received data include the parity bit, which is checked by the copy.
 *
 * Receive flow control: RTS of the UART only indicates a full data register, which the DMA controller
 * empties at once. RTS is therefore a GPIO output, switched by the free space of the receive ring.
 *
 * Transmission: the DMA controller reads contiguous blocks directly from the transmit ring. The HAL
 * reports completion after the last stop bit (TC flag, RM0090 Rev 23 section 30.6.1).
 *
 * The application accesses the transfer state with interrupts disabled. __disable_irq() and
 * __set_PRIMASK() act as compiler barriers.
 */
#include "pl_serial_stm32.h"
#include "pl_serial_backend.h"

#include <assert.h>

#if !defined(STM32F4)
#error "device series not supported"
#endif
#if USE_HAL_UART_REGISTER_CALLBACKS != 1
#error "USE_HAL_UART_REGISTER_CALLBACKS must be 1"
#endif

/*
 * Maximum deviation of the baud rate in per mille. The receiver tolerates at least 3.03% for both
 * ends of the line, with 9-bit frames and a fractional divider (RM0090 Rev 23 section 30.3.5,
 * Table 146). At least 0.8% remain for the peer and the clock.
 */
#define BAUD_ERROR_MAX_PERMILLE 22u

/* Baud rate divider with 16 times oversampling, in the format of USART_BRR (RM0090 Rev 23 sections
 * 30.3.4 and 30.6.3). */
#define BAUD_DIVIDER_MIN 16u
#define BAUD_DIVIDER_MAX 65535u

/* Maximum number of transfers of a DMA stream (DMA_SxNDTR, RM0090 Rev 23 section 10.5.6). */
#define DMA_LENGTH_MAX 65535u

/* Error flags of the status register, without the parity error. */
#define LINE_ERRORS (USART_SR_FE | USART_SR_NE | USART_SR_ORE)

/* Index of RTS in the array of modem lines. */
#define RTS_INDEX 1u
_Static_assert(PL_SERIAL_LINE_RTS == 1u << RTS_INDEX, "index of RTS");

/* Registered contexts. Modified by pl_serial_stm32_init() only. */
static pl_serial_stm32_t *contexts;

/** Disables interrupts. Returns the previous state for irq_restore(). */
static uint32_t irq_disable(void)
{
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

static void irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/** Returns the running context of a UART, or NULL. */
static pl_serial_stm32_t *find_running(const UART_HandleTypeDef *huart)
{
    pl_serial_stm32_t *ctx = contexts;

    while (ctx != NULL && ctx->huart != huart) {
        ctx = ctx->next;
    }
    return ctx != NULL && ctx->port != NULL ? ctx : NULL;
}

/** Enables or disables the RS-485 driver, and the receiver if it is off during transmission. */
static void rs485_drive(const pl_serial_stm32_t *ctx, bool on)
{
    if (!ctx->rs485.enabled) {
        return;
    }
    HAL_GPIO_WritePin(ctx->de.port, ctx->de.pin,
                      on != ctx->rs485.active_low ? GPIO_PIN_SET : GPIO_PIN_RESET);
    if (!ctx->rs485.receive_own) {
        if (on) {
            CLEAR_BIT(ctx->huart->Instance->CR1, USART_CR1_RE);
        } else {
            SET_BIT(ctx->huart->Instance->CR1, USART_CR1_RE);
        }
    }
}

/** Asserts or releases RTS if it is used for flow control. */
static void rts_drive(const pl_serial_stm32_t *ctx, bool on)
{
    if (ctx->flow_rx) {
        HAL_GPIO_WritePin(ctx->lines[RTS_INDEX].port, ctx->lines[RTS_INDEX].pin,
                          on ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }
}

/**
 * Pauses or resumes the peer according to the free space of the receive ring. Interrupt context, or
 * interrupts disabled.
 *
 * With n as the capacity of the DMA buffer, up to n characters can arrive between two calls: n/2 to
 * the next interrupt and n/2 during its maximum latency. If the peer is not paused with 1.5 n free,
 * at least n/2 remain at the next call for the characters that it transmits before it reacts.
 */
static void rts_update(const pl_serial_stm32_t *ctx)
{
    if (!ctx->flow_rx) {
        return;
    }
    const size_t space = pl_ringbuf_space(&ctx->port->rx) / ctx->char_size;
    const size_t n = ctx->rx_length;

    if (space < n + n / 2u || pl_serial_fault(ctx->port) != PL_SERIAL_OK) {
        rts_drive(ctx, false);
    } else if (space >= 2u * n) {
        rts_drive(ctx, true);
    }
}

/** Reports events. Interrupt context, or interrupts disabled. */
static void notify(pl_serial_stm32_t *ctx, uint32_t events)
{
    ctx->notifying = true;
    pl_serial_backend_notify(ctx->port, events);
    ctx->notifying = false;
}

/** Sets the fault state. Interrupt context, or interrupts disabled. */
static void fault(pl_serial_stm32_t *ctx)
{
    ctx->error = ctx->huart->ErrorCode;
    ctx->tx_active = false;
    rs485_drive(ctx, false);
    rts_drive(ctx, false);
    ctx->notifying = true;
    pl_serial_backend_fault(ctx->port);
    ctx->notifying = false;
}

/** Returns true if the number of set bits is odd. */
static bool odd_parity(uint32_t value)
{
    value ^= value >> 8;
    value ^= value >> 4;
    /* Bit n of the constant is the parity of the 4-bit value n. */
    return ((0x6996u >> (value & 0xFu)) & 1u) != 0u;
}

/**
 * Checks and removes the parity bit of received characters, which follows the data bits. The
 * characters are converted to bytes in place. Returns the number of parity errors.
 */
static uint16_t rx_check_parity(const pl_serial_stm32_t *ctx, uint8_t *chars, size_t count)
{
    const bool odd = ctx->parity == PL_SERIAL_PARITY_ODD;
    uint16_t   errors = 0u;

    for (size_t i = 0; i < count; ++i) {
        uint32_t value = chars[i * ctx->rx_width];

        if (ctx->rx_width == sizeof(uint16_t)) {
            value |= (uint32_t)chars[i * sizeof(uint16_t) + 1u] << 8; /* little-endian */
        }
        if (odd_parity(value) != odd) {
            ++errors;
        }
        chars[i] = (uint8_t)(value & ctx->data_mask);
    }
    return errors;
}

/** Copies a contiguous part of the receive buffer to the receive ring. */
static void rx_store(pl_serial_stm32_t *ctx, size_t first, size_t count)
{
    uint8_t     *src = &ctx->rx_buffer[first * ctx->rx_width];
    const size_t size = count * ctx->char_size;

    if (ctx->parity != PL_SERIAL_PARITY_NONE) {
        const uint16_t errors = rx_check_parity(ctx, src, count);

        if (errors != 0u) {
            pl_serial_backend_count(ctx->port, PL_SERIAL_COUNT_PARITY, errors);
            ctx->rx_events |= PL_SERIAL_EVENT_ERROR;
        }
    }
    const size_t stored = pl_ringbuf_write(&ctx->port->rx, src, size);

    ctx->rx_active = true;
    ctx->rx_events |= PL_SERIAL_EVENT_RX;
    if (stored != size) {
        pl_serial_backend_count(ctx->port, PL_SERIAL_COUNT_RX_FULL,
                                (uint16_t)((size - stored) / ctx->char_size));
        ctx->rx_events |= PL_SERIAL_EVENT_ERROR;
    }
}

/** Returns the index of the character written next by the DMA controller. */
static uint16_t rx_dma_position(const pl_serial_stm32_t *ctx)
{
    const uint32_t left = __HAL_DMA_GET_COUNTER(ctx->huart->hdmarx);

    /* The counter is reloaded with the buffer length when it reaches 0. */
    return left == 0u ? 0u : (uint16_t)(ctx->rx_length - left);
}

/** Copies all new characters to the receive ring. Interrupt context, or interrupts disabled. */
static void rx_copy(pl_serial_stm32_t *ctx)
{
    const uint16_t position = rx_dma_position(ctx);

    if (position < ctx->rx_position) {
        rx_store(ctx, ctx->rx_position, (size_t)ctx->rx_length - ctx->rx_position);
        ctx->rx_position = 0u;
    }
    if (position > ctx->rx_position) {
        rx_store(ctx, ctx->rx_position, (size_t)position - ctx->rx_position);
        ctx->rx_position = position;
    }
    rts_update(ctx);
}

/** Reports the collected receive events. Interrupt context. */
static void rx_notify(pl_serial_stm32_t *ctx)
{
    const uint32_t events = ctx->rx_events;

    ctx->rx_events = 0u;
    if (events != 0u) {
        notify(ctx, events);
    }
}

/** Starts reception at the beginning of the buffer. Returns false if rejected by the HAL. */
static bool rx_start(pl_serial_stm32_t *ctx)
{
    ctx->rx_position = 0u;
    /*
     * A peer that transmits before the start causes an overrun, because the data register is not
     * read. The HAL clears the flag as well, but an overrun between its reads of the status and the
     * data register leaves an interrupt pending without a flag, which would be counted as an error.
     * After this read, the next overrun is at least one character time away.
     */
    __HAL_UART_CLEAR_OREFLAG(ctx->huart);
    if (HAL_UARTEx_ReceiveToIdle_DMA(ctx->huart, ctx->rx_buffer, ctx->rx_length) != HAL_OK) {
        return false;
    }
    CLEAR_BIT(ctx->huart->Instance->CR1, USART_CR1_PEIE);
    return true;
}

/** Returns true if the half transfer event of the receive stream is pending. */
static bool half_pending(const DMA_HandleTypeDef *hdma)
{
    return __HAL_DMA_GET_FLAG(hdma, __HAL_DMA_GET_HT_FLAG_INDEX(hdma)) != 0u;
}

/** Returns true if the transfer complete event of the receive stream is pending. */
static bool complete_pending(const DMA_HandleTypeDef *hdma)
{
    return __HAL_DMA_GET_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma)) != 0u;
}

/** Counts characters overwritten by the DMA controller before they were copied. */
static void rx_overwritten(pl_serial_stm32_t *ctx)
{
    pl_serial_backend_count(ctx->port, PL_SERIAL_COUNT_OVERRUN, 1u);
    ctx->rx_events |= PL_SERIAL_EVENT_ERROR;
}

/** HAL callback: half transfer or transfer complete of the receive stream. */
static void on_rx_event(UART_HandleTypeDef *huart, uint16_t size)
{
    pl_serial_stm32_t *ctx = find_running(huart);

    (void)size; /* outdated if several interrupts are pending */
    if (ctx == NULL) {
        return;
    }
    rx_copy(ctx);
    /*
     * To overwrite a character that has not been copied, the DMA controller must pass both the half
     * and the end of the buffer after the previous copy. The HAL has cleared the flag of the
     * current event, so the flag of the other one is pending. It is checked after the copy, which
     * may have been interrupted by a handler of higher priority.
     */
    const bool half = HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT;

    if (half ? complete_pending(huart->hdmarx) : half_pending(huart->hdmarx)) {
        rx_overwritten(ctx);
    }
    rx_notify(ctx);
}

/**
 * Starts transmission of the next contiguous block. Returns false if the ring is empty or the
 * transfer is rejected by the HAL. Interrupt context, or interrupts disabled.
 */
static bool tx_dma_start(pl_serial_stm32_t *ctx)
{
    const uint8_t *src = NULL;
    const size_t   count = pl_ringbuf_peek(&ctx->port->tx, &src) / ctx->char_size;

    ctx->tx_length = (uint16_t)(count < DMA_LENGTH_MAX ? count : DMA_LENGTH_MAX);
    if (count == 0u) {
        return false;
    }
    if (HAL_UART_Transmit_DMA(ctx->huart, src, ctx->tx_length) != HAL_OK) {
        fault(ctx);
        return false;
    }
    return true;
}

/** Continues or ends transmission after a transfer. Interrupt context, or interrupts disabled. */
static void tx_next(pl_serial_stm32_t *ctx)
{
    if (!tx_dma_start(ctx) && pl_serial_fault(ctx->port) == PL_SERIAL_OK) {
        ctx->tx_active = false;
        rs485_drive(ctx, false);
        notify(ctx, PL_SERIAL_EVENT_TX_IDLE);
    }
}

/**
 * HAL callback: DMA error, for example a buffer that is not accessible to the DMA controller. Both
 * directions have been aborted by the HAL. Also registered for events that are only reported if
 * HAL_UART_IRQHandler() is called instead of pl_serial_stm32_irq_handler().
 */
static void on_error(UART_HandleTypeDef *huart)
{
    pl_serial_stm32_t *ctx = find_running(huart);

    if (ctx != NULL) {
        fault(ctx);
    }
}

/**
 * Reads the status register. Error flags and the idle flag are cleared by a subsequent read of the
 * data register (RM0090 Rev 23 section 30.6.1). If a character is waiting, the DMA controller does
 * this. Interrupts are disabled to keep the time between the two reads short, because the flag of an
 * error that occurs in between is cleared as well. No character is lost.
 */
static uint32_t uart_status(USART_TypeDef *uart)
{
    const uint32_t primask = irq_disable();
    const uint32_t status = uart->SR;

    if ((status & (LINE_ERRORS | USART_SR_IDLE)) != 0u && (status & USART_SR_RXNE) == 0u) {
        (void)uart->DR;
    }
    irq_restore(primask);
    return status;
}

/** Counts the line errors of a status. */
static void count_line_errors(pl_serial_stm32_t *ctx, uint32_t status)
{
    static const struct {
        uint32_t          flag;
        pl_serial_count_t kind;
    } kinds[] = {
        {USART_SR_NE, PL_SERIAL_COUNT_NOISE},
        {USART_SR_FE, PL_SERIAL_COUNT_FRAMING},
        {USART_SR_ORE, PL_SERIAL_COUNT_OVERRUN},
    };

    for (size_t i = 0; i < sizeof kinds / sizeof kinds[0]; ++i) {
        if ((status & kinds[i].flag) != 0u) {
            pl_serial_backend_count(ctx->port, kinds[i].kind, 1u);
            ctx->rx_events |= PL_SERIAL_EVENT_ERROR;
        }
    }
}

/** End of a transfer: the last stop bit has been transmitted. */
static void tx_complete(pl_serial_stm32_t *ctx)
{
    __HAL_UART_DISABLE_IT(ctx->huart, UART_IT_TC);
    ctx->huart->gState = HAL_UART_STATE_READY; /* as HAL_UART_IRQHandler() does */
    if (ctx->tx_active && !ctx->tx_aborting) {
        pl_ringbuf_consume(&ctx->port->tx, (size_t)ctx->tx_length * ctx->char_size);
        tx_next(ctx);
    }
}

void pl_serial_stm32_irq_handler(pl_serial_stm32_t *ctx)
{
    assert(ctx != NULL);

    if (ctx->port == NULL) {
        /* The port is being stopped. A condition that remains pending would block the program. */
        CLEAR_BIT(ctx->huart->Instance->CR1, USART_CR1_IDLEIE | USART_CR1_TCIE);
        CLEAR_BIT(ctx->huart->Instance->CR3, USART_CR3_EIE);
        return;
    }
    uint32_t   status = uart_status(ctx->huart->Instance);
    const bool complete =
        (status & USART_SR_TC) != 0u && __HAL_UART_GET_IT_SOURCE(ctx->huart, UART_IT_TC);

    if ((status & (LINE_ERRORS | USART_SR_IDLE)) == 0u && !complete && !ctx->tx_aborting) {
        /*
         * Interrupt without a cause: the flag of an error that occurred at the time of the last
         * read of the status register has been cleared by the DMA controller. The type of the error
         * is unknown and assumed to be the most frequent one.
         */
        status |= USART_SR_FE;
    }
    count_line_errors(ctx, status);
    if ((status & (LINE_ERRORS | USART_SR_IDLE)) != 0u) {
        rx_copy(ctx);
        if ((status & USART_SR_IDLE) != 0u && ctx->rx_active) {
            ctx->rx_active = false;
            ctx->rx_events |= PL_SERIAL_EVENT_RX_IDLE;
        }
        rx_notify(ctx);
    }
    if (complete) {
        tx_complete(ctx);
    }
}

/** Returns the clock of a UART (RM0090 Rev 23 section 30.3.4). */
static uint32_t uart_clock(const UART_HandleTypeDef *huart)
{
    bool apb2 = huart->Instance == USART1;

#if defined(USART6)
    apb2 = apb2 || huart->Instance == USART6;
#endif
    return apb2 ? HAL_RCC_GetPCLK2Freq() : HAL_RCC_GetPCLK1Freq();
}

/**
 * Returns the divider with the smallest deviation from the baud rate, in the format of USART_BRR, or
 * 0 if the deviation is not permitted.
 */
static uint32_t baud_divider(uint32_t clock, uint32_t baud)
{
    const uint32_t divider = (uint32_t)(((uint64_t)clock + baud / 2u) / baud);

    if (divider < BAUD_DIVIDER_MIN || divider > BAUD_DIVIDER_MAX) {
        return 0u;
    }
    const uint32_t actual = clock / divider;
    const uint32_t deviation = actual > baud ? actual - baud : baud - actual;
    const bool permitted = (uint64_t)deviation * 1000u <= (uint64_t)baud * BAUD_ERROR_MAX_PERMILLE;

    return permitted ? divider : 0u;
}

/** Returns true if the flow control is supported with the connected lines. */
static bool flow_supported(const pl_serial_stm32_t *ctx, const pl_serial_config_t *config)
{
    const bool rts_connected = ctx->lines[RTS_INDEX].port != NULL;

    return (config->flow_rx == PL_SERIAL_FLOW_NONE ||
            (config->flow_rx == PL_SERIAL_FLOW_RTS_CTS && rts_connected)) &&
           (config->flow_tx == PL_SERIAL_FLOW_NONE ||
            (config->flow_tx == PL_SERIAL_FLOW_RTS_CTS && ctx->cts_connected));
}

/** Sets the transfer width of a DMA stream. */
static bool dma_width_set(DMA_HandleTypeDef *hdma, bool half_word)
{
    hdma->Init.PeriphDataAlignment = half_word ? DMA_PDATAALIGN_HALFWORD : DMA_PDATAALIGN_BYTE;
    hdma->Init.MemDataAlignment = half_word ? DMA_MDATAALIGN_HALFWORD : DMA_MDATAALIGN_BYTE;
    return HAL_DMA_Init(hdma) == HAL_OK;
}

static pl_serial_status_t stm32_configure(void *ctx_, const pl_serial_config_t *config)
{
    pl_serial_stm32_t  *ctx = ctx_;
    UART_HandleTypeDef *huart = ctx->huart;
    const bool          parity = config->parity != PL_SERIAL_PARITY_NONE;
    /* The frame length includes the parity bit (M bit, RM0090 Rev 23 section 30.6.4). */
    const uint32_t frame_bits = config->data_bits + (parity ? 1u : 0u);
    const uint32_t divider = baud_divider(uart_clock(huart), config->baud);

    /* 0.5 and 1.5 stop bits are reserved for smartcard mode (RM0090 Rev 23 section 30.3.2). */
    if ((frame_bits != 8u && frame_bits != 9u) || config->parity == PL_SERIAL_PARITY_MARK ||
        config->parity == PL_SERIAL_PARITY_SPACE || config->stop_bits == PL_SERIAL_STOP_BITS_0_5 ||
        config->stop_bits == PL_SERIAL_STOP_BITS_1_5 || !flow_supported(ctx, config) ||
        divider == 0u) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    huart->Init.BaudRate = config->baud;
    huart->Init.WordLength = frame_bits == 9u ? UART_WORDLENGTH_9B : UART_WORDLENGTH_8B;
    huart->Init.StopBits =
        config->stop_bits == PL_SERIAL_STOP_BITS_2 ? UART_STOPBITS_2 : UART_STOPBITS_1;
    huart->Init.Parity = !parity                                   ? UART_PARITY_NONE
                         : config->parity == PL_SERIAL_PARITY_EVEN ? UART_PARITY_EVEN
                                                                   : UART_PARITY_ODD;
    huart->Init.Mode = UART_MODE_TX_RX;
    huart->Init.HwFlowCtl =
        config->flow_tx == PL_SERIAL_FLOW_RTS_CTS ? UART_HWCONTROL_CTS : UART_HWCONTROL_NONE;
    huart->Init.OverSampling = UART_OVERSAMPLING_16;

    const bool wide = config->data_bits == 9u;
    const bool rx_wide = frame_bits == 9u; /* includes the parity bit */

    if (HAL_UART_Init(huart) != HAL_OK || !dma_width_set(huart->hdmarx, rx_wide) ||
        !dma_width_set(huart->hdmatx, wide)) {
        ctx->error = huart->ErrorCode;
        return PL_SERIAL_ERR_IO;
    }
    /* The HAL truncates before rounding and may select a divider with a larger deviation. */
    huart->Instance->BRR = divider;
    ctx->char_size = wide ? sizeof(uint16_t) : sizeof(uint8_t);
    ctx->parity = config->parity;
    ctx->data_mask = config->data_bits == 7u ? 0x7Fu : 0xFFu;
    ctx->rx_width = rx_wide ? sizeof(uint16_t) : sizeof(uint8_t);
    ctx->rx_length = (uint16_t)(ctx->rx_buffer_size / ctx->rx_width);
    ctx->flow_rx = config->flow_rx == PL_SERIAL_FLOW_RTS_CTS;
    rts_drive(ctx, false);
    return PL_SERIAL_OK;
}

static pl_serial_status_t stm32_start(void *ctx_, pl_serial_port_t *port)
{
    pl_serial_stm32_t  *ctx = ctx_;
    UART_HandleTypeDef *huart = ctx->huart;

    /* In a smaller ring, RTS would remain released. */
    if (ctx->flow_rx && pl_ringbuf_capacity(&port->rx) / ctx->char_size < 2u * ctx->rx_length) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    /* Registered at every start: HAL_UART_DeInit() and HAL_UART_Init() restore the defaults. */
    if (HAL_UART_RegisterRxEventCallback(huart, on_rx_event) != HAL_OK ||
        HAL_UART_RegisterCallback(huart, HAL_UART_TX_COMPLETE_CB_ID, on_error) != HAL_OK ||
        HAL_UART_RegisterCallback(huart, HAL_UART_ERROR_CB_ID, on_error) != HAL_OK) {
        ctx->error = huart->ErrorCode;
        return PL_SERIAL_ERR_IO;
    }
    const uint32_t primask = irq_disable();

    ctx->port = port;
    ctx->rx_events = 0u;
    ctx->rx_active = false;
    ctx->tx_length = 0u;
    ctx->tx_active = false;
    ctx->tx_aborting = false;
    const bool started = rx_start(ctx);

    if (started) {
        rts_update(ctx);
    } else {
        ctx->error = huart->ErrorCode;
        ctx->port = NULL;
    }
    irq_restore(primask);
    return started ? PL_SERIAL_OK : PL_SERIAL_ERR_IO;
}

static void stm32_stop(void *ctx_)
{
    pl_serial_stm32_t *ctx = ctx_;
    const uint32_t     primask = irq_disable();

    /* Characters that have not caused an interrupt yet remain readable. */
    rx_copy(ctx);
    if (half_pending(ctx->huart->hdmarx) && complete_pending(ctx->huart->hdmarx)) {
        rx_overwritten(ctx);
    }
    rts_drive(ctx, false);
    ctx->port = NULL; /* disables the handlers, which could restart a transfer */
    irq_restore(primask);
    /* Interrupts are enabled: the HAL waits for the DMA streams with a timeout based on SysTick. */
    (void)HAL_UART_Abort(ctx->huart);
    rs485_drive(ctx, false);
}

static uint32_t stm32_lines_available(void *ctx_)
{
    const pl_serial_stm32_t *ctx = ctx_;
    uint32_t                 lines = 0u;

    for (uint32_t i = 0; i < PL_SERIAL_STM32_LINES; ++i) {
        if (ctx->lines[i].port != NULL) {
            lines |= 1u << i;
        }
    }
    return lines;
}

static uint32_t stm32_caps(void *ctx_)
{
    const pl_serial_stm32_t *ctx = ctx_;

    return PL_SERIAL_CAP_ERRORS | PL_SERIAL_CAP_RX_IDLE |
           (stm32_lines_available(ctx_) != 0u ? PL_SERIAL_CAP_LINES : 0u) |
           (ctx->de.port != NULL ? PL_SERIAL_CAP_RS485 : 0u);
}

static void stm32_tx_start(void *ctx_)
{
    pl_serial_stm32_t *ctx = ctx_;
    const uint32_t     primask = irq_disable();

    /*
     * Since the core has accepted the characters, a fault may have occurred, or the interrupt
     * handler may have transmitted them at the end of the previous transfer.
     */
    if (!ctx->tx_active && pl_ringbuf_count(&ctx->port->tx) != 0u &&
        pl_serial_fault(ctx->port) == PL_SERIAL_OK) {
        ctx->tx_active = true;
        rs485_drive(ctx, true);
        (void)tx_dma_start(ctx);
    }
    irq_restore(primask);
}

static bool stm32_tx_idle(void *ctx_)
{
    const pl_serial_stm32_t *ctx = ctx_;
    const uint32_t           primask = irq_disable();
    const bool               idle = !ctx->tx_active;

    irq_restore(primask);
    return idle;
}

static void stm32_rx_poll(void *ctx_)
{
    pl_serial_stm32_t *ctx = ctx_;
    const uint32_t     primask = irq_disable();

    /*
     * The events are reported by the interrupt that follows every reception. This includes the
     * characters received during the callback, for which the ring must not change.
     */
    if (!ctx->notifying) {
        rx_copy(ctx);
    }
    irq_restore(primask);
}

static void stm32_rx_consumed(void *ctx_)
{
    const pl_serial_stm32_t *ctx = ctx_;
    const uint32_t           primask = irq_disable();

    rts_update(ctx);
    irq_restore(primask);
}

static void stm32_tx_discard(void *ctx_)
{
    pl_serial_stm32_t *ctx = ctx_;
    uint32_t           primask = irq_disable();

    ctx->tx_aborting = ctx->tx_active;
    irq_restore(primask);
    if (ctx->tx_aborting) {
        /* Interrupts are enabled, see stm32_stop(). */
        (void)HAL_UART_AbortTransmit(ctx->huart);
    }
    primask = irq_disable();
    pl_serial_backend_tx_clear(ctx->port);
    if (ctx->tx_aborting) {
        /* A length of 0: an earlier discard waits for the end of the last character. */
        const bool sent =
            ctx->tx_length == 0u || __HAL_DMA_GET_COUNTER(ctx->huart->hdmatx) != ctx->tx_length;

        ctx->tx_aborting = false;
        ctx->tx_length = 0u;
        if (sent) {
            /* The UART still transmits up to two characters. TC reports the end of the last one. */
            __HAL_UART_ENABLE_IT(ctx->huart, UART_IT_TC);
        } else {
            tx_next(ctx); /* nothing transmitted, TC would not be set */
        }
    }
    irq_restore(primask);
}

static pl_serial_status_t stm32_lines_get(void *ctx_, uint32_t *lines)
{
    const pl_serial_stm32_t *ctx = ctx_;

    *lines = 0u;
    for (uint32_t i = 0; i < PL_SERIAL_STM32_LINES; ++i) {
        const pl_serial_stm32_pin_t *line = &ctx->lines[i];

        if (line->port != NULL && HAL_GPIO_ReadPin(line->port, line->pin) == GPIO_PIN_RESET) {
            *lines |= 1u << i;
        }
    }
    return PL_SERIAL_OK;
}

static pl_serial_status_t stm32_lines_set(void *ctx_, uint32_t mask, uint32_t values)
{
    const pl_serial_stm32_t *ctx = ctx_;

    for (uint32_t i = 0; i < PL_SERIAL_STM32_LINES; ++i) {
        if ((mask & (1u << i)) != 0u) {
            HAL_GPIO_WritePin(ctx->lines[i].port, ctx->lines[i].pin,
                              (values & (1u << i)) != 0u ? GPIO_PIN_RESET : GPIO_PIN_SET);
        }
    }
    return PL_SERIAL_OK;
}

static pl_serial_status_t stm32_rs485_set(void *ctx_, const pl_serial_rs485_t *rs485)
{
    pl_serial_stm32_t *ctx = ctx_;

    ctx->rs485.enabled = false;
    if (rs485->enabled && (rs485->delay_before_us != 0u || rs485->delay_after_us != 0u)) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    ctx->rs485 = *rs485;
    rs485_drive(ctx, false);
    return PL_SERIAL_OK;
}

const pl_serial_backend_t pl_serial_stm32 = {
    .caps = stm32_caps,
    .configure = stm32_configure,
    .start = stm32_start,
    .stop = stm32_stop,
    .tx_start = stm32_tx_start,
    .tx_idle = stm32_tx_idle,
    .rx_poll = stm32_rx_poll,
    .rx_consumed = stm32_rx_consumed,
    .tx_discard = stm32_tx_discard,
    .lines_available = stm32_lines_available,
    .lines_get = stm32_lines_get,
    .lines_set = stm32_lines_set,
    .rs485_set = stm32_rs485_set,
};

/** Returns true if the DMA streams are configured as required by the backend. */
static bool dma_supported(const UART_HandleTypeDef *huart)
{
    return huart->hdmarx != NULL && huart->hdmatx != NULL &&
           huart->hdmarx->Init.Mode == DMA_CIRCULAR &&
           huart->hdmarx->Init.FIFOMode == DMA_FIFOMODE_DISABLE &&
           huart->hdmatx->Init.Mode == DMA_NORMAL;
}

/** Removes a context and all contexts of a UART from the list. */
static void unregister(const pl_serial_stm32_t *ctx, const UART_HandleTypeDef *huart)
{
    const uint32_t      primask = irq_disable();
    pl_serial_stm32_t **link = &contexts;

    while (*link != NULL) {
        if (*link == ctx || (*link)->huart == huart) {
            *link = (*link)->next;
        } else {
            link = &(*link)->next;
        }
    }
    irq_restore(primask);
}

pl_serial_status_t pl_serial_stm32_init(pl_serial_stm32_t *ctx, const pl_serial_stm32_hw_t *hw)
{
    assert(ctx != NULL);
    assert(hw != NULL);
    assert(hw->huart != NULL);
    assert(hw->rx_buffer != NULL);
    assert(hw->rx_buffer_size >= 4u && hw->rx_buffer_size <= DMA_LENGTH_MAX);
    assert(hw->rx_buffer_size % 4u == 0u);
    assert((uintptr_t)hw->rx_buffer % _Alignof(uint16_t) == 0u);

    if (!dma_supported(hw->huart)) {
        return PL_SERIAL_ERR_UNSUPPORTED;
    }
    unregister(ctx, hw->huart);
    *ctx = (pl_serial_stm32_t){
        .huart = hw->huart,
        .rx_buffer = hw->rx_buffer,
        .rx_buffer_size = hw->rx_buffer_size,
        .lines = {hw->dtr, hw->rts, hw->cts, hw->dsr, hw->dcd, hw->ri},
        .de = hw->de,
        .cts_connected = (hw->huart->Init.HwFlowCtl & UART_HWCONTROL_CTS) != 0u,
    };
    const uint32_t primask = irq_disable();

    ctx->next = contexts;
    contexts = ctx;
    irq_restore(primask);
    return PL_SERIAL_OK;
}

void pl_serial_stm32_exti_callback(pl_serial_stm32_t *ctx, uint16_t pin)
{
    assert(ctx != NULL);

    for (uint32_t i = 0; i < PL_SERIAL_STM32_LINES; ++i) {
        const bool input = ((1u << i) & PL_SERIAL_LINE_OUTPUTS) == 0u;

        if (input && ctx->lines[i].port != NULL && (ctx->lines[i].pin & pin) != 0u &&
            ctx->port != NULL) {
            notify(ctx, PL_SERIAL_EVENT_LINES);
        }
    }
}
