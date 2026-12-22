/**
 * @file  pl_serial_stm32.c
 * @brief STM32 backend of pl_serial.
 *
 * Reception: the DMA controller writes continuously into a circular buffer. The half transfer,
 * transfer complete and idle line interrupts copy new characters into the receive ring. The
 * position of the DMA controller is derived from DMA_SxNDTR, which is decremented after the
 * character has been stored (RM0090 Rev 23 section 10.3.2). The HAL aborts reception on every line
 * error; reception is restarted by the error callback.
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
 * Maximum deviation of the baud rate in per mille. The receiver tolerates 3.03% for both ends of
 * the line with 9-bit frames and a fractional divider (RM0090 Rev 23 section 30.3.5, Table 146).
 * Half of it is reserved for the peer.
 */
#define BAUD_ERROR_MAX_PERMILLE 15u

/* Minimum baud rate divider with 16 times oversampling (RM0090 Rev 23 section 30.3.4). */
#define BAUD_DIVIDER_MIN 16u

/* Maximum number of transfers of a DMA stream (DMA_SxNDTR, RM0090 Rev 23 section 10.5.6). */
#define DMA_LENGTH_MAX 65535u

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

/** Sets the fault state. Interrupt context, or interrupts disabled. */
static void fault(pl_serial_stm32_t *ctx)
{
    ctx->error = ctx->huart->ErrorCode;
    ctx->tx_active = false;
    rs485_drive(ctx, false);
    pl_serial_backend_fault(ctx->port);
}

/** Copies a contiguous part of the receive buffer to the receive ring. */
static void rx_store(pl_serial_stm32_t *ctx, size_t first, size_t count)
{
    uint8_t     *src = &ctx->rx_buffer[first * ctx->char_size];
    const size_t size = count * ctx->char_size;

    if (ctx->strip_bit7) {
        for (size_t i = 0; i < size; ++i) {
            src[i] &= 0x7Fu;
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
}

/** Reports the collected receive events. Interrupt context. */
static void rx_notify(pl_serial_stm32_t *ctx)
{
    const uint32_t events = ctx->rx_events;

    ctx->rx_events = 0u;
    if (events != 0u) {
        pl_serial_backend_notify(ctx->port, events);
    }
}

/** Starts reception at the beginning of the buffer. Returns false if rejected by the HAL. */
static bool rx_start(pl_serial_stm32_t *ctx)
{
    ctx->rx_position = 0u;
    return HAL_UARTEx_ReceiveToIdle_DMA(ctx->huart, ctx->rx_buffer, ctx->rx_length) == HAL_OK;
}

/**
 * Returns true if an event of the receive stream is served at least half a buffer late, in which
 * case characters may have been overwritten. The other event is then pending as well: the HAL
 * clears the flag of the current event before the callback.
 */
static bool rx_late(const DMA_HandleTypeDef *hdma, HAL_UART_RxEventTypeTypeDef type)
{
    if (type == HAL_UART_RXEVENT_HT) {
        return __HAL_DMA_GET_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma)) != 0u;
    }
    if (type == HAL_UART_RXEVENT_TC) {
        return __HAL_DMA_GET_FLAG(hdma, __HAL_DMA_GET_HT_FLAG_INDEX(hdma)) != 0u;
    }
    return false;
}

/** HAL callback: half transfer, transfer complete or idle line. */
static void on_rx_event(UART_HandleTypeDef *huart, uint16_t size)
{
    pl_serial_stm32_t *ctx = find_running(huart);

    (void)size; /* outdated if several interrupts are pending */
    if (ctx == NULL) {
        return;
    }
    const HAL_UART_RxEventTypeTypeDef type = HAL_UARTEx_GetRxEventType(huart);

    if (rx_late(huart->hdmarx, type)) {
        pl_serial_backend_count(ctx->port, PL_SERIAL_COUNT_OVERRUN, 1u);
        ctx->rx_events |= PL_SERIAL_EVENT_ERROR;
    }
    rx_copy(ctx);
    if (type == HAL_UART_RXEVENT_IDLE && ctx->rx_active) {
        ctx->rx_active = false;
        ctx->rx_events |= PL_SERIAL_EVENT_RX_IDLE;
    }
    rx_notify(ctx);
}

/**
 * Starts transmission of the next contiguous block. Returns false if the ring is empty or the
 * transfer is rejected by the HAL. Interrupt context, or interrupts disabled.
 */
static bool tx_start(pl_serial_stm32_t *ctx)
{
    const uint8_t *src = NULL;
    const size_t   count = pl_ringbuf_peek(&ctx->port->tx, &src) / ctx->char_size;

    ctx->tx_length = (uint16_t)(count < DMA_LENGTH_MAX ? count : DMA_LENGTH_MAX);
    if (count == 0u) {
        return false;
    }
    /* HAL_UART_Transmit_DMA() clears ErrorCode, which may hold a receive error not reported yet. */
    const uint32_t          rx_errors = ctx->huart->ErrorCode;
    const HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(ctx->huart, src, ctx->tx_length);

    ctx->huart->ErrorCode |= rx_errors;
    if (status != HAL_OK) {
        fault(ctx);
        return false;
    }
    return true;
}

/** Continues or ends transmission after a transfer. Interrupt context, or interrupts disabled. */
static void tx_next(pl_serial_stm32_t *ctx)
{
    if (!tx_start(ctx) && pl_serial_fault(ctx->port) == PL_SERIAL_OK) {
        ctx->tx_active = false;
        rs485_drive(ctx, false);
        pl_serial_backend_notify(ctx->port, PL_SERIAL_EVENT_TX_IDLE);
    }
}

/** HAL callback: last stop bit of a transfer transmitted. */
static void on_tx_complete(UART_HandleTypeDef *huart)
{
    pl_serial_stm32_t *ctx = find_running(huart);

    if (ctx != NULL && ctx->tx_active && !ctx->tx_aborting) {
        pl_ringbuf_consume(&ctx->port->tx, (size_t)ctx->tx_length * ctx->char_size);
        tx_next(ctx);
    }
}

/** HAL callback: line error, reception aborted; or DMA error, both directions aborted. */
static void on_error(UART_HandleTypeDef *huart)
{
    static const struct {
        uint32_t          code;
        pl_serial_count_t kind;
    } kinds[] = {
        {HAL_UART_ERROR_PE, PL_SERIAL_COUNT_PARITY},
        {HAL_UART_ERROR_NE, PL_SERIAL_COUNT_NOISE},
        {HAL_UART_ERROR_FE, PL_SERIAL_COUNT_FRAMING},
        {HAL_UART_ERROR_ORE, PL_SERIAL_COUNT_OVERRUN},
    };
    pl_serial_stm32_t *ctx = find_running(huart);

    if (ctx == NULL) {
        return;
    }
    if ((huart->ErrorCode & HAL_UART_ERROR_DMA) != 0u) {
        fault(ctx); /* buffer not accessible to the DMA controller */
        return;
    }
    for (size_t i = 0; i < sizeof kinds / sizeof kinds[0]; ++i) {
        if ((huart->ErrorCode & kinds[i].code) != 0u) {
            pl_serial_backend_count(ctx->port, kinds[i].kind, 1u);
        }
    }
    rx_copy(ctx);
    /* A character received since the abort is discarded by the HAL when reception is restarted. */
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_RXNE)) {
        pl_serial_backend_count(ctx->port, PL_SERIAL_COUNT_OVERRUN, 1u);
    }
    /* The same applies to an idle line detected since the abort. */
    if (ctx->rx_active && __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE)) {
        ctx->rx_active = false;
        ctx->rx_events |= PL_SERIAL_EVENT_RX_IDLE;
    }
    ctx->rx_events |= PL_SERIAL_EVENT_ERROR;
    if (!rx_start(ctx)) {
        fault(ctx);
    }
    rx_notify(ctx);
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

/** Returns true if the baud rate can be generated within the permitted deviation. */
static bool baud_supported(uint32_t clock, uint32_t baud)
{
    const uint32_t divider = (uint32_t)(((uint64_t)clock + baud / 2u) / baud);

    if (divider < BAUD_DIVIDER_MIN) {
        return false;
    }
    const uint32_t actual = clock / divider;
    const uint32_t deviation = actual > baud ? actual - baud : baud - actual;

    return (uint64_t)deviation * 1000u <= (uint64_t)baud * BAUD_ERROR_MAX_PERMILLE;
}

/**
 * Returns true if the flow control is supported. RTS indicates a full data register, not a full
 * receive ring. The DMA controller always empties the data register, so RTS cannot be used.
 */
static bool flow_supported(const pl_serial_stm32_t *ctx, const pl_serial_config_t *config)
{
    return config->flow_rx == PL_SERIAL_FLOW_NONE &&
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

    /* 0.5 and 1.5 stop bits are reserved for smartcard mode (RM0090 Rev 23 section 30.3.2). */
    if ((frame_bits != 8u && frame_bits != 9u) || config->parity == PL_SERIAL_PARITY_MARK ||
        config->parity == PL_SERIAL_PARITY_SPACE || config->stop_bits == PL_SERIAL_STOP_BITS_0_5 ||
        config->stop_bits == PL_SERIAL_STOP_BITS_1_5 || !flow_supported(ctx, config) ||
        !baud_supported(uart_clock(huart), config->baud)) {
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

    if (HAL_UART_Init(huart) != HAL_OK || !dma_width_set(huart->hdmarx, wide) ||
        !dma_width_set(huart->hdmatx, wide)) {
        ctx->error = huart->ErrorCode;
        return PL_SERIAL_ERR_IO;
    }
    ctx->char_size = wide ? sizeof(uint16_t) : sizeof(uint8_t);
    ctx->strip_bit7 = config->data_bits == 7u;
    ctx->rx_length = (uint16_t)(ctx->rx_buffer_size / ctx->char_size);
    return PL_SERIAL_OK;
}

static pl_serial_status_t stm32_start(void *ctx_, pl_serial_port_t *port)
{
    pl_serial_stm32_t  *ctx = ctx_;
    UART_HandleTypeDef *huart = ctx->huart;

    /* Registered at every start: HAL_UART_DeInit() and HAL_UART_Init() restore the defaults. */
    if (HAL_UART_RegisterRxEventCallback(huart, on_rx_event) != HAL_OK ||
        HAL_UART_RegisterCallback(huart, HAL_UART_TX_COMPLETE_CB_ID, on_tx_complete) != HAL_OK ||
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

    if (!started) {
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

    ctx->port = NULL; /* disables the callbacks, which could restart a transfer */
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

static void stm32_tx_kick(void *ctx_)
{
    pl_serial_stm32_t *ctx = ctx_;
    const uint32_t     primask = irq_disable();

    if (!ctx->tx_active && pl_serial_fault(ctx->port) == PL_SERIAL_OK) {
        ctx->tx_active = true;
        rs485_drive(ctx, true);
        (void)tx_start(ctx);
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

    /* The events are reported by the interrupt that follows every reception. */
    rx_copy(ctx);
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
    pl_serial_backend_tx_drop(ctx->port);
    if (ctx->tx_aborting) {
        const bool sent = __HAL_DMA_GET_COUNTER(ctx->huart->hdmatx) != ctx->tx_length;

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
    .tx_kick = stm32_tx_kick,
    .tx_idle = stm32_tx_idle,
    .rx_poll = stm32_rx_poll,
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

void pl_serial_stm32_exti(pl_serial_stm32_t *ctx, uint16_t pin)
{
    assert(ctx != NULL);

    for (uint32_t i = 0; i < PL_SERIAL_STM32_LINES; ++i) {
        const bool input = ((1u << i) & PL_SERIAL_LINE_OUTPUTS) == 0u;

        if (input && ctx->lines[i].port != NULL && (ctx->lines[i].pin & pin) != 0u &&
            ctx->port != NULL) {
            pl_serial_backend_notify(ctx->port, PL_SERIAL_EVENT_LINES);
        }
    }
}
