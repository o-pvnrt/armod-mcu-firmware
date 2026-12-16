/**
 * @file sbc_comms.c
 * @brief UART DMA receive, send, and error recovery for the Pi link.
 */

#include "sbc_comms.h"
#include "armod_config.h"

#include <string.h>

static UART_HandleTypeDef  *sbc_uart       = NULL;
static sbc_frame_callback_t frame_callback = NULL;
static sbc_parser_t         rx_parser;

/* DMA buffers (must stay in static RAM, never on the stack) */
static uint8_t rx_dma_buf[ARMOD_SBC_RX_BUF_SIZE];
static uint8_t tx_dma_buf[ARMOD_SBC_TX_BUF_SIZE];

/* Raw bytes copied from the receive interrupt for the main loop to parse */
static uint8_t           rx_pending_buf[ARMOD_SBC_RX_BUF_SIZE];
static volatile uint16_t rx_pending_len   = 0U;
static volatile bool     rx_pending_ready = false;

static volatile bool     tx_busy            = false;
static bool              has_received_frame = false;
static uint32_t          last_rx_ms         = 0U;

/**
 * @brief Starts UART receive-to-idle DMA into the static RX buffer.
 *
 * Does nothing if sbc_uart is NULL. Turns off the half-full DMA interrupt
 * so the receive callback only runs when incoming data pauses (idle line)
 * or when the buffer fills up.
 */
static void start_rx_dma(void)
{
    if (sbc_uart == NULL)
    {
        return;
    }

    if (HAL_UARTEx_ReceiveToIdle_DMA(sbc_uart, rx_dma_buf, sizeof(rx_dma_buf)) == HAL_OK)
    {
        /* Only trigger on idle line or full buffer, not half-full */
        __HAL_DMA_DISABLE_IT(sbc_uart->hdmarx, DMA_IT_HT);
    }
}

void sbc_comms_init(UART_HandleTypeDef *huart, sbc_frame_callback_t on_frame)
{
    sbc_uart           = huart;
    frame_callback     = on_frame;
    rx_pending_len     = 0U;
    rx_pending_ready   = false;
    tx_busy            = false;
    has_received_frame = false;
    last_rx_ms         = 0U;

    sbc_protocol_parser_init(&rx_parser);
    start_rx_dma();
}

bool sbc_comms_send_bytes(const uint8_t *data, uint16_t len)
{
    if ((sbc_uart == NULL) || (data == NULL) || (len == 0U) || (len > sizeof(tx_dma_buf)))
    {
        return false;
    }

    if (tx_busy)
    {
        return false;
    }

    memcpy(tx_dma_buf, data, len);
    tx_busy = true;

    if (HAL_UART_Transmit_DMA(sbc_uart, tx_dma_buf, len) != HAL_OK)
    {
        tx_busy = false;
        return false;
    }

    return true;
}

bool sbc_comms_send_frame(uint8_t msg_id, const void *payload, uint8_t payload_len)
{
    uint8_t  frame_buf[SBC_PROTOCOL_MAX_FRAME_SIZE];
    uint16_t frame_len = sbc_protocol_encode(msg_id,
                                             payload,
                                             payload_len,
                                             frame_buf,
                                             (uint16_t)sizeof(frame_buf));

    if (frame_len == 0U)
    {
        return false;
    }

    return sbc_comms_send_bytes(frame_buf, frame_len);
}

void sbc_comms_poll(void)
{
    if (!rx_pending_ready)
    {
        return;
    }

    /* Copy length and clear ready flag before parsing */
    uint16_t len     = rx_pending_len;
    rx_pending_ready = false;

    sbc_frame_t frame;
    for (uint16_t i = 0U; i < len; i++)
    {
        if (sbc_protocol_parser_feed(&rx_parser, rx_pending_buf[i], &frame))
        {
            has_received_frame = true;
            last_rx_ms         = HAL_GetTick();

            if (frame_callback != NULL)
            {
                frame_callback(&frame);
            }
        }
    }
}

bool sbc_comms_is_connected(uint32_t timeout_ms)
{
    if (!has_received_frame)
    {
        return false;
    }

    return ((HAL_GetTick() - last_rx_ms) < timeout_ms);
}

uint32_t sbc_comms_last_rx_ms(void)
{
    return last_rx_ms;
}

uint32_t sbc_comms_crc_errors(void)
{
    return rx_parser.crc_errors;
}

/* ---- STM32 HAL Interrupt Callbacks ---- */

/**
 * @brief STM32 HAL interrupt callback called when incoming UART data finishes.
 *
 * Runs when the UART line goes idle or the RX DMA buffer fills up. If this
 * event belongs to sbc_uart, size fits in rx_pending_buf, and the main loop
 * is done with the previous data, copies the bytes over and marks them ready
 * (otherwise the new bytes are dropped). Always restarts RX DMA right away.
 *
 * @param[in] huart Pointer to the UART handle that caused the interrupt.
 * @param[in] size  Number of bytes received in rx_dma_buf.
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart != sbc_uart)
    {
        return;
    }

    if ((size > 0U) && (size <= sizeof(rx_pending_buf)) && !rx_pending_ready)
    {
        memcpy(rx_pending_buf, rx_dma_buf, size);
        rx_pending_len   = size;
        rx_pending_ready = true;
    }

    /* Restart DMA right away for the next incoming data */
    start_rx_dma();
}

/**
 * @brief STM32 HAL interrupt callback called when a UART DMA send finishes.
 *
 * Clears tx_busy for sbc_uart so the next send call can run.
 *
 * @param[in] huart Pointer to the UART handle that finished sending.
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == sbc_uart)
    {
        tx_busy = false;
    }
}

/**
 * @brief STM32 HAL interrupt callback called when a UART hardware error happens.
 *
 * Recovers from framing or overrun glitches (for example, when the Pi reboots)
 * by clearing the overrun flag, clearing tx_busy, and restarting RX DMA.
 *
 * @param[in] huart Pointer to the UART handle that had an error.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == sbc_uart)
    {
        /* Recover cleanly from framing/overrun glitches (e.g., Pi reboot) */
        __HAL_UART_CLEAR_OREFLAG(huart);
        tx_busy = false;
        start_rx_dma();
    }
}
