#include "sbc_comms.h"
#include "armod_config.h"

#include <string.h>

static UART_HandleTypeDef *sbc_uart = NULL;
static sbc_frame_cb_t      frame_cb = NULL;
static sbc_parser_t        rx_parser;

/* DMA buffers (must stay in static RAM, never on the stack) */
static uint8_t rx_dma_buf[ARMOD_SBC_RX_BUF_SIZE];
static uint8_t tx_dma_buf[ARMOD_SBC_TX_BUF_SIZE];

/* Hand-off buffer from ISR -> main loop */
static uint8_t           rx_msg_buf[ARMOD_SBC_RX_BUF_SIZE];
static volatile uint16_t rx_msg_len   = 0U;
static volatile bool     rx_msg_ready = false;

static volatile bool     tx_busy       = false;
static bool              ever_received = false;
static uint32_t          last_rx_ms    = 0U;

static void start_rx_dma(void)
{
    if (sbc_uart == NULL)
    {
        return;
    }

    if (HAL_UARTEx_ReceiveToIdle_DMA(sbc_uart, rx_dma_buf, sizeof(rx_dma_buf)) == HAL_OK)
    {
        /* Only fire on UART idle-line (end of packet) or full buffer, not half-transfer */
        __HAL_DMA_DISABLE_IT(sbc_uart->hdmarx, DMA_IT_HT);
    }
}

void sbc_comms_init(UART_HandleTypeDef *huart, sbc_frame_cb_t rx_cb)
{
    sbc_uart      = huart;
    frame_cb      = rx_cb;
    rx_msg_len    = 0U;
    rx_msg_ready  = false;
    tx_busy       = false;
    ever_received = false;
    last_rx_ms    = 0U;

    sbc_parser_init(&rx_parser);
    start_rx_dma();
}

bool sbc_comms_send(const uint8_t *data, uint16_t len)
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

bool sbc_comms_send_frame(uint8_t msg_id, const void *payload, uint8_t len)
{
    uint8_t frame_buf[SBC_PROTO_MAX_FRAME_SIZE];
    uint16_t frame_len = sbc_protocol_encode(msg_id, payload, len, frame_buf, sizeof(frame_buf));

    if (frame_len == 0U)
    {
        return false;
    }

    return sbc_comms_send(frame_buf, frame_len);
}

void sbc_comms_poll(void)
{
    if (!rx_msg_ready)
    {
        return;
    }

    /* Snapshot length and clear flag before processing */
    uint16_t len = rx_msg_len;
    rx_msg_ready = false;

    sbc_frame_t frame;
    for (uint16_t i = 0U; i < len; i++)
    {
        if (sbc_parser_feed(&rx_parser, rx_msg_buf[i], &frame))
        {
            ever_received = true;
            last_rx_ms    = HAL_GetTick();
            if (frame_cb != NULL)
            {
                frame_cb(&frame);
            }
        }
    }
}

bool sbc_comms_is_connected(uint32_t timeout_ms)
{
    if (!ever_received)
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

/* ---- HAL Interrupt Callbacks ---- */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart != sbc_uart)
    {
        return;
    }

    if ((size > 0U) && (size <= sizeof(rx_msg_buf)) && !rx_msg_ready)
    {
        memcpy(rx_msg_buf, rx_dma_buf, size);
        rx_msg_len   = size;
        rx_msg_ready = true;
    }

    /* Immediately re-arm DMA for the next incoming burst */
    start_rx_dma();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == sbc_uart)
    {
        tx_busy = false;
    }
}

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
