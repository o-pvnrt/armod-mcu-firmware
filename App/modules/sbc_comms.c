#include "sbc_comms.h"
#include "armod_config.h"

#include <string.h>

static UART_HandleTypeDef *sbc_uart = NULL;

/* DMA buffers (must stay in static RAM, never on the stack) */
static uint8_t rx_dma_buf[ARMOD_SBC_RX_BUF_SIZE];
static uint8_t tx_dma_buf[ARMOD_SBC_TX_BUF_SIZE];

/* Hand-off buffer from ISR -> main loop */
static uint8_t           rx_msg_buf[ARMOD_SBC_RX_BUF_SIZE];
static volatile uint16_t rx_msg_len   = 0U;
static volatile bool     rx_msg_ready = false;

static volatile bool     tx_busy      = false;
static volatile uint32_t last_rx_ms   = 0U;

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

void sbc_comms_init(UART_HandleTypeDef *huart)
{
    sbc_uart     = huart;
    rx_msg_len   = 0U;
    rx_msg_ready = false;
    tx_busy      = false;
    last_rx_ms   = 0U;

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

void sbc_comms_poll(void)
{
    if (!rx_msg_ready)
    {
        return;
    }

    /* Snapshot length and clear flag before processing */
    uint16_t len = rx_msg_len;
    rx_msg_ready = false;

    /* Step 2 smoke test: echo received burst back via DMA.
     * In Step 3, this will feed bytes into sbc_protocol_parse(). */
    (void)sbc_comms_send(rx_msg_buf, len);
}

uint32_t sbc_comms_last_rx_ms(void)
{
    return last_rx_ms;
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
        last_rx_ms   = HAL_GetTick();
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
