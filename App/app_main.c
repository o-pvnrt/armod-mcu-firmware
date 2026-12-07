#include "app_main.h"
#include "armod_config.h"
#include "sbc_comms.h"
#include "main.h"

#include <stdint.h>

extern UART_HandleTypeDef huart1;

static uint32_t last_blink_ms = 0U;

void app_init(void)
{
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    last_blink_ms = HAL_GetTick();

    sbc_comms_init(&huart1);
}

void app_loop(void)
{
    uint32_t now = HAL_GetTick();

    /* Process incoming SBC UART bursts (non-blocking) */
    sbc_comms_poll();

    /* Non-blocking heartbeat blink on Nucleo LD2 */
    if ((now - last_blink_ms) >= ARMOD_HEARTBEAT_BLINK_MS)
    {
        last_blink_ms = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }
}
