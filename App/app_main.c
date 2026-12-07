#include "app_main.h"
#include "armod_config.h"
#include "main.h"

#include <stdint.h>

static uint32_t last_blink_ms = 0U;

void app_init(void)
{
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    last_blink_ms = HAL_GetTick();
}

void app_loop(void)
{
    uint32_t current_tick = HAL_GetTick();

    /* Non-blocking heartbeat blink on Nucleo LD2 (safe across 32-bit tick wrap) */
    if ((current_tick - last_blink_ms) >= ARMOD_HEARTBEAT_BLINK_MS)
    {
        last_blink_ms = current_tick;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }
}
