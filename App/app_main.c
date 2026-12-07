#include "app_main.h"
#include "armod_config.h"
#include "sbc_comms.h"
#include "sbc_protocol.h"
#include "main.h"

#include <stdint.h>
#include <string.h>

extern UART_HandleTypeDef huart1;

static uint32_t        last_blink_ms = 0U;
static sbc_set_joints_t latest_joints = {0};
static sbc_set_led_t    latest_led    = {0};

static void send_telemetry(void)
{
    sbc_telemetry_t telem = {0};
    telem.uptime_ms   = HAL_GetTick();
    memcpy(telem.joint_deg_x10, latest_joints.target_deg_x10, sizeof(telem.joint_deg_x10));
    telem.battery_mv  = 14800U;  /* Placeholder until Step 5 wires LTC4162 I2C */
    telem.battery_pct = 100U;
    telem.fault_flags = 0U;

    (void)sbc_comms_send_frame(SBC_MSG_TELEMETRY, &telem, (uint8_t)sizeof(telem));
}

static void on_sbc_frame(const sbc_frame_t *frame)
{
    switch (frame->msg_id)
    {
        case SBC_MSG_HEARTBEAT:
            if (frame->len == sizeof(sbc_heartbeat_t))
            {
                sbc_heartbeat_t reply = {
                    .protocol_version = ARMOD_PROTOCOL_VERSION,
                    .uptime_ms        = HAL_GetTick(),
                };
                (void)sbc_comms_send_frame(SBC_MSG_HEARTBEAT, &reply, (uint8_t)sizeof(reply));
            }
            break;

        case SBC_MSG_SET_JOINTS:
            if (frame->len == sizeof(sbc_set_joints_t))
            {
                memcpy(&latest_joints, frame->payload, sizeof(latest_joints));
                send_telemetry();
            }
            break;

        case SBC_MSG_SET_LED:
            if (frame->len == sizeof(sbc_set_led_t))
            {
                memcpy(&latest_led, frame->payload, sizeof(latest_led));
                /* Visual test feedback on Nucleo LD2 until WS2812B ring is wired */
                HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin,
                                  (latest_led.pattern_id != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
                send_telemetry();
            }
            break;

        default:
            break;
    }
}

void app_init(void)
{
    HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
    last_blink_ms = HAL_GetTick();

    sbc_comms_init(&huart1, on_sbc_frame);
}

void app_loop(void)
{
    uint32_t now = HAL_GetTick();

    /* Parse incoming binary frames from Raspberry Pi 5 */
    sbc_comms_poll();

    /* Non-blocking heartbeat blink on Nucleo LD2 */
    if ((now - last_blink_ms) >= ARMOD_HEARTBEAT_BLINK_MS)
    {
        last_blink_ms = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }
}
