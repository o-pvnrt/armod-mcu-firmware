/**
 * @file app_main.c
 * @brief Main ARMOD application loop, Pi command handling, and link watchdog.
 */

#include "app_main.h"
#include "armod_config.h"
#include "sbc_comms.h"
#include "sbc_protocol.h"
#include "main.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

extern UART_HandleTypeDef huart1;

static uint32_t         last_blink_ms = 0U;
static bool             sbc_connected = false;
static uint8_t          fault_flags   = SBC_FAULT_SBC_TIMEOUT;
static sbc_set_joints_t latest_joints = {0};
static sbc_set_led_t    latest_led    = {0};

/**
 * @brief Puts the robot into a safe state when the Pi connection is lost.
 *
 * Clears the saved joint and LED commands. Once the servo and LED peripherals
 * are wired in, this will also call servo_ctrl_enter_safe_state() and show a
 * waiting LED pattern.
 */
static void enter_safe_state(void)
{
    memset(&latest_joints, 0, sizeof(latest_joints));
    memset(&latest_led, 0, sizeof(latest_led));
}

/**
 * @brief Builds and sends a status report (telemetry) back to the Pi.
 *
 * Reports MCU uptime, current joint angles, battery status (placeholder values
 * until the LTC4162 power monitor is wired), and active fault flags.
 */
static void send_telemetry(void)
{
    sbc_telemetry_t telemetry = {0};

    telemetry.uptime_ms       = HAL_GetTick();
    memcpy(telemetry.joint_deg_x10, latest_joints.target_deg_x10, sizeof(telemetry.joint_deg_x10));
    telemetry.battery_mv      = 14800U; /* Placeholder until LTC4162 I2C is wired */
    telemetry.battery_percent = 100U;
    telemetry.fault_flags     = fault_flags;

    (void)sbc_comms_send_frame(SBC_MSG_TELEMETRY, &telemetry, (uint8_t)sizeof(telemetry));
}

/**
 * @brief Handles each valid message received from the Pi.
 *
 * Clears the timeout fault flag and handles the message by its ID:
 * - Heartbeat: replies with protocol version and MCU uptime.
 * - Set joints: saves the new target angles and sends telemetry back.
 * - Set LED: saves the new LED command and sends telemetry back.
 *
 * @param[in] frame Pointer to the received message frame.
 */
static void on_sbc_frame(const sbc_frame_t *frame)
{
    /* Clear the timeout fault as soon as any valid message arrives */
    fault_flags &= (uint8_t)(~SBC_FAULT_SBC_TIMEOUT);

    switch (frame->msg_id)
    {
        case SBC_MSG_HEARTBEAT:
            if (frame->payload_len == sizeof(sbc_heartbeat_t))
            {
                sbc_heartbeat_t reply = {
                    .protocol_version = ARMOD_PROTOCOL_VERSION,
                    .uptime_ms        = HAL_GetTick(),
                };
                (void)sbc_comms_send_frame(SBC_MSG_HEARTBEAT, &reply, (uint8_t)sizeof(reply));
            }
            break;

        case SBC_MSG_SET_JOINTS:
            if (frame->payload_len == sizeof(sbc_set_joints_t))
            {
                memcpy(&latest_joints, frame->payload, sizeof(latest_joints));
                send_telemetry();
            }
            break;

        case SBC_MSG_SET_LED:
            if (frame->payload_len == sizeof(sbc_set_led_t))
            {
                memcpy(&latest_led, frame->payload, sizeof(latest_led));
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
    sbc_connected = false;
    fault_flags   = SBC_FAULT_SBC_TIMEOUT;

    sbc_comms_init(&huart1, on_sbc_frame);
}

void app_loop(void)
{
    uint32_t now = HAL_GetTick();

    /* 1. Read and handle incoming messages from the Raspberry Pi */
    sbc_comms_poll();

    /* 2. Watch for a lost Pi connection and enter safe state if it drops */
    bool now_connected = sbc_comms_is_connected(ARMOD_SBC_TIMEOUT_MS);
    if (sbc_connected && !now_connected)
    {
        fault_flags |= SBC_FAULT_SBC_TIMEOUT;
        enter_safe_state();
    }
    sbc_connected = now_connected;

    /* 3. Blink Nucleo LD2: fast (150 ms) = connected, slow (600 ms) = waiting */
    uint32_t blink_period = sbc_connected ? ARMOD_BLINK_CONNECTED_MS : ARMOD_BLINK_DISCONNECTED_MS;
    if ((now - last_blink_ms) >= blink_period)
    {
        last_blink_ms = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    }
}
