/**
 * @file armod_config.h
 * @brief Main settings and constants for the ARMOD MCU firmware.
 */

#ifndef ARMOD_CONFIG_H
#define ARMOD_CONFIG_H

#include <stdint.h>

/** @brief Protocol version shared between the MCU and the Raspberry Pi. */
#define ARMOD_PROTOCOL_VERSION          1U

/** @brief Total number of joints: 4 left arm + 4 right arm + 2 neck. */
#define ARMOD_NUM_JOINTS                10U

/** @brief Time in ms without a valid message before the Pi link times out. */
#define ARMOD_SBC_TIMEOUT_MS            1500U

/** @brief Status LED (LD2) blink time in ms when the Pi is connected. */
#define ARMOD_BLINK_CONNECTED_MS        150U

/** @brief Status LED (LD2) blink time in ms when waiting for the Pi. */
#define ARMOD_BLINK_DISCONNECTED_MS     600U

/** @brief Size in bytes of the UART receive buffer for Pi messages. */
#define ARMOD_SBC_RX_BUF_SIZE           128U

/** @brief Size in bytes of the UART transmit buffer for Pi messages. */
#define ARMOD_SBC_TX_BUF_SIZE           128U

/** @brief Time in ms between reading live feedback from the next servo. */
#define ARMOD_SERVO_POLL_PERIOD_MS      20U

/** @brief Default servo start/stop smoothness (0 = instant, 1 to 254 = smoother). */
#define ARMOD_SERVO_DEFAULT_ACCEL       50U

/** @brief Max time in ms to wait for one servo UART send or reply. */
#define ARMOD_SERVO_UART_TIMEOUT_MS     10U

#endif /* ARMOD_CONFIG_H */
