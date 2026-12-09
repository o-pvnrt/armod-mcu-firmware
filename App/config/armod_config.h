/**
 * @file armod_config.h
 * @brief Main settings and constants for the ARMOD MCU firmware.
 */

#ifndef ARMOD_CONFIG_H
#define ARMOD_CONFIG_H

#include <stdint.h>

/** @brief Protocol version shared between the MCU and the SBC (armod-sbc). */
#define ARMOD_PROTOCOL_VERSION          1U

/** @brief Total number of joints: 4 left arm + 4 right arm + 2 neck. */
#define ARMOD_NUM_JOINTS                10U

/** @brief Time in ms without a valid packet before the SBC link times out. */
#define ARMOD_SBC_TIMEOUT_MS            1500U

/** @brief Status LED (LD2) blink time in ms when the SBC is connected. */
#define ARMOD_BLINK_CONNECTED_MS        150U

/** @brief Status LED (LD2) blink time in ms when waiting for the SBC. */
#define ARMOD_BLINK_DISCONNECTED_MS     600U

/** @brief Size in bytes of the UART DMA receive buffer. */
#define ARMOD_SBC_RX_BUF_SIZE           128U

/** @brief Size in bytes of the UART DMA transmit buffer. */
#define ARMOD_SBC_TX_BUF_SIZE           128U

#endif /* ARMOD_CONFIG_H */
