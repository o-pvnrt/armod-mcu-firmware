#ifndef ARMOD_CONFIG_H
#define ARMOD_CONFIG_H

#include <stdint.h>

/* Protocol version shared with armod-sbc */
#define ARMOD_PROTOCOL_VERSION          1U

/* Number of actuated joints: 4 left arm + 4 right arm + 2 neck */
#define ARMOD_NUM_JOINTS                10U

/* SBC link watchdog timeout (ms without a CRC-valid packet) */
#define ARMOD_SBC_TIMEOUT_MS            1500U

/* Onboard Nucleo LD2 status blink periods (ms) */
#define ARMOD_BLINK_CONNECTED_MS        150U
#define ARMOD_BLINK_DISCONNECTED_MS     600U

/* SBC <-> MCU UART DMA buffer sizes (bytes) */
#define ARMOD_SBC_RX_BUF_SIZE           128U
#define ARMOD_SBC_TX_BUF_SIZE           128U

#endif /* ARMOD_CONFIG_H */
