/**
 * @file sbc_protocol.h
 * @brief Binary message format, packet structs, and parser for SBC <-> MCU communication.
 *
 * Frame layout: `[0xAA][0x55][MSG_ID][LEN][PAYLOAD (0..64 bytes)][CRC8]`
 */

#ifndef SBC_PROTOCOL_H
#define SBC_PROTOCOL_H

#include "armod_config.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief First start-of-frame marker byte. */
#define SBC_PROTO_SOF0              0xAAU

/** @brief Second start-of-frame marker byte. */
#define SBC_PROTO_SOF1              0x55U

/** @brief Header size in bytes: SOF0, SOF1, MSG_ID, and LEN. */
#define SBC_PROTO_HEADER_SIZE       4U

/** @brief CRC checksum size in bytes. */
#define SBC_PROTO_CRC_SIZE          1U

/** @brief Total extra bytes per frame (header + CRC). */
#define SBC_PROTO_OVERHEAD          (SBC_PROTO_HEADER_SIZE + SBC_PROTO_CRC_SIZE)

/** @brief Maximum payload size in bytes. */
#define SBC_PROTO_MAX_PAYLOAD       64U

/** @brief Maximum total frame size in bytes (payload + overhead). */
#define SBC_PROTO_MAX_FRAME_SIZE    (SBC_PROTO_MAX_PAYLOAD + SBC_PROTO_OVERHEAD)

/** @brief Fault flag: battery is too low and shutdown is needed. */
#define SBC_FAULT_LOW_BATT_SHUTDOWN (1U << 0)

/** @brief Fault flag: current draw is too high. */
#define SBC_FAULT_OVERCURRENT       (1U << 1)

/** @brief Fault flag: a servo reported an error. */
#define SBC_FAULT_SERVO_ERROR       (1U << 2)

/** @brief Fault flag: no valid message received from the SBC in time. */
#define SBC_FAULT_SBC_TIMEOUT       (1U << 3)



/**
 * @brief Message IDs sent between the SBC (Pi) and the MCU.
 */
typedef enum
{
    SBC_MSG_HEARTBEAT  = 0x01U,  /**< Keep-alive check (Pi <-> MCU). */
    SBC_MSG_SET_JOINTS = 0x10U,  /**< Set target joint angles (Pi -> MCU). */
    SBC_MSG_SET_LED    = 0x11U,  /**< Set LED pattern and color (Pi -> MCU). */
    SBC_MSG_TELEMETRY  = 0x20U,  /**< Robot status report (MCU -> Pi). */
} sbc_msg_id_t;



/**
 * @brief Payload for a heartbeat message (`SBC_MSG_HEARTBEAT`).
 */
typedef struct __attribute__((packed))
{
    uint8_t  protocol_version;  /**< Protocol version number. */
    uint32_t uptime_ms;         /**< Sender time since boot in ms. */
} sbc_heartbeat_t;



/**
 * @brief Payload for a joint command (`SBC_MSG_SET_JOINTS`).
 */
typedef struct __attribute__((packed))
{
    int16_t  target_deg_x10[ARMOD_NUM_JOINTS];  /**< Target joint angles in tenths of a degree. */
    uint16_t speed_dps;                         /**< Move speed in degrees per second. */
} sbc_set_joints_t;



/**
 * @brief Payload for an LED command (`SBC_MSG_SET_LED`).
 */
typedef struct __attribute__((packed))
{
    uint8_t pattern_id;  /**< LED pattern number. */
    uint8_t r;           /**< Red color level (0 to 255). */
    uint8_t g;           /**< Green color level (0 to 255). */
    uint8_t b;           /**< Blue color level (0 to 255). */
    uint8_t brightness;  /**< Overall brightness (0 to 255). */
} sbc_set_led_t;



/**
 * @brief Payload for a telemetry message (`SBC_MSG_TELEMETRY`).
 */
typedef struct __attribute__((packed))
{
    uint32_t uptime_ms;                        /**< MCU time since boot in ms. */
    int16_t  joint_deg_x10[ARMOD_NUM_JOINTS];  /**< Joint angles in tenths of a degree. */
    uint16_t battery_mv;                       /**< Battery voltage in millivolts. */
    uint8_t  battery_pct;                      /**< Battery charge in percent (0 to 100). */
    uint8_t  fault_flags;                      /**< Bitmask of active `SBC_FAULT_*` flags. */
} sbc_telemetry_t;



/**
 * @brief A decoded protocol frame.
 */
typedef struct
{
    uint8_t msg_id;                           /**< Message type ID. */
    uint8_t len;                              /**< Payload length in bytes. */
    uint8_t payload[SBC_PROTO_MAX_PAYLOAD];   /**< Payload data bytes. */
} sbc_frame_t;



/**
 * @brief Internal steps used by the byte-by-byte frame parser.
 */
typedef enum
{
    SBC_PARSE_WAIT_SOF0 = 0,  /**< Waiting for first start byte (0xAA). */
    SBC_PARSE_WAIT_SOF1,      /**< Waiting for second start byte (0x55). */
    SBC_PARSE_MSG_ID,         /**< Reading message ID byte. */
    SBC_PARSE_LEN,            /**< Reading payload length byte. */
    SBC_PARSE_PAYLOAD,        /**< Reading payload bytes. */
    SBC_PARSE_CRC,            /**< Reading and checking the CRC byte. */
} sbc_parse_state_t;



/**
 * @brief State data for the incoming frame parser.
 */
typedef struct
{
    sbc_parse_state_t state;       /**< Current parser step. */
    uint8_t           idx;         /**< Next write index in the payload buffer. */
    sbc_frame_t       frame;       /**< Frame currently being built. */
    uint32_t          crc_errors;  /**< Count of frames dropped due to bad length or CRC. */
} sbc_parser_t;



/**
 * @brief Calculates an 8-bit CRC checksum (CRC-8/SMBUS, poly 0x07).
 *
 * @param[in] data Pointer to the bytes to check.
 * @param[in] len  Number of bytes to check.
 * @return The 8-bit CRC value.
 */
uint8_t sbc_crc8(const uint8_t *data, uint16_t len);



/**
 * @brief Packs a message ID and payload into a full frame ready to send.
 *
 * Adds the two start bytes, message ID, payload length, payload data,
 * and a CRC-8 checksum at the end.
 *
 * @param[in]  msg_id  Message type ID.
 * @param[in]  payload Pointer to the payload data (can be NULL if @p len is 0).
 * @param[in]  len     Number of payload bytes (0 to SBC_PROTO_MAX_PAYLOAD).
 * @param[out] out_buf Buffer where the full frame will be written.
 * @param[in]  out_max Size of @p out_buf in bytes.
 * @return Total frame size in bytes, or 0 if the inputs are invalid or @p out_buf is too small.
 */
uint16_t sbc_protocol_encode(uint8_t msg_id, const void *payload, uint8_t len,
                             uint8_t *out_buf, uint16_t out_max);



/**
 * @brief Resets a parser so it is ready to read new bytes.
 *
 * Clears all fields and sets the state back to waiting for the first start byte.
 *
 * @param[out] parser Pointer to the parser to reset.
 */
void sbc_parser_init(sbc_parser_t *parser);



/**
 * @brief Feeds one received byte into the parser.
 *
 * Call this for every incoming byte. When a complete frame with a matching
 * CRC is found, it is copied into @p out_frame and the function returns true.
 * If the length or CRC is bad, the error counter goes up and the parser resets.
 *
 * @param[in,out] parser    Pointer to the parser state.
 * @param[in]     byte      Next received byte to process.
 * @param[out]    out_frame Where to copy the finished frame when valid.
 * @return true  if a complete, valid frame was found.
 * @return false if more bytes are needed or the frame was invalid.
 */
bool sbc_parser_feed(sbc_parser_t *parser, uint8_t byte, sbc_frame_t *out_frame);

#ifdef __cplusplus
}
#endif

#endif /* SBC_PROTOCOL_H */
