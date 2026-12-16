/**
 * @file sbc_protocol.h
 * @brief Message format, data structs, and parser for Pi <-> MCU communication.
 *
 * Every message on the wire has the same layout:
 * `[0xAA][0x55][MSG_ID][PAYLOAD_LEN][PAYLOAD (0..64 bytes)][CRC8]`
 */

#ifndef SBC_PROTOCOL_H
#define SBC_PROTOCOL_H

#include "armod_config.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief First start-of-message marker byte. */
#define SBC_PROTOCOL_START_BYTE_0       0xAAU

/** @brief Second start-of-message marker byte. */
#define SBC_PROTOCOL_START_BYTE_1       0x55U

/** @brief Header size in bytes: two start bytes, message ID, and payload length. */
#define SBC_PROTOCOL_HEADER_SIZE        4U

/** @brief CRC check byte size in bytes. */
#define SBC_PROTOCOL_CRC_SIZE           1U

/** @brief Total extra bytes added around every payload (header + CRC). */
#define SBC_PROTOCOL_OVERHEAD_SIZE      (SBC_PROTOCOL_HEADER_SIZE + SBC_PROTOCOL_CRC_SIZE)

/** @brief Largest allowed payload size in bytes. */
#define SBC_PROTOCOL_MAX_PAYLOAD_SIZE   64U

/** @brief Largest total frame size in bytes (payload + overhead). */
#define SBC_PROTOCOL_MAX_FRAME_SIZE     (SBC_PROTOCOL_MAX_PAYLOAD_SIZE + SBC_PROTOCOL_OVERHEAD_SIZE)

/** @brief Fault flag: battery is too low and shutdown is needed. */
#define SBC_FAULT_LOW_BATTERY           (1U << 0)

/** @brief Fault flag: current draw is too high. */
#define SBC_FAULT_OVERCURRENT           (1U << 1)

/** @brief Fault flag: one or more servos reported an error or stopped replying. */
#define SBC_FAULT_SERVO_ERROR           (1U << 2)

/** @brief Fault flag: no valid message arrived from the Pi before the timeout. */
#define SBC_FAULT_SBC_TIMEOUT           (1U << 3)



/**
 * @brief Message type IDs sent between the Raspberry Pi and the MCU.
 */
typedef enum
{
    SBC_MSG_HEARTBEAT  = 0x01U,  /**< Keep-alive check (Pi <-> MCU). */
    SBC_MSG_SET_JOINTS = 0x10U,  /**< Set target angles for all 10 joints (Pi -> MCU). */
    SBC_MSG_SET_LED    = 0x11U,  /**< Set LED pattern and color (Pi -> MCU). */
    SBC_MSG_TELEMETRY  = 0x20U,  /**< Robot status report (MCU -> Pi). */
} sbc_msg_id_t;



/**
 * @brief Data inside a heartbeat message (SBC_MSG_HEARTBEAT).
 */
typedef struct __attribute__((packed))
{
    uint8_t  protocol_version;  /**< Protocol version number. */
    uint32_t uptime_ms;         /**< Sender time since boot in ms. */
} sbc_heartbeat_t;



/**
 * @brief Data inside a joint move command (SBC_MSG_SET_JOINTS).
 */
typedef struct __attribute__((packed))
{
    int16_t  target_deg_x10[ARMOD_NUM_JOINTS];  /**< Target joint angles in tenths of a degree (0 = neutral center). */
    uint16_t speed_deg_per_sec;                 /**< Move speed in degrees per second (0 = full speed). */
} sbc_set_joints_t;



/**
 * @brief Data inside an LED command (SBC_MSG_SET_LED).
 */
typedef struct __attribute__((packed))
{
    uint8_t pattern_id;  /**< LED pattern number. */
    uint8_t red;         /**< Red level (0 to 255). */
    uint8_t green;       /**< Green level (0 to 255). */
    uint8_t blue;        /**< Blue level (0 to 255). */
    uint8_t brightness;  /**< Overall brightness (0 to 255). */
} sbc_set_led_t;



/**
 * @brief Data inside a status report sent to the Pi (SBC_MSG_TELEMETRY).
 */
typedef struct __attribute__((packed))
{
    uint32_t uptime_ms;                        /**< MCU time since boot in ms. */
    int16_t  joint_deg_x10[ARMOD_NUM_JOINTS];  /**< Measured joint angles in tenths of a degree. */
    uint16_t battery_mv;                       /**< Battery voltage in millivolts. */
    uint8_t  battery_percent;                  /**< Battery charge in percent (0 to 100). */
    uint8_t  fault_flags;                      /**< Active SBC_FAULT_* error flags (one bit per fault). */
} sbc_telemetry_t;



/**
 * @brief A complete decoded message frame.
 */
typedef struct
{
    uint8_t msg_id;                                 /**< Message type ID. */
    uint8_t payload_len;                            /**< Number of bytes in payload. */
    uint8_t payload[SBC_PROTOCOL_MAX_PAYLOAD_SIZE]; /**< Payload data bytes. */
} sbc_frame_t;



/**
 * @brief Steps used by the byte-by-byte message parser.
 */
typedef enum
{
    SBC_PARSE_START_BYTE_0 = 0,  /**< Waiting for first start byte (0xAA). */
    SBC_PARSE_START_BYTE_1,      /**< Waiting for second start byte (0x55). */
    SBC_PARSE_MSG_ID,            /**< Reading the message ID byte. */
    SBC_PARSE_LENGTH,            /**< Reading the payload length byte. */
    SBC_PARSE_PAYLOAD,           /**< Reading payload bytes. */
    SBC_PARSE_CRC,               /**< Reading and checking the CRC byte. */
} sbc_parse_step_t;



/**
 * @brief Working state for the incoming message parser.
 */
typedef struct
{
    sbc_parse_step_t step;           /**< Current step of the parser. */
    uint8_t          payload_index;  /**< Next byte position to fill in payload. */
    sbc_frame_t      frame;          /**< Frame currently being collected. */
    uint32_t         crc_errors;     /**< Count of frames dropped for bad length or CRC. */
} sbc_parser_t;



/**
 * @brief Calculates an 8-bit CRC check value (CRC-8/SMBUS, polynomial 0x07).
 *
 * @param[in] data Pointer to the bytes to check.
 * @param[in] len  Number of bytes to check.
 * @return The 8-bit CRC value.
 */
uint8_t sbc_protocol_crc8(const uint8_t *data, uint16_t len);



/**
 * @brief Packs a message ID and payload into a complete frame ready to send.
 *
 * Adds the two start bytes, message ID, payload length, payload bytes,
 * and an 8-bit CRC check byte at the end.
 *
 * @param[in]  msg_id      Message type ID.
 * @param[in]  payload     Pointer to payload bytes (may be NULL if payload_len is 0).
 * @param[in]  payload_len Number of payload bytes (0 to SBC_PROTOCOL_MAX_PAYLOAD_SIZE).
 * @param[out] out_buf     Buffer where the finished frame will be written.
 * @param[in]  out_max     Size of out_buf in bytes.
 * @return Total frame size in bytes, or 0 if inputs are invalid or out_buf is too small.
 */
uint16_t sbc_protocol_encode(uint8_t msg_id,
                             const void *payload,
                             uint8_t payload_len,
                             uint8_t *out_buf,
                             uint16_t out_max);



/**
 * @brief Resets a parser so it is ready to read new bytes from the start.
 *
 * @param[out] parser Pointer to the parser to reset.
 */
void sbc_protocol_parser_init(sbc_parser_t *parser);



/**
 * @brief Feeds one received byte into the parser.
 *
 * Call this for every byte received from the Pi. When a full message with a
 * valid CRC is found, it is copied into out_frame and this function returns true.
 * If the length or CRC is bad, crc_errors is increased and the parser resets.
 *
 * @param[in,out] parser    Pointer to the parser state.
 * @param[in]     byte      Next received byte to read.
 * @param[out]    out_frame Where to copy the finished message when valid.
 * @return true  if a full, valid message was found.
 * @return false if more bytes are needed or the message was invalid.
 */
bool sbc_protocol_parser_feed(sbc_parser_t *parser, uint8_t byte, sbc_frame_t *out_frame);

#ifdef __cplusplus
}
#endif

#endif /* SBC_PROTOCOL_H */
