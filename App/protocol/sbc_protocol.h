#ifndef SBC_PROTOCOL_H
#define SBC_PROTOCOL_H

#include "armod_config.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Frame layout: [0xAA][0x55][MSG_ID][LEN][PAYLOAD (0..64)][CRC8] */
#define SBC_PROTO_SOF0              0xAAU
#define SBC_PROTO_SOF1              0x55U
#define SBC_PROTO_HEADER_SIZE       4U
#define SBC_PROTO_CRC_SIZE          1U
#define SBC_PROTO_OVERHEAD          (SBC_PROTO_HEADER_SIZE + SBC_PROTO_CRC_SIZE)
#define SBC_PROTO_MAX_PAYLOAD       64U
#define SBC_PROTO_MAX_FRAME_SIZE    (SBC_PROTO_MAX_PAYLOAD + SBC_PROTO_OVERHEAD)

/* Fault flag bitmask for sbc_telemetry_t.fault_flags */
#define SBC_FAULT_LOW_BATT_SHUTDOWN (1U << 0)
#define SBC_FAULT_OVERCURRENT       (1U << 1)
#define SBC_FAULT_SERVO_ERROR       (1U << 2)
#define SBC_FAULT_SBC_TIMEOUT       (1U << 3)

typedef enum
{
    SBC_MSG_HEARTBEAT  = 0x01U,  /* Pi <-> MCU */
    SBC_MSG_SET_JOINTS = 0x10U,  /* Pi -> MCU  */
    SBC_MSG_SET_LED    = 0x11U,  /* Pi -> MCU  */
    SBC_MSG_TELEMETRY  = 0x20U,  /* MCU -> Pi  */
} sbc_msg_id_t;

typedef struct __attribute__((packed))
{
    uint8_t  protocol_version;
    uint32_t uptime_ms;
} sbc_heartbeat_t;

typedef struct __attribute__((packed))
{
    int16_t  target_deg_x10[ARMOD_NUM_JOINTS];
    uint16_t speed_dps;
} sbc_set_joints_t;

typedef struct __attribute__((packed))
{
    uint8_t pattern_id;
    uint8_t r;
    uint8_t g;
    uint8_t b;
    uint8_t brightness;
} sbc_set_led_t;

typedef struct __attribute__((packed))
{
    uint32_t uptime_ms;
    int16_t  joint_deg_x10[ARMOD_NUM_JOINTS];
    uint16_t battery_mv;
    uint8_t  battery_pct;
    uint8_t  fault_flags;
} sbc_telemetry_t;

typedef struct
{
    uint8_t msg_id;
    uint8_t len;
    uint8_t payload[SBC_PROTO_MAX_PAYLOAD];
} sbc_frame_t;

typedef enum
{
    SBC_PARSE_WAIT_SOF0 = 0,
    SBC_PARSE_WAIT_SOF1,
    SBC_PARSE_MSG_ID,
    SBC_PARSE_LEN,
    SBC_PARSE_PAYLOAD,
    SBC_PARSE_CRC,
} sbc_parse_state_t;

typedef struct
{
    sbc_parse_state_t state;
    uint8_t           idx;
    sbc_frame_t       frame;
    uint32_t          crc_errors;
} sbc_parser_t;

uint8_t  sbc_crc8(const uint8_t *data, uint16_t len);
uint16_t sbc_protocol_encode(uint8_t msg_id, const void *payload, uint8_t len,
                             uint8_t *out_buf, uint16_t out_max);

void sbc_parser_init(sbc_parser_t *parser);
bool sbc_parser_feed(sbc_parser_t *parser, uint8_t byte, sbc_frame_t *out_frame);

#ifdef __cplusplus
}
#endif

#endif /* SBC_PROTOCOL_H */
