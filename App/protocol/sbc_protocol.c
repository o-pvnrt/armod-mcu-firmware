/**
 * @file sbc_protocol.c
 * @brief CRC-8 check, frame packing, and byte-by-byte parser for Pi messages.
 */

#include "sbc_protocol.h"

#include <string.h>

/* Guarantee wire packet sizes never change unexpectedly */
_Static_assert(sizeof(sbc_heartbeat_t)  == 5U,  "sbc_heartbeat_t wire size must be 5 bytes");
_Static_assert(sizeof(sbc_set_joints_t) == 22U, "sbc_set_joints_t wire size must be 22 bytes");
_Static_assert(sizeof(sbc_set_led_t)    == 5U,  "sbc_set_led_t wire size must be 5 bytes");
_Static_assert(sizeof(sbc_telemetry_t)  == 28U, "sbc_telemetry_t wire size must be 28 bytes");

/**
 * @brief Updates a running CRC-8/SMBUS value with one more byte (polynomial 0x07).
 *
 * @param[in] crc  Current CRC value (start from 0x00).
 * @param[in] byte Next byte to mix into the CRC.
 * @return Updated 8-bit CRC value.
 */
static uint8_t crc8_add_byte(uint8_t crc, uint8_t byte)
{
    crc ^= byte;

    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
        if ((crc & 0x80U) != 0U)
        {
            crc = (uint8_t)((crc << 1U) ^ 0x07U);
        }
        else
        {
            crc = (uint8_t)(crc << 1U);
        }
    }

    return crc;
}

uint8_t sbc_protocol_crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00U;

    for (uint16_t i = 0U; i < len; i++)
    {
        crc = crc8_add_byte(crc, data[i]);
    }

    return crc;
}

uint16_t sbc_protocol_encode(uint8_t msg_id,
                             const void *payload,
                             uint8_t payload_len,
                             uint8_t *out_buf,
                             uint16_t out_max)
{
    uint16_t total_len = (uint16_t)payload_len + SBC_PROTOCOL_OVERHEAD_SIZE;

    if ((out_buf == NULL) || (payload_len > SBC_PROTOCOL_MAX_PAYLOAD_SIZE) || (total_len > out_max))
    {
        return 0U;
    }

    if ((payload_len > 0U) && (payload == NULL))
    {
        return 0U;
    }

    out_buf[0] = SBC_PROTOCOL_START_BYTE_0;
    out_buf[1] = SBC_PROTOCOL_START_BYTE_1;
    out_buf[2] = msg_id;
    out_buf[3] = payload_len;

    if (payload_len > 0U)
    {
        memcpy(&out_buf[4], payload, payload_len);
    }

    /* CRC covers [MSG_ID, PAYLOAD_LEN, PAYLOAD...] */
    out_buf[4U + payload_len] = sbc_protocol_crc8(&out_buf[2], (uint16_t)(2U + payload_len));

    return total_len;
}

void sbc_protocol_parser_init(sbc_parser_t *parser)
{
    if (parser == NULL)
    {
        return;
    }

    memset(parser, 0, sizeof(*parser));
    parser->step = SBC_PARSE_START_BYTE_0;
}

bool sbc_protocol_parser_feed(sbc_parser_t *parser, uint8_t byte, sbc_frame_t *out_frame)
{
    if ((parser == NULL) || (out_frame == NULL))
    {
        return false;
    }

    switch (parser->step)
    {
        case SBC_PARSE_START_BYTE_0:
            if (byte == SBC_PROTOCOL_START_BYTE_0)
            {
                parser->step = SBC_PARSE_START_BYTE_1;
            }
            break;

        case SBC_PARSE_START_BYTE_1:
            if (byte == SBC_PROTOCOL_START_BYTE_1)
            {
                parser->step = SBC_PARSE_MSG_ID;
            }
            else if (byte != SBC_PROTOCOL_START_BYTE_0)
            {
                parser->step = SBC_PARSE_START_BYTE_0;
            }
            break;

        case SBC_PARSE_MSG_ID:
            parser->frame.msg_id = byte;
            parser->step         = SBC_PARSE_LENGTH;
            break;

        case SBC_PARSE_LENGTH:
            if (byte > SBC_PROTOCOL_MAX_PAYLOAD_SIZE)
            {
                parser->crc_errors++;
                parser->step = SBC_PARSE_START_BYTE_0;
            }
            else
            {
                parser->frame.payload_len = byte;
                parser->payload_index     = 0U;
                parser->step              = (byte == 0U) ? SBC_PARSE_CRC : SBC_PARSE_PAYLOAD;
            }
            break;

        case SBC_PARSE_PAYLOAD:
            parser->frame.payload[parser->payload_index++] = byte;
            if (parser->payload_index >= parser->frame.payload_len)
            {
                parser->step = SBC_PARSE_CRC;
            }
            break;

        case SBC_PARSE_CRC:
        {
            /* Compute CRC over [MSG_ID, PAYLOAD_LEN, PAYLOAD...] */
            uint8_t expected_crc = crc8_add_byte(0x00U, parser->frame.msg_id);
            expected_crc         = crc8_add_byte(expected_crc, parser->frame.payload_len);

            for (uint8_t i = 0U; i < parser->frame.payload_len; i++)
            {
                expected_crc = crc8_add_byte(expected_crc, parser->frame.payload[i]);
            }

            parser->step = SBC_PARSE_START_BYTE_0;

            if (expected_crc == byte)
            {
                *out_frame = parser->frame;
                return true;
            }

            parser->crc_errors++;
            break;
        }

        default:
            parser->step = SBC_PARSE_START_BYTE_0;
            break;
    }

    return false;
}
