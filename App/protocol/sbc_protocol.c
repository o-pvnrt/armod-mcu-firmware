/**
 * @file sbc_protocol.c
 * @brief CRC-8 calculation, frame encoding, and byte-by-byte frame parser.
 */

#include "sbc_protocol.h"

#include <string.h>

/* CRC-8/SMBUS (polynomial 0x07, init 0x00) */
uint8_t sbc_crc8(const uint8_t *data, uint16_t len)
{
    uint8_t crc = 0x00U;

    for (uint16_t i = 0U; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = (uint8_t)((crc << 1U) ^ 0x07U);
            }
            else
            {
                crc <<= 1U;
            }
        }
    }

    return crc;
}

uint16_t sbc_protocol_encode(uint8_t msg_id, const void *payload, uint8_t len,
                             uint8_t *out_buf, uint16_t out_max)
{
    uint16_t total_len = (uint16_t)len + SBC_PROTO_OVERHEAD;

    if ((out_buf == NULL) || (len > SBC_PROTO_MAX_PAYLOAD) || (total_len > out_max))
    {
        return 0U;
    }

    if ((len > 0U) && (payload == NULL))
    {
        return 0U;
    }

    out_buf[0] = SBC_PROTO_SOF0;
    out_buf[1] = SBC_PROTO_SOF1;
    out_buf[2] = msg_id;
    out_buf[3] = len;

    if (len > 0U)
    {
        memcpy(&out_buf[4], payload, len);
    }

    /* CRC covers [MSG_ID, LEN, PAYLOAD...] */
    out_buf[4U + len] = sbc_crc8(&out_buf[2], (uint16_t)(2U + len));

    return total_len;
}

void sbc_parser_init(sbc_parser_t *parser)
{
    if (parser == NULL)
    {
        return;
    }

    memset(parser, 0, sizeof(*parser));
    parser->state = SBC_PARSE_WAIT_SOF0;
}

bool sbc_parser_feed(sbc_parser_t *parser, uint8_t byte, sbc_frame_t *out_frame)
{
    if ((parser == NULL) || (out_frame == NULL))
    {
        return false;
    }

    switch (parser->state)
    {
        case SBC_PARSE_WAIT_SOF0:
            if (byte == SBC_PROTO_SOF0)
            {
                parser->state = SBC_PARSE_WAIT_SOF1;
            }
            break;

        case SBC_PARSE_WAIT_SOF1:
            if (byte == SBC_PROTO_SOF1)
            {
                parser->state = SBC_PARSE_MSG_ID;
            }
            else if (byte != SBC_PROTO_SOF0)
            {
                parser->state = SBC_PARSE_WAIT_SOF0;
            }
            break;

        case SBC_PARSE_MSG_ID:
            parser->frame.msg_id = byte;
            parser->state = SBC_PARSE_LEN;
            break;

        case SBC_PARSE_LEN:
            if (byte > SBC_PROTO_MAX_PAYLOAD)
            {
                parser->crc_errors++;
                parser->state = SBC_PARSE_WAIT_SOF0;
            }
            else
            {
                parser->frame.len = byte;
                parser->idx       = 0U;
                parser->state     = (byte == 0U) ? SBC_PARSE_CRC : SBC_PARSE_PAYLOAD;
            }
            break;

        case SBC_PARSE_PAYLOAD:
            parser->frame.payload[parser->idx++] = byte;
            if (parser->idx >= parser->frame.len)
            {
                parser->state = SBC_PARSE_CRC;
            }
            break;

        case SBC_PARSE_CRC:
        {
            uint8_t header[2] = { parser->frame.msg_id, parser->frame.len };
            uint8_t crc = 0x00U;

            /* Compute CRC over [MSG_ID, LEN, PAYLOAD...] */
            for (uint8_t i = 0U; i < 2U; i++)
            {
                crc ^= header[i];
                for (uint8_t b = 0U; b < 8U; b++)
                {
                    crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1U) ^ 0x07U) : (uint8_t)(crc << 1U);
                }
            }
            for (uint8_t i = 0U; i < parser->frame.len; i++)
            {
                crc ^= parser->frame.payload[i];
                for (uint8_t b = 0U; b < 8U; b++)
                {
                    crc = ((crc & 0x80U) != 0U) ? (uint8_t)((crc << 1U) ^ 0x07U) : (uint8_t)(crc << 1U);
                }
            }

            parser->state = SBC_PARSE_WAIT_SOF0;

            if (crc == byte)
            {
                *out_frame = parser->frame;
                return true;
            }

            parser->crc_errors++;
            break;
        }

        default:
            parser->state = SBC_PARSE_WAIT_SOF0;
            break;
    }

    return false;
}
