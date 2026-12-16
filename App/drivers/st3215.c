/**
 * @file st3215.c
 * @brief Feetech ST3215 UART packet framing, register I/O, and unit helpers.
 */

#include "st3215.h"

#include <string.h>

/* ---- Internal Protocol Constants ---- */

#define HEADER_BYTE             0xFFU

#define INST_PING               0x01U
#define INST_READ               0x02U
#define INST_WRITE              0x03U
#define INST_SYNC_WRITE         0x83U

/* EEPROM register addresses */
#define REG_ID                  0x05U
#define REG_MIN_ANGLE_L         0x09U
#define REG_MODE                0x21U

/* SRAM control register addresses */
#define REG_TORQUE_ENABLE       0x28U
#define REG_ACCEL               0x29U
#define REG_LOCK                0x37U

/* SRAM feedback register addresses */
#define REG_PRESENT_POS_L       0x38U

/* Buffer size limits */
#define MAX_REG_IO              32U
#define FEEDBACK_BLOCK_LEN      15U
#define MOTION_BLOCK_LEN        7U
#define MAX_TX_PACKET_SIZE      (8U + (ST3215_MAX_SYNC_SERVOS * (1U + MOTION_BLOCK_LEN)))

/**
 * @brief Calculates the 8-bit ST3215 packet checksum.
 *
 * Adds all bytes from ID through the last parameter and flips every bit
 * of the low byte.
 *
 * @param[in] data Pointer to the ID byte of the packet.
 * @param[in] len  Number of bytes from ID to the last parameter.
 * @return 8-bit checksum byte.
 */
static uint8_t calc_checksum(const uint8_t *data, uint16_t len)
{
    uint32_t sum = 0U;

    for (uint16_t i = 0U; i < len; i++)
    {
        sum += data[i];
    }

    return (uint8_t)(~sum & 0xFFU);
}

/**
 * @brief Packs a signed number into the servo's 15-bit + sign format.
 *
 * Bit 15 holds the minus sign and bits 0 to 14 hold the size.
 *
 * @param[in] value Signed value to pack.
 * @return 16-bit value formatted for an ST3215 register.
 */
static uint16_t pack_signed_15bit(int16_t value)
{
    if (value < 0)
    {
        uint32_t magnitude = (uint32_t)(-(int32_t)value);
        if (magnitude > 0x7FFFU)
        {
            magnitude = 0x7FFFU;
        }
        return (uint16_t)(magnitude | 0x8000U);
    }

    return (uint16_t)value;
}

/**
 * @brief Unpacks a 15-bit + sign register value into a signed integer.
 *
 * Bit 15 holds the minus sign and bits 0 to 14 hold the size.
 *
 * @param[in] raw Raw 16-bit value read from the servo.
 * @return Signed integer value.
 */
static int16_t unpack_signed_15bit(uint16_t raw)
{
    int16_t magnitude = (int16_t)(raw & 0x7FFFU);
    return ((raw & 0x8000U) != 0U) ? (int16_t)(-magnitude) : magnitude;
}

/**
 * @brief Unpacks a 10-bit + sign load register value into a signed integer.
 *
 * Bit 10 holds the direction sign and bits 0 to 9 hold load size (0 to 1000).
 *
 * @param[in] raw Raw 16-bit value read from the load register.
 * @return Signed load value (-1000 to +1000).
 */
static int16_t unpack_signed_10bit(uint16_t raw)
{
    int16_t magnitude = (int16_t)(raw & 0x03FFU);
    return ((raw & 0x0400U) != 0U) ? (int16_t)(-magnitude) : magnitude;
}

/**
 * @brief Sends a raw packet over UART while ignoring TX echo from the adapter.
 *
 * Temporarily turns off the STM32 UART receiver during transmission so echoed
 * bytes from the single-wire Waveshare adapter do not enter the RX register.
 *
 * @param[in] bus    Pointer to the bus handle.
 * @param[in] packet Complete packet bytes to send.
 * @param[in] len    Number of bytes to send.
 * @return ST3215_OK on success, or ST3215_ERR_TX_FAILED if UART send failed.
 */
static st3215_status_t send_packet(const st3215_bus_t *bus,
                                    const uint8_t *packet,
                                    uint16_t len)
{
    /* Turn off the UART receiver while sending so we ignore our own echo from the Waveshare adapter */
    CLEAR_BIT(bus->huart->Instance->CR1, USART_CR1_RE);

    HAL_StatusTypeDef hal_status = HAL_UART_Transmit(bus->huart,
                                                     (uint8_t *)packet,
                                                     len,
                                                     bus->timeout_ms);

    SET_BIT(bus->huart->Instance->CR1, USART_CR1_RE);
    __HAL_UART_CLEAR_OREFLAG(bus->huart);
    (void)__HAL_UART_FLUSH_DRREGISTER(bus->huart);

    return (hal_status == HAL_OK) ? ST3215_OK : ST3215_ERR_TX_FAILED;
}

/**
 * @brief Reads one byte from UART without exceeding a shared timeout deadline.
 *
 * @param[in]  bus        Pointer to the bus handle.
 * @param[in]  start_tick HAL tick when waiting for the reply began.
 * @param[out] out_byte   Where to store the received byte.
 * @return ST3215_OK if a byte arrived, or ST3215_ERR_TIMEOUT on timeout.
 */
static st3215_status_t read_byte_with_deadline(const st3215_bus_t *bus,
                                                uint32_t start_tick,
                                                uint8_t *out_byte)
{
    uint32_t elapsed = HAL_GetTick() - start_tick;
    if (elapsed >= bus->timeout_ms)
    {
        return ST3215_ERR_TIMEOUT;
    }

    uint32_t remaining = bus->timeout_ms - elapsed;
    if (HAL_UART_Receive(bus->huart, out_byte, 1U, remaining) != HAL_OK)
    {
        return ST3215_ERR_TIMEOUT;
    }

    return ST3215_OK;
}

/**
 * @brief Receives and checks a reply packet from a servo.
 *
 * Waits for the 0xFF 0xFF header, reads ID, length, error byte, optional
 * parameter bytes, and checksum. Saves the servo's error byte in
 * bus->last_error_flags.
 *
 * @param[in,out] bus          Pointer to the bus handle.
 * @param[in]     expected_id  Servo ID expected to reply.
 * @param[out]    out_params   Buffer for reply bytes (may be NULL if expected_len is 0).
 * @param[in]     expected_len Expected number of parameter bytes in the reply.
 * @return ST3215_OK on success, ST3215_ERR_SERVO_FAULT if the servo reported
 *         a hardware error, or a receive/check error status.
 */
static st3215_status_t recv_reply(st3215_bus_t *bus,
                                   uint8_t expected_id,
                                   uint8_t *out_params,
                                   uint8_t expected_len)
{
    uint32_t start_tick = HAL_GetTick();
    uint8_t  byte       = 0U;
    uint8_t  ff_count   = 0U;

    /* Wait for two 0xFF header bytes in a row */
    while (ff_count < 2U)
    {
        st3215_status_t status = read_byte_with_deadline(bus, start_tick, &byte);
        if (status != ST3215_OK)
        {
            return status;
        }

        ff_count = (byte == HEADER_BYTE) ? (uint8_t)(ff_count + 1U) : 0U;
    }

    /* Read ID, length, and error bytes */
    uint8_t header[3];
    for (uint8_t i = 0U; i < 3U; i++)
    {
        st3215_status_t status = read_byte_with_deadline(bus, start_tick, &header[i]);
        if (status != ST3215_OK)
        {
            return status;
        }
    }

    uint8_t reply_id    = header[0];
    uint8_t reply_len   = header[1];
    uint8_t reply_error = header[2];

    if (reply_len < 2U)
    {
        return ST3215_ERR_BAD_PACKET;
    }

    uint8_t param_len = (uint8_t)(reply_len - 2U);
    if ((param_len > MAX_REG_IO) || (param_len != expected_len))
    {
        return ST3215_ERR_BAD_PACKET;
    }

    /* Collect [ID, LEN, ERR, PARAMS...] so we can check the checksum */
    uint8_t body[3U + MAX_REG_IO];
    body[0] = reply_id;
    body[1] = reply_len;
    body[2] = reply_error;

    for (uint8_t i = 0U; i < param_len; i++)
    {
        st3215_status_t status = read_byte_with_deadline(bus, start_tick, &body[3U + i]);
        if (status != ST3215_OK)
        {
            return status;
        }
    }

    uint8_t          checksum = 0U;
    st3215_status_t status   = read_byte_with_deadline(bus, start_tick, &checksum);
    if (status != ST3215_OK)
    {
        return status;
    }

    uint8_t expected_checksum = calc_checksum(body, (uint16_t)(3U + param_len));
    if (checksum != expected_checksum)
    {
        return ST3215_ERR_BAD_CHECKSUM;
    }

    if (reply_id != expected_id)
    {
        return ST3215_ERR_BAD_PACKET;
    }

    if ((param_len > 0U) && (out_params != NULL))
    {
        memcpy(out_params, &body[3], param_len);
    }

    bus->last_error_flags = reply_error;

    return (reply_error == 0U) ? ST3215_OK : ST3215_ERR_SERVO_FAULT;
}

/**
 * @brief Packs the 7-byte move block (accel, position, time=0, speed) for one servo.
 *
 * @param[out] out_block           Buffer of 7 bytes to fill.
 * @param[in]  position_steps      Target position in steps.
 * @param[in]  speed_steps_per_sec Target speed in steps per second.
 * @param[in]  accel               Start/stop smoothness (0 to 254).
 */
static void pack_motion_block(uint8_t out_block[MOTION_BLOCK_LEN],
                              int16_t position_steps,
                              uint16_t speed_steps_per_sec,
                              uint8_t accel)
{
    uint16_t raw_pos = pack_signed_15bit(position_steps);

    out_block[0] = accel;
    out_block[1] = (uint8_t)(raw_pos & 0xFFU);
    out_block[2] = (uint8_t)((raw_pos >> 8U) & 0xFFU);
    out_block[3] = 0U; /* Goal time low byte (unused when speed is set) */
    out_block[4] = 0U; /* Goal time high byte */
    out_block[5] = (uint8_t)(speed_steps_per_sec & 0xFFU);
    out_block[6] = (uint8_t)((speed_steps_per_sec >> 8U) & 0xFFU);
}

/* ---- Public API ---- */

st3215_status_t st3215_init(st3215_bus_t *bus,
                              UART_HandleTypeDef *huart,
                              uint32_t timeout_ms)
{
    if ((bus == NULL) || (huart == NULL))
    {
        return ST3215_ERR_INVALID_ARG;
    }

    bus->huart            = huart;
    bus->timeout_ms       = (timeout_ms == 0U) ? ST3215_DEFAULT_TIMEOUT_MS : timeout_ms;
    bus->last_error_flags = 0U;

    __HAL_UART_CLEAR_OREFLAG(bus->huart);
    (void)__HAL_UART_FLUSH_DRREGISTER(bus->huart);

    return ST3215_OK;
}

st3215_status_t st3215_ping(st3215_bus_t *bus, uint8_t id)
{
    if ((bus == NULL) || (bus->huart == NULL) || (id > ST3215_MAX_ID))
    {
        return ST3215_ERR_INVALID_ARG;
    }

    uint8_t packet[6];
    packet[0] = HEADER_BYTE;
    packet[1] = HEADER_BYTE;
    packet[2] = id;
    packet[3] = 2U; /* Length = instruction + checksum */
    packet[4] = INST_PING;
    packet[5] = calc_checksum(&packet[2], 3U);

    st3215_status_t status = send_packet(bus, packet, (uint16_t)sizeof(packet));
    if (status != ST3215_OK)
    {
        return status;
    }

    return recv_reply(bus, id, NULL, 0U);
}

st3215_status_t st3215_read_regs(st3215_bus_t *bus,
                                   uint8_t id,
                                   uint8_t start_reg,
                                   uint8_t *out_data,
                                   uint8_t len)
{
    if ((bus == NULL) || (bus->huart == NULL) || (id > ST3215_MAX_ID) ||
        (out_data == NULL) || (len == 0U) || (len > MAX_REG_IO))
    {
        return ST3215_ERR_INVALID_ARG;
    }

    uint8_t packet[8];
    packet[0] = HEADER_BYTE;
    packet[1] = HEADER_BYTE;
    packet[2] = id;
    packet[3] = 4U; /* Length = instruction + start_reg + read_len + checksum */
    packet[4] = INST_READ;
    packet[5] = start_reg;
    packet[6] = len;
    packet[7] = calc_checksum(&packet[2], 5U);

    st3215_status_t status = send_packet(bus, packet, (uint16_t)sizeof(packet));
    if (status != ST3215_OK)
    {
        return status;
    }

    return recv_reply(bus, id, out_data, len);
}

st3215_status_t st3215_write_regs(st3215_bus_t *bus,
                                    uint8_t id,
                                    uint8_t start_reg,
                                    const uint8_t *data,
                                    uint8_t len)
{
    if ((bus == NULL) || (bus->huart == NULL) ||
        ((id > ST3215_MAX_ID) && (id != ST3215_BROADCAST_ID)) ||
        (data == NULL) || (len == 0U) || (len > MAX_REG_IO))
    {
        return ST3215_ERR_INVALID_ARG;
    }

    uint8_t packet[7U + MAX_REG_IO];
    packet[0] = HEADER_BYTE;
    packet[1] = HEADER_BYTE;
    packet[2] = id;
    packet[3] = (uint8_t)(len + 3U); /* instruction + start_reg + data + checksum */
    packet[4] = INST_WRITE;
    packet[5] = start_reg;

    memcpy(&packet[6], data, len);
    packet[6U + len] = calc_checksum(&packet[2], (uint16_t)(4U + len));

    st3215_status_t status = send_packet(bus, packet, (uint16_t)(7U + len));
    if (status != ST3215_OK)
    {
        return status;
    }

    /* Servos do not send a reply to broadcast packets */
    if (id == ST3215_BROADCAST_ID)
    {
        return ST3215_OK;
    }

    return recv_reply(bus, id, NULL, 0U);
}

st3215_status_t st3215_set_torque(st3215_bus_t *bus,
                                    uint8_t id,
                                    st3215_torque_mode_t mode)
{
    uint8_t value = (uint8_t)mode;
    return st3215_write_regs(bus, id, REG_TORQUE_ENABLE, &value, 1U);
}

st3215_status_t st3215_set_position(st3215_bus_t *bus,
                                      uint8_t id,
                                      int16_t position_steps,
                                      uint16_t speed_steps_per_sec,
                                      uint8_t accel)
{
    uint8_t block[MOTION_BLOCK_LEN];
    pack_motion_block(block, position_steps, speed_steps_per_sec, accel);

    return st3215_write_regs(bus, id, REG_ACCEL, block, MOTION_BLOCK_LEN);
}

st3215_status_t st3215_sync_set_positions(st3215_bus_t *bus,
                                            const st3215_sync_target_t *targets,
                                            uint8_t count)
{
    if ((bus == NULL) || (bus->huart == NULL) || (targets == NULL) ||
        (count == 0U) || (count > ST3215_MAX_SYNC_SERVOS))
    {
        return ST3215_ERR_INVALID_ARG;
    }

    uint8_t  packet[MAX_TX_PACKET_SIZE];
    uint16_t param_len = (uint16_t)(count * (1U + MOTION_BLOCK_LEN));

    packet[0] = HEADER_BYTE;
    packet[1] = HEADER_BYTE;
    packet[2] = ST3215_BROADCAST_ID;
    packet[3] = (uint8_t)(param_len + 4U); /* instruction + start_reg + block_len + data + checksum */
    packet[4] = INST_SYNC_WRITE;
    packet[5] = REG_ACCEL;
    packet[6] = MOTION_BLOCK_LEN;

    uint16_t offset = 7U;
    for (uint8_t i = 0U; i < count; i++)
    {
        if (targets[i].id > ST3215_MAX_ID)
        {
            return ST3215_ERR_INVALID_ARG;
        }

        packet[offset++] = targets[i].id;
        pack_motion_block(&packet[offset],
                          targets[i].position_steps,
                          targets[i].speed_steps_per_sec,
                          targets[i].accel);
        offset += MOTION_BLOCK_LEN;
    }

    packet[offset] = calc_checksum(&packet[2], (uint16_t)(offset - 2U));
    offset++;

    return send_packet(bus, packet, offset);
}

st3215_status_t st3215_read_feedback(st3215_bus_t *bus,
                                       uint8_t id,
                                       st3215_feedback_t *out_feedback)
{
    if (out_feedback == NULL)
    {
        return ST3215_ERR_INVALID_ARG;
    }

    uint8_t          raw[FEEDBACK_BLOCK_LEN];
    st3215_status_t status = st3215_read_regs(bus,
                                                id,
                                                REG_PRESENT_POS_L,
                                                raw,
                                                FEEDBACK_BLOCK_LEN);

    if ((status != ST3215_OK) && (status != ST3215_ERR_SERVO_FAULT))
    {
        return status;
    }

    uint16_t raw_pos   = (uint16_t)((uint16_t)raw[0]  | ((uint16_t)raw[1]  << 8U));
    uint16_t raw_speed = (uint16_t)((uint16_t)raw[2]  | ((uint16_t)raw[3]  << 8U));
    uint16_t raw_load  = (uint16_t)((uint16_t)raw[4]  | ((uint16_t)raw[5]  << 8U));
    uint16_t raw_curr  = (uint16_t)((uint16_t)raw[13] | ((uint16_t)raw[14] << 8U));

    out_feedback->position_steps      = unpack_signed_15bit(raw_pos);
    out_feedback->speed_steps_per_sec = unpack_signed_15bit(raw_speed);
    out_feedback->load_permille       = unpack_signed_10bit(raw_load);
    out_feedback->voltage_mv          = (uint16_t)raw[6] * 100U; /* 0.1 V per unit */
    out_feedback->temperature_c       = raw[7];
    out_feedback->error_flags         = raw[9];
    out_feedback->is_moving           = (raw[10] != 0U);
    out_feedback->current_ma          = (uint16_t)(((uint32_t)raw_curr * 13U) / 2U); /* 6.5 mA per unit */

    return status;
}

st3215_status_t st3215_read_position(st3215_bus_t *bus,
                                       uint8_t id,
                                       int16_t *out_position_steps)
{
    if (out_position_steps == NULL)
    {
        return ST3215_ERR_INVALID_ARG;
    }

    uint8_t          raw[2] = {0U, 0U};
    st3215_status_t status = st3215_read_regs(bus, id, REG_PRESENT_POS_L, raw, 2U);

    if ((status == ST3215_OK) || (status == ST3215_ERR_SERVO_FAULT))
    {
        uint16_t raw_pos    = (uint16_t)((uint16_t)raw[0] | ((uint16_t)raw[1] << 8U));
        *out_position_steps = unpack_signed_15bit(raw_pos);
    }

    return status;
}

st3215_status_t st3215_calibrate_center(st3215_bus_t *bus, uint8_t id)
{
    if (id > ST3215_MAX_ID)
    {
        return ST3215_ERR_INVALID_ARG;
    }

    return st3215_set_torque(bus, id, ST3215_TORQUE_CALIBRATE_CENTER);
}

st3215_status_t st3215_set_eeprom_lock(st3215_bus_t *bus,
                                         uint8_t id,
                                         bool locked)
{
    uint8_t value = locked ? 1U : 0U;
    return st3215_write_regs(bus, id, REG_LOCK, &value, 1U);
}

st3215_status_t st3215_set_mode(st3215_bus_t *bus,
                                  uint8_t id,
                                  st3215_mode_t mode)
{
    if (id > ST3215_MAX_ID)
    {
        return ST3215_ERR_INVALID_ARG;
    }

    st3215_status_t status = st3215_set_eeprom_lock(bus, id, false);
    if (status != ST3215_OK)
    {
        return status;
    }

    uint8_t value = (uint8_t)mode;
    status = st3215_write_regs(bus, id, REG_MODE, &value, 1U);
    (void)st3215_set_eeprom_lock(bus, id, true);

    return status;
}

st3215_status_t st3215_set_angle_limits(st3215_bus_t *bus,
                                          uint8_t id,
                                          uint16_t min_steps,
                                          uint16_t max_steps)
{
    if ((id > ST3215_MAX_ID) || (min_steps > ST3215_MAX_STEPS) || (max_steps > ST3215_MAX_STEPS))
    {
        return ST3215_ERR_INVALID_ARG;
    }

    st3215_status_t status = st3215_set_eeprom_lock(bus, id, false);
    if (status != ST3215_OK)
    {
        return status;
    }

    uint8_t limits[4] = {
        (uint8_t)(min_steps & 0xFFU),
        (uint8_t)((min_steps >> 8U) & 0xFFU),
        (uint8_t)(max_steps & 0xFFU),
        (uint8_t)((max_steps >> 8U) & 0xFFU),
    };

    status = st3215_write_regs(bus, id, REG_MIN_ANGLE_L, limits, 4U);
    (void)st3215_set_eeprom_lock(bus, id, true);

    return status;
}

st3215_status_t st3215_set_id(st3215_bus_t *bus,
                                uint8_t old_id,
                                uint8_t new_id)
{
    if ((old_id > ST3215_MAX_ID) || (new_id > ST3215_MAX_ID))
    {
        return ST3215_ERR_INVALID_ARG;
    }

    st3215_status_t status = st3215_set_eeprom_lock(bus, old_id, false);
    if (status != ST3215_OK)
    {
        return status;
    }

    status = st3215_write_regs(bus, old_id, REG_ID, &new_id, 1U);
    if (status != ST3215_OK)
    {
        (void)st3215_set_eeprom_lock(bus, old_id, true);
        return status;
    }

    /* Servo answers on new_id right after the ID register is written */
    return st3215_set_eeprom_lock(bus, new_id, true);
}

int16_t st3215_deg_x10_to_steps(int16_t deg_x10)
{
    if (deg_x10 <= 0)
    {
        return (int16_t)ST3215_MIN_STEPS;
    }

    if (deg_x10 >= 3600)
    {
        return (int16_t)ST3215_MAX_STEPS;
    }

    int32_t steps = (((int32_t)deg_x10 * (int32_t)ST3215_STEPS_PER_TURN) + 1800) / 3600;
    if (steps > (int32_t)ST3215_MAX_STEPS)
    {
        steps = (int32_t)ST3215_MAX_STEPS;
    }

    return (int16_t)steps;
}

int16_t st3215_steps_to_deg_x10(int16_t steps)
{
    int32_t scaled = (int32_t)steps * 3600;
    int32_t half   = (int32_t)(ST3215_STEPS_PER_TURN / 2U);

    if (scaled >= 0)
    {
        return (int16_t)((scaled + half) / (int32_t)ST3215_STEPS_PER_TURN);
    }

    return (int16_t)((scaled - half) / (int32_t)ST3215_STEPS_PER_TURN);
}

uint16_t st3215_deg_per_sec_to_steps(uint16_t speed_deg_per_sec)
{
    if (speed_deg_per_sec == 0U)
    {
        return 0U;
    }

    uint32_t steps_per_sec = (((uint32_t)speed_deg_per_sec * ST3215_STEPS_PER_TURN) + 180U) / 360U;
    if (steps_per_sec > 32767U)
    {
        steps_per_sec = 32767U;
    }

    return (uint16_t)steps_per_sec;
}
