/**
 * @file sts3215.c
 * @brief Feetech STS3215 half-duplex UART protocol and register driver.
 */

#include "sts3215.h"

#include <string.h>

/** @brief Maximum register bytes per single READ or WRITE call. */
#define STS3215_MAX_REG_IO          32U

/** @brief Size in bytes of the contiguous feedback block (0x38 to 0x46). */
#define STS3215_FEEDBACK_BLOCK_LEN  15U

/** @brief Bytes written per servo in a motion command (ACC + POS + TIME + SPEED). */
#define STS3215_MOTION_BLOCK_LEN    7U

/** @brief Largest TX packet size (SYNC_WRITE for STS3215_MAX_SYNC_SERVOS). */
#define STS3215_MAX_TX_PACKET       (8U + (STS3215_MAX_SYNC_SERVOS * (1U + STS3215_MOTION_BLOCK_LEN)))

/**
 * @brief Computes the STS3215 packet checksum.
 *
 * Sums all bytes starting at ID through the last parameter and returns
 * the bitwise NOT of the low 8 bits.
 *
 * @param[in] data Pointer to the ID byte of the packet.
 * @param[in] len  Number of bytes from ID to the last parameter.
 * @return 8-bit packet checksum.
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
 * @brief Packs a signed 16-bit number into sign-magnitude format.
 *
 * Used by STS3215 registers where one bit holds the sign (for example bit 15
 * for speed/position) and the lower bits hold the size.
 *
 * @param[in] value    Signed value to encode.
 * @param[in] sign_bit Bit index of the sign bit (10 or 15).
 * @return Encoded 16-bit register value.
 */
static uint16_t encode_sign_mag(int16_t value, uint8_t sign_bit)
{
    uint16_t max_mag = (uint16_t)((1U << sign_bit) - 1U);
    uint32_t mag;
    bool     neg = (value < 0);

    if (neg)
    {
        mag = (uint32_t)(-(int32_t)value);
    }
    else
    {
        mag = (uint32_t)value;
    }

    if (mag > max_mag)
    {
        mag = max_mag;
    }

    return (uint16_t)(mag | (neg ? (1U << sign_bit) : 0U));
}

/**
 * @brief Unpacks a sign-magnitude register value into a signed 16-bit integer.
 *
 * @param[in] raw      Raw 16-bit value read from the servo.
 * @param[in] sign_bit Bit index of the sign bit (10 or 15).
 * @return Decoded signed integer.
 */
static int16_t decode_sign_mag(uint16_t raw, uint8_t sign_bit)
{
    uint16_t mask = (uint16_t)((1U << sign_bit) - 1U);
    int16_t  mag  = (int16_t)(raw & mask);

    if ((raw & (uint16_t)(1U << sign_bit)) != 0U)
    {
        return (int16_t)(-mag);
    }

    return mag;
}

/**
 * @brief Switches the bus into transmit mode before sending a packet.
 *
 * @param[in] bus Pointer to the bus handle.
 */
static void bus_enable_tx(const sts3215_bus_t *bus)
{
    if (bus->dir_port != NULL)
    {
        HAL_GPIO_WritePin(bus->dir_port, bus->dir_pin, GPIO_PIN_SET);
    }
    else if (bus->half_duplex)
    {
        (void)HAL_HalfDuplex_EnableTransmitter(bus->huart);
    }
}

/**
 * @brief Switches the bus back into receive mode and clears stale RX bytes.
 *
 * @param[in] bus Pointer to the bus handle.
 */
static void bus_enable_rx(const sts3215_bus_t *bus)
{
    if (bus->dir_port != NULL)
    {
        HAL_GPIO_WritePin(bus->dir_port, bus->dir_pin, GPIO_PIN_RESET);
    }
    else if (bus->half_duplex)
    {
        (void)HAL_HalfDuplex_EnableReceiver(bus->huart);
    }

    __HAL_UART_CLEAR_OREFLAG(bus->huart);
    (void)__HAL_UART_FLUSH_DRREGISTER(bus->huart);
}

/**
 * @brief Sends a raw packet over the servo bus and switches back to receive mode.
 *
 * @param[in] bus    Pointer to the bus handle.
 * @param[in] packet Complete packet bytes to send.
 * @param[in] len    Number of bytes to send.
 * @return STS3215_OK on success, or STS3215_ERR_TX if UART transmit failed.
 */
static sts3215_status_t bus_send_raw(const sts3215_bus_t *bus,
                                     const uint8_t *packet,
                                     uint16_t len)
{
    bus_enable_tx(bus);

    HAL_StatusTypeDef hal_status = HAL_UART_Transmit(bus->huart,
                                                     (uint8_t *)packet,
                                                     len,
                                                     bus->timeout_ms);

    bus_enable_rx(bus);

    return (hal_status == HAL_OK) ? STS3215_OK : STS3215_ERR_TX;
}

/**
 * @brief Reads one byte from UART while respecting a shared deadline.
 *
 * @param[in]  bus        Pointer to the bus handle.
 * @param[in]  start_tick HAL tick when the receive operation began.
 * @param[out] out_byte   Where to store the received byte.
 * @return STS3215_OK if a byte was read, or STS3215_ERR_TIMEOUT on timeout.
 */
static sts3215_status_t bus_read_byte(const sts3215_bus_t *bus,
                                      uint32_t start_tick,
                                      uint8_t *out_byte)
{
    uint32_t elapsed = HAL_GetTick() - start_tick;

    if (elapsed >= bus->timeout_ms)
    {
        return STS3215_ERR_TIMEOUT;
    }

    uint32_t remaining = bus->timeout_ms - elapsed;

    if (HAL_UART_Receive(bus->huart, out_byte, 1U, remaining) != HAL_OK)
    {
        return STS3215_ERR_TIMEOUT;
    }

    return STS3215_OK;
}

/**
 * @brief Receives and checks a status reply packet from a servo.
 *
 * Waits for the `0xFF 0xFF` header, reads ID, length, error byte, optional
 * parameter bytes, and checksum. Saves the servo's error byte in
 * `bus->last_servo_error`.
 *
 * @param[in,out] bus            Pointer to the bus handle.
 * @param[in]     expected_id    Servo ID expected to reply.
 * @param[out]    out_params     Buffer for reply parameter bytes (can be NULL if @p expected_len is 0).
 * @param[in]     expected_len   Expected number of parameter bytes in the reply.
 * @return STS3215_OK on success, STS3215_ERR_SERVO_FAULT if the servo reported
 *         a hardware fault, or a receive/check error status.
 */
static sts3215_status_t bus_recv_status(sts3215_bus_t *bus,
                                        uint8_t expected_id,
                                        uint8_t *out_params,
                                        uint8_t expected_len)
{
    uint32_t start_tick = HAL_GetTick();
    uint8_t  byte       = 0U;
    uint8_t  ff_count   = 0U;

    /* Find the 0xFF 0xFF packet header */
    while (ff_count < 2U)
    {
        sts3215_status_t st = bus_read_byte(bus, start_tick, &byte);
        if (st != STS3215_OK)
        {
            return st;
        }

        if (byte == STS3215_HEADER_BYTE)
        {
            ff_count++;
        }
        else
        {
            ff_count = 0U;
        }
    }

    /* Read ID, length, and error bytes */
    uint8_t hdr[3];
    for (uint8_t i = 0U; i < 3U; i++)
    {
        sts3215_status_t st = bus_read_byte(bus, start_tick, &hdr[i]);
        if (st != STS3215_OK)
        {
            return st;
        }
    }

    uint8_t rx_id  = hdr[0];
    uint8_t rx_len = hdr[1];
    uint8_t rx_err = hdr[2];

    if (rx_len < 2U)
    {
        return STS3215_ERR_BAD_PACKET;
    }

    uint8_t param_len = (uint8_t)(rx_len - 2U);
    if ((param_len > STS3215_MAX_REG_IO) || (param_len != expected_len))
    {
        return STS3215_ERR_BAD_PACKET;
    }

    /* Read parameter bytes and trailing checksum */
    uint8_t rx_buf[3U + STS3215_MAX_REG_IO];
    rx_buf[0] = rx_id;
    rx_buf[1] = rx_len;
    rx_buf[2] = rx_err;

    for (uint8_t i = 0U; i < param_len; i++)
    {
        sts3215_status_t st = bus_read_byte(bus, start_tick, &rx_buf[3U + i]);
        if (st != STS3215_OK)
        {
            return st;
        }
    }

    uint8_t rx_checksum = 0U;
    sts3215_status_t st = bus_read_byte(bus, start_tick, &rx_checksum);
    if (st != STS3215_OK)
    {
        return st;
    }

    uint8_t expected_cs = calc_checksum(rx_buf, (uint16_t)(3U + param_len));
    if (rx_checksum != expected_cs)
    {
        return STS3215_ERR_BAD_CHECKSUM;
    }

    if (rx_id != expected_id)
    {
        return STS3215_ERR_BAD_PACKET;
    }

    if ((param_len > 0U) && (out_params != NULL))
    {
        memcpy(out_params, &rx_buf[3], param_len);
    }

    bus->last_servo_error = rx_err;

    return (rx_err == 0U) ? STS3215_OK : STS3215_ERR_SERVO_FAULT;
}

/**
 * @brief Packs the 7-byte motion block (ACC, POS, TIME=0, SPEED) for one servo.
 *
 * @param[out] out_block Buffer of at least 7 bytes.
 * @param[in]  position  Target position in steps.
 * @param[in]  speed     Target speed in steps/s.
 * @param[in]  acc       Acceleration ramp (0..254).
 */
static void pack_motion_block(uint8_t out_block[STS3215_MOTION_BLOCK_LEN],
                              int16_t position,
                              uint16_t speed,
                              uint8_t acc)
{
    uint16_t raw_pos = encode_sign_mag(position, 15U);

    out_block[0] = acc;
    out_block[1] = (uint8_t)(raw_pos & 0xFFU);
    out_block[2] = (uint8_t)((raw_pos >> 8U) & 0xFFU);
    out_block[3] = 0U; /* Goal time low byte (unused when speed is set) */
    out_block[4] = 0U; /* Goal time high byte */
    out_block[5] = (uint8_t)(speed & 0xFFU);
    out_block[6] = (uint8_t)((speed >> 8U) & 0xFFU);
}

/* ---- Public API ---- */

sts3215_status_t sts3215_init(sts3215_bus_t *bus,
                              UART_HandleTypeDef *huart,
                              bool half_duplex,
                              GPIO_TypeDef *dir_port,
                              uint16_t dir_pin,
                              uint32_t timeout_ms)
{
    if ((bus == NULL) || (huart == NULL))
    {
        return STS3215_ERR_INVALID_ARG;
    }

    bus->huart            = huart;
    bus->dir_port         = dir_port;
    bus->dir_pin          = dir_pin;
    bus->half_duplex      = half_duplex;
    bus->timeout_ms       = (timeout_ms == 0U) ? STS3215_DEFAULT_TIMEOUT_MS : timeout_ms;
    bus->last_servo_error = 0U;

    bus_enable_rx(bus);

    return STS3215_OK;
}

sts3215_status_t sts3215_ping(sts3215_bus_t *bus, uint8_t id)
{
    if ((bus == NULL) || (bus->huart == NULL) || (id > STS3215_MAX_ID))
    {
        return STS3215_ERR_INVALID_ARG;
    }

    uint8_t pkt[6];
    pkt[0] = STS3215_HEADER_BYTE;
    pkt[1] = STS3215_HEADER_BYTE;
    pkt[2] = id;
    pkt[3] = 2U; /* Length = instruction + checksum */
    pkt[4] = STS3215_INST_PING;
    pkt[5] = calc_checksum(&pkt[2], 3U);

    sts3215_status_t st = bus_send_raw(bus, pkt, (uint16_t)sizeof(pkt));
    if (st != STS3215_OK)
    {
        return st;
    }

    return bus_recv_status(bus, id, NULL, 0U);
}

sts3215_status_t sts3215_read_regs(sts3215_bus_t *bus,
                                   uint8_t id,
                                   uint8_t start_reg,
                                   uint8_t *out_data,
                                   uint8_t len)
{
    if ((bus == NULL) || (bus->huart == NULL) || (id > STS3215_MAX_ID) ||
        (out_data == NULL) || (len == 0U) || (len > STS3215_MAX_REG_IO))
    {
        return STS3215_ERR_INVALID_ARG;
    }

    uint8_t pkt[8];
    pkt[0] = STS3215_HEADER_BYTE;
    pkt[1] = STS3215_HEADER_BYTE;
    pkt[2] = id;
    pkt[3] = 4U; /* Length = inst + start_reg + read_len + checksum */
    pkt[4] = STS3215_INST_READ;
    pkt[5] = start_reg;
    pkt[6] = len;
    pkt[7] = calc_checksum(&pkt[2], 5U);

    sts3215_status_t st = bus_send_raw(bus, pkt, (uint16_t)sizeof(pkt));
    if (st != STS3215_OK)
    {
        return st;
    }

    return bus_recv_status(bus, id, out_data, len);
}

sts3215_status_t sts3215_write_regs(sts3215_bus_t *bus,
                                    uint8_t id,
                                    uint8_t start_reg,
                                    const uint8_t *data,
                                    uint8_t len)
{
    if ((bus == NULL) || (bus->huart == NULL) ||
        ((id > STS3215_MAX_ID) && (id != STS3215_BROADCAST_ID)) ||
        (data == NULL) || (len == 0U) || (len > STS3215_MAX_REG_IO))
    {
        return STS3215_ERR_INVALID_ARG;
    }

    uint8_t pkt[7U + STS3215_MAX_REG_IO];
    pkt[0] = STS3215_HEADER_BYTE;
    pkt[1] = STS3215_HEADER_BYTE;
    pkt[2] = id;
    pkt[3] = (uint8_t)(len + 3U); /* inst + start_reg + data + checksum */
    pkt[4] = STS3215_INST_WRITE;
    pkt[5] = start_reg;

    memcpy(&pkt[6], data, len);

    uint16_t cs_len = (uint16_t)(4U + len);
    pkt[6U + len] = calc_checksum(&pkt[2], cs_len);

    sts3215_status_t st = bus_send_raw(bus, pkt, (uint16_t)(7U + len));
    if (st != STS3215_OK)
    {
        return st;
    }

    /* Servos do not reply to broadcast packets */
    if (id == STS3215_BROADCAST_ID)
    {
        return STS3215_OK;
    }

    return bus_recv_status(bus, id, NULL, 0U);
}

sts3215_status_t sts3215_set_torque(sts3215_bus_t *bus,
                                    uint8_t id,
                                    sts3215_torque_mode_t mode)
{
    uint8_t val = (uint8_t)mode;
    return sts3215_write_regs(bus, id, STS3215_REG_TORQUE_ENABLE, &val, 1U);
}

sts3215_status_t sts3215_set_position(sts3215_bus_t *bus,
                                      uint8_t id,
                                      int16_t position,
                                      uint16_t speed,
                                      uint8_t acc)
{
    uint8_t block[STS3215_MOTION_BLOCK_LEN];
    pack_motion_block(block, position, speed, acc);

    return sts3215_write_regs(bus, id, STS3215_REG_ACC, block, STS3215_MOTION_BLOCK_LEN);
}

sts3215_status_t sts3215_sync_set_positions(sts3215_bus_t *bus,
                                            const sts3215_sync_cmd_t *cmds,
                                            uint8_t count)
{
    if ((bus == NULL) || (bus->huart == NULL) || (cmds == NULL) ||
        (count == 0U) || (count > STS3215_MAX_SYNC_SERVOS))
    {
        return STS3215_ERR_INVALID_ARG;
    }

    uint8_t  pkt[STS3215_MAX_TX_PACKET];
    uint16_t param_len = (uint16_t)(count * (1U + STS3215_MOTION_BLOCK_LEN));

    pkt[0] = STS3215_HEADER_BYTE;
    pkt[1] = STS3215_HEADER_BYTE;
    pkt[2] = STS3215_BROADCAST_ID;
    pkt[3] = (uint8_t)(param_len + 4U); /* inst + start_reg + block_len + data + checksum */
    pkt[4] = STS3215_INST_SYNC_WRITE;
    pkt[5] = STS3215_REG_ACC;
    pkt[6] = STS3215_MOTION_BLOCK_LEN;

    uint16_t offset = 7U;
    for (uint8_t i = 0U; i < count; i++)
    {
        if (cmds[i].id > STS3215_MAX_ID)
        {
            return STS3215_ERR_INVALID_ARG;
        }

        pkt[offset++] = cmds[i].id;
        pack_motion_block(&pkt[offset], cmds[i].position, cmds[i].speed, cmds[i].acc);
        offset += STS3215_MOTION_BLOCK_LEN;
    }

    pkt[offset] = calc_checksum(&pkt[2], (uint16_t)(offset - 2U));
    offset++;

    return bus_send_raw(bus, pkt, offset);
}

sts3215_status_t sts3215_calibrate_middle(sts3215_bus_t *bus, uint8_t id)
{
    if (id > STS3215_MAX_ID)
    {
        return STS3215_ERR_INVALID_ARG;
    }

    return sts3215_set_torque(bus, id, STS3215_TORQUE_CALIBRATE_MID);
}

sts3215_status_t sts3215_read_feedback(sts3215_bus_t *bus,
                                       uint8_t id,
                                       sts3215_feedback_t *out_fb)
{
    if (out_fb == NULL)
    {
        return STS3215_ERR_INVALID_ARG;
    }

    uint8_t raw[STS3215_FEEDBACK_BLOCK_LEN];
    sts3215_status_t st = sts3215_read_regs(bus,
                                            id,
                                            STS3215_REG_PRESENT_POS_L,
                                            raw,
                                            STS3215_FEEDBACK_BLOCK_LEN);

    if ((st != STS3215_OK) && (st != STS3215_ERR_SERVO_FAULT))
    {
        return st;
    }

    uint16_t raw_pos   = (uint16_t)((uint16_t)raw[0]  | ((uint16_t)raw[1]  << 8U));
    uint16_t raw_speed = (uint16_t)((uint16_t)raw[2]  | ((uint16_t)raw[3]  << 8U));
    uint16_t raw_load  = (uint16_t)((uint16_t)raw[4]  | ((uint16_t)raw[5]  << 8U));
    uint16_t raw_curr  = (uint16_t)((uint16_t)raw[13] | ((uint16_t)raw[14] << 8U));

    out_fb->position      = decode_sign_mag(raw_pos, 15U);
    out_fb->speed         = decode_sign_mag(raw_speed, 15U);
    out_fb->load          = decode_sign_mag(raw_load, 10U);
    out_fb->voltage_mv    = (uint16_t)raw[6] * 100U; /* 0.1 V per unit */
    out_fb->temperature_c = raw[7];
    out_fb->hw_error      = raw[9];
    out_fb->moving        = (raw[10] != 0U);
    out_fb->current_ma    = (uint16_t)(((uint32_t)raw_curr * 13U) / 2U); /* 6.5 mA per unit */

    return st;
}

sts3215_status_t sts3215_read_position(sts3215_bus_t *bus,
                                       uint8_t id,
                                       int16_t *out_pos)
{
    if (out_pos == NULL)
    {
        return STS3215_ERR_INVALID_ARG;
    }

    uint8_t raw[2] = {0U, 0U};
    sts3215_status_t st = sts3215_read_regs(bus, id, STS3215_REG_PRESENT_POS_L, raw, 2U);

    if ((st == STS3215_OK) || (st == STS3215_ERR_SERVO_FAULT))
    {
        uint16_t raw_pos = (uint16_t)((uint16_t)raw[0] | ((uint16_t)raw[1] << 8U));
        *out_pos = decode_sign_mag(raw_pos, 15U);
    }

    return st;
}

sts3215_status_t sts3215_set_eeprom_lock(sts3215_bus_t *bus,
                                         uint8_t id,
                                         bool locked)
{
    uint8_t val = locked ? 1U : 0U;
    return sts3215_write_regs(bus, id, STS3215_REG_LOCK, &val, 1U);
}

sts3215_status_t sts3215_set_mode(sts3215_bus_t *bus,
                                  uint8_t id,
                                  sts3215_mode_t mode)
{
    if (id > STS3215_MAX_ID)
    {
        return STS3215_ERR_INVALID_ARG;
    }

    sts3215_status_t st = sts3215_set_eeprom_lock(bus, id, false);
    if (st != STS3215_OK)
    {
        return st;
    }

    uint8_t val = (uint8_t)mode;
    st = sts3215_write_regs(bus, id, STS3215_REG_MODE, &val, 1U);
    (void)sts3215_set_eeprom_lock(bus, id, true);

    return st;
}

sts3215_status_t sts3215_set_angle_limits(sts3215_bus_t *bus,
                                          uint8_t id,
                                          uint16_t min_pos,
                                          uint16_t max_pos)
{
    if ((id > STS3215_MAX_ID) || (min_pos > STS3215_POS_MAX) || (max_pos > STS3215_POS_MAX))
    {
        return STS3215_ERR_INVALID_ARG;
    }

    sts3215_status_t st = sts3215_set_eeprom_lock(bus, id, false);
    if (st != STS3215_OK)
    {
        return st;
    }

    uint8_t limits[4] = {
        (uint8_t)(min_pos & 0xFFU),
        (uint8_t)((min_pos >> 8U) & 0xFFU),
        (uint8_t)(max_pos & 0xFFU),
        (uint8_t)((max_pos >> 8U) & 0xFFU),
    };

    st = sts3215_write_regs(bus, id, STS3215_REG_MIN_ANGLE_L, limits, 4U);
    (void)sts3215_set_eeprom_lock(bus, id, true);

    return st;
}

sts3215_status_t sts3215_set_id(sts3215_bus_t *bus,
                                uint8_t old_id,
                                uint8_t new_id)
{
    if ((old_id > STS3215_MAX_ID) || (new_id > STS3215_MAX_ID))
    {
        return STS3215_ERR_INVALID_ARG;
    }

    sts3215_status_t st = sts3215_set_eeprom_lock(bus, old_id, false);
    if (st != STS3215_OK)
    {
        return st;
    }

    st = sts3215_write_regs(bus, old_id, STS3215_REG_ID, &new_id, 1U);
    if (st != STS3215_OK)
    {
        (void)sts3215_set_eeprom_lock(bus, old_id, true);
        return st;
    }

    /* Servo responds on new_id immediately after the ID register is updated */
    return sts3215_set_eeprom_lock(bus, new_id, true);
}

int16_t sts3215_deg_x10_to_pos(int16_t deg_x10)
{
    if (deg_x10 <= 0)
    {
        return (int16_t)STS3215_POS_MIN;
    }

    if (deg_x10 >= 3600)
    {
        return (int16_t)STS3215_POS_MAX;
    }

    int32_t pos = (((int32_t)deg_x10 * (int32_t)STS3215_STEPS_PER_REV) + 1800) / 3600;
    if (pos > (int32_t)STS3215_POS_MAX)
    {
        pos = (int32_t)STS3215_POS_MAX;
    }

    return (int16_t)pos;
}

int16_t sts3215_pos_to_deg_x10(int16_t pos)
{
    int32_t scaled = (int32_t)pos * 3600;
    int32_t half   = (int32_t)(STS3215_STEPS_PER_REV / 2U);

    if (scaled >= 0)
    {
        return (int16_t)((scaled + half) / (int32_t)STS3215_STEPS_PER_REV);
    }

    return (int16_t)((scaled - half) / (int32_t)STS3215_STEPS_PER_REV);
}

uint16_t sts3215_dps_to_speed(uint16_t speed_dps)
{
    if (speed_dps == 0U)
    {
        return 0U;
    }

    uint32_t steps_per_sec = (((uint32_t)speed_dps * STS3215_STEPS_PER_REV) + 180U) / 360U;
    if (steps_per_sec > 32767U)
    {
        steps_per_sec = 32767U;
    }

    return (uint16_t)steps_per_sec;
}
