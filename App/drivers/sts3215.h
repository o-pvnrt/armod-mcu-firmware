/**
 * @file sts3215.h
 * @brief Driver for the Feetech STS3215 serial bus servo over STM32 HAL UART.
 *
 * Supports half-duplex TTL serial communication (default 1 Mbps, 8N1) using
 * either STM32 single-wire Half-Duplex mode, an external TX-enable GPIO pin,
 * or an auto-direction buffer circuit.
 */

#ifndef STS3215_H
#define STS3215_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Frame start byte (sent twice: 0xFF, 0xFF). */
#define STS3215_HEADER_BYTE         0xFFU

/** @brief Broadcast ID that addresses all servos on the bus (no reply sent). */
#define STS3215_BROADCAST_ID        0xFEU

/** @brief Highest valid individual servo ID (valid range: 0 to 253). */
#define STS3215_MAX_ID              253U

/** @brief Number of encoder steps in one full 360-degree turn (12-bit sensor). */
#define STS3215_STEPS_PER_REV       4096U

/** @brief Lowest absolute position step in angle servo mode (0 deg). */
#define STS3215_POS_MIN             0U

/** @brief Highest absolute position step in angle servo mode (~359.9 deg). */
#define STS3215_POS_MAX             4095U

/** @brief Middle (neutral) position step (180 deg). */
#define STS3215_POS_CENTER          2048U

/** @brief Default UART read/write timeout in ms when 0 is passed to init. */
#define STS3215_DEFAULT_TIMEOUT_MS  10U

/** @brief Maximum number of servos allowed in one sync-write call. */
#define STS3215_MAX_SYNC_SERVOS     16U

/* ---- Protocol Instruction Codes ---- */

/** @brief Check if a servo is online and responding. */
#define STS3215_INST_PING           0x01U

/** @brief Read one or more registers from a servo. */
#define STS3215_INST_READ           0x02U

/** @brief Write one or more registers to a servo immediately. */
#define STS3215_INST_WRITE          0x03U

/** @brief Queue a register write to run later on ACTION. */
#define STS3215_INST_REG_WRITE      0x04U

/** @brief Run all queued REG_WRITE commands. */
#define STS3215_INST_ACTION         0x05U

/** @brief Reset servo registers to factory defaults. */
#define STS3215_INST_RESET          0x06U

/** @brief Read the same registers from multiple servos in one command. */
#define STS3215_INST_SYNC_READ      0x82U

/** @brief Write the same register block to multiple servos in one packet. */
#define STS3215_INST_SYNC_WRITE     0x83U

/* ---- EEPROM Register Addresses (Saved Across Power Off) ---- */

/** @brief Model number low byte (2 bytes, read-only). */
#define STS3215_REG_MODEL_L         0x03U

/** @brief Servo bus ID (1 byte, 0 to 253). */
#define STS3215_REG_ID              0x05U

/** @brief Baud rate code (1 byte: 0=1M, 1=500k, 2=250k, 4=115200, 7=38400). */
#define STS3215_REG_BAUD_RATE       0x06U

/** @brief Reply delay time (1 byte, 2 us per unit). */
#define STS3215_REG_RETURN_DELAY    0x07U

/** @brief Reply level (1 byte: 0=none, 1=read only, 2=all). */
#define STS3215_REG_RESPONSE_LEVEL  0x08U

/** @brief Minimum angle limit low byte (2 bytes, 0 to 4095). */
#define STS3215_REG_MIN_ANGLE_L     0x09U

/** @brief Maximum angle limit low byte (2 bytes, 0 to 4095). */
#define STS3215_REG_MAX_ANGLE_L     0x0BU

/** @brief Maximum temperature limit in deg C (1 byte). */
#define STS3215_REG_MAX_TEMP        0x0DU

/** @brief Maximum input voltage limit in 0.1 V units (1 byte). */
#define STS3215_REG_MAX_VOLTAGE     0x0EU

/** @brief Minimum input voltage limit in 0.1 V units (1 byte). */
#define STS3215_REG_MIN_VOLTAGE     0x0FU

/** @brief Maximum torque limit low byte (2 bytes, 0 to 1000). */
#define STS3215_REG_MAX_TORQUE_L    0x10U

/** @brief Position zero/middle offset low byte (2 bytes). */
#define STS3215_REG_OFFSET_L        0x1FU

/** @brief Operating mode (1 byte: see sts3215_mode_t). */
#define STS3215_REG_MODE            0x21U

/* ---- SRAM Control Register Addresses (Lost on Power Off) ---- */

/** @brief Torque enable / middle-calibration register (1 byte). */
#define STS3215_REG_TORQUE_ENABLE   0x28U

/** @brief Acceleration setting (1 byte: 0=max, 1..254=ramp in 100 steps/s^2). */
#define STS3215_REG_ACC             0x29U

/** @brief Target position low byte (2 bytes, little-endian). */
#define STS3215_REG_GOAL_POS_L      0x2AU

/** @brief Target move time low byte in ms (2 bytes, little-endian). */
#define STS3215_REG_GOAL_TIME_L     0x2CU

/** @brief Target speed low byte in steps/s (2 bytes, little-endian). */
#define STS3215_REG_GOAL_SPEED_L    0x2EU

/** @brief Active torque limit low byte (2 bytes, 0 to 1000). */
#define STS3215_REG_TORQUE_LIMIT_L  0x30U

/** @brief EEPROM write lock (1 byte: 0=unlocked, 1=locked). */
#define STS3215_REG_LOCK            0x37U

/* ---- SRAM Feedback Register Addresses (Read-Only) ---- */

/** @brief Present position low byte (2 bytes). */
#define STS3215_REG_PRESENT_POS_L   0x38U

/** @brief Present speed low byte (2 bytes, sign bit 15). */
#define STS3215_REG_PRESENT_SPEED_L 0x3AU

/** @brief Present load low byte (2 bytes, 0..1000, sign bit 10). */
#define STS3215_REG_PRESENT_LOAD_L  0x3CU

/** @brief Present input voltage (1 byte, 0.1 V per unit). */
#define STS3215_REG_PRESENT_VOLT    0x3EU

/** @brief Present temperature in deg C (1 byte). */
#define STS3215_REG_PRESENT_TEMP    0x3FU

/** @brief Async write pending flag (1 byte). */
#define STS3215_REG_ASYNC_FLAG      0x40U

/** @brief Hardware protection/error bitmask (1 byte). */
#define STS3215_REG_HW_ERROR        0x41U

/** @brief Moving flag (1 byte: 1=moving, 0=stopped). */
#define STS3215_REG_MOVING          0x42U

/** @brief Present motor current low byte (2 bytes, 6.5 mA per unit). */
#define STS3215_REG_PRESENT_CURR_L  0x45U

/* ---- Hardware Error Flag Bits (Register 0x41 / Status Error Byte) ---- */

/** @brief Input voltage is outside the allowed range. */
#define STS3215_ERR_VOLTAGE         (1U << 0)

/** @brief Magnetic angle sensor error. */
#define STS3215_ERR_SENSOR          (1U << 1)

/** @brief Servo is too hot (overheat protection active). */
#define STS3215_ERR_OVERHEAT        (1U << 2)

/** @brief Motor current stayed too high (overcurrent protection active). */
#define STS3215_ERR_OVERCURRENT     (1U << 3)

/** @brief Motor stalled under heavy load (overload protection active). */
#define STS3215_ERR_OVERLOAD        (1U << 5)



/**
 * @brief Return codes for STS3215 driver functions.
 */
typedef enum
{
    STS3215_OK = 0,          /**< Command succeeded with no errors. */
    STS3215_ERR_INVALID_ARG, /**< One or more input arguments were invalid. */
    STS3215_ERR_TX,          /**< Failed to send bytes over UART. */
    STS3215_ERR_TIMEOUT,     /**< Servo did not reply within the timeout. */
    STS3215_ERR_BAD_PACKET,  /**< Reply had a wrong ID or invalid length. */
    STS3215_ERR_BAD_CHECKSUM,/**< Reply checksum did not match. */
    STS3215_ERR_SERVO_FAULT, /**< Servo replied with a non-zero hardware fault byte. */
} sts3215_status_t;



/**
 * @brief Values written to the torque register (`0x28`).
 */
typedef enum
{
    STS3215_TORQUE_OFF           = 0U,   /**< Motor output off (shaft moves freely). */
    STS3215_TORQUE_ON            = 1U,   /**< Motor output on (holds target angle). */
    STS3215_TORQUE_DAMPING       = 2U,   /**< Soft electrical braking without holding. */
    STS3215_TORQUE_CALIBRATE_MID = 128U, /**< Sets current angle as middle (2048). */
} sts3215_torque_mode_t;



/**
 * @brief Servo operating modes stored in EEPROM register `0x21`.
 */
typedef enum
{
    STS3215_MODE_SERVO        = 0U, /**< Absolute angle servo mode (0 to 360 deg). */
    STS3215_MODE_SPEED_CLOSED = 1U, /**< Closed-loop constant-speed motor mode. */
    STS3215_MODE_SPEED_OPEN   = 2U, /**< Open-loop PWM motor mode. */
    STS3215_MODE_STEP         = 3U, /**< Relative step movement mode. */
} sts3215_mode_t;



/**
 * @brief Bus handle describing the UART and half-duplex control for STS3215 servos.
 */
typedef struct
{
    UART_HandleTypeDef *huart;            /**< STM32 HAL UART handle wired to the servo bus. */
    GPIO_TypeDef       *dir_port;         /**< Optional TX-enable GPIO port (NULL if unused). */
    uint16_t            dir_pin;          /**< Optional TX-enable GPIO pin mask. */
    bool                half_duplex;      /**< True when using STM32 single-wire Half-Duplex UART. */
    uint32_t            timeout_ms;       /**< UART send/receive timeout in ms. */
    uint8_t             last_servo_error; /**< Error byte from the last servo reply. */
} sts3215_bus_t;



/**
 * @brief Decoded live feedback read from a single servo.
 */
typedef struct
{
    int16_t  position;       /**< Current position in steps (0..4095 in servo mode). */
    int16_t  speed;          /**< Current speed in steps/s (signed). */
    int16_t  load;           /**< Current load (-1000 to +1000, in 0.1% of max torque). */
    uint16_t voltage_mv;     /**< Input supply voltage in millivolts. */
    uint8_t  temperature_c;  /**< Internal temperature in degrees Celsius. */
    uint16_t current_ma;     /**< Motor current draw in milliamps (6.5 mA/step). */
    bool     moving;         /**< True while the servo is still moving. */
    uint8_t  hw_error;       /**< Bitmask of active `STS3215_ERR_*` flags. */
} sts3215_feedback_t;



/**
 * @brief Target motion entry for one servo inside a sync-write command.
 */
typedef struct
{
    uint8_t  id;       /**< Target servo ID (0 to 253). */
    int16_t  position; /**< Target position in steps (0..4095 in servo mode). */
    uint16_t speed;    /**< Move speed in steps/s (0 means maximum speed). */
    uint8_t  acc;      /**< Acceleration ramp (0 means instant, 1..254 smoother). */
} sts3215_sync_cmd_t;



/**
 * @brief Sets up an STS3215 bus handle.
 *
 * Saves the UART handle, half-duplex mode, optional direction GPIO pin, and
 * timeout. Sets the direction pin LOW (receive mode) if one is provided.
 *
 * @param[out] bus         Pointer to the bus handle to fill in.
 * @param[in]  huart       Pointer to an already-initialized STM32 HAL UART handle.
 * @param[in]  half_duplex Set true if the UART is initialized in STM32 Half-Duplex mode.
 * @param[in]  dir_port    Optional TX-enable GPIO port (pass NULL if not used).
 * @param[in]  dir_pin     Optional TX-enable GPIO pin (ignored if @p dir_port is NULL).
 * @param[in]  timeout_ms  UART timeout in ms (pass 0 to use STS3215_DEFAULT_TIMEOUT_MS).
 * @return STS3215_OK on success, or STS3215_ERR_INVALID_ARG if @p bus or @p huart is NULL.
 */
sts3215_status_t sts3215_init(sts3215_bus_t *bus,
                              UART_HandleTypeDef *huart,
                              bool half_duplex,
                              GPIO_TypeDef *dir_port,
                              uint16_t dir_pin,
                              uint32_t timeout_ms);



/**
 * @brief Sends a PING packet to check if a servo is connected and responding.
 *
 * @param[in,out] bus Pointer to the bus handle.
 * @param[in]     id  Servo ID to check (0 to 253).
 * @return STS3215_OK if the servo replied with no faults, or an error status.
 */
sts3215_status_t sts3215_ping(sts3215_bus_t *bus, uint8_t id);



/**
 * @brief Reads one or more consecutive registers from a servo.
 *
 * @param[in,out] bus       Pointer to the bus handle.
 * @param[in]     id        Servo ID (0 to 253).
 * @param[in]     start_reg First register address to read.
 * @param[out]    out_data  Buffer where the read bytes will be stored.
 * @param[in]     len       Number of bytes to read (1 to 32).
 * @return STS3215_OK on success, STS3215_ERR_SERVO_FAULT if data was read but
 *         the servo reported a hardware fault, or another error status.
 */
sts3215_status_t sts3215_read_regs(sts3215_bus_t *bus,
                                   uint8_t id,
                                   uint8_t start_reg,
                                   uint8_t *out_data,
                                   uint8_t len);



/**
 * @brief Writes one or more consecutive registers to a servo.
 *
 * If @p id is STS3215_BROADCAST_ID, no status reply is expected.
 *
 * @param[in,out] bus       Pointer to the bus handle.
 * @param[in]     id        Servo ID (0 to 253, or STS3215_BROADCAST_ID).
 * @param[in]     start_reg First register address to write.
 * @param[in]     data      Bytes to write.
 * @param[in]     len       Number of bytes to write (1 to 32).
 * @return STS3215_OK on success, or an error status.
 */
sts3215_status_t sts3215_write_regs(sts3215_bus_t *bus,
                                    uint8_t id,
                                    uint8_t start_reg,
                                    const uint8_t *data,
                                    uint8_t len);



/**
 * @brief Sets a servo's torque state (off, on, damping, or middle calibration).
 *
 * @param[in,out] bus  Pointer to the bus handle.
 * @param[in]     id   Servo ID (0 to 253, or STS3215_BROADCAST_ID).
 * @param[in]     mode Desired torque mode.
 * @return STS3215_OK on success, or an error status.
 */
sts3215_status_t sts3215_set_torque(sts3215_bus_t *bus,
                                    uint8_t id,
                                    sts3215_torque_mode_t mode);



/**
 * @brief Commands a single servo to move to a target position.
 *
 * Writes acceleration, goal position, goal time (0), and goal speed in one
 * burst starting at register `0x29`.
 *
 * @param[in,out] bus      Pointer to the bus handle.
 * @param[in]     id       Servo ID (0 to 253, or STS3215_BROADCAST_ID).
 * @param[in]     position Target position in steps (0..4095 in servo mode,
 *                         or signed steps in multi-turn/step mode).
 * @param[in]     speed    Move speed in steps/s (0 means maximum speed).
 * @param[in]     acc      Acceleration ramp (0 means instant, 1..254 smoother).
 * @return STS3215_OK on success, or an error status.
 */
sts3215_status_t sts3215_set_position(sts3215_bus_t *bus,
                                      uint8_t id,
                                      int16_t position,
                                      uint16_t speed,
                                      uint8_t acc);



/**
 * @brief Commands multiple servos to move at the same time using SYNC_WRITE.
 *
 * Sends one broadcast packet (`0x83`) with acceleration, target position,
 * goal time (0), and target speed for every servo in @p cmds.
 *
 * @param[in,out] bus   Pointer to the bus handle.
 * @param[in]     cmds  Array of target commands (one entry per servo).
 * @param[in]     count Number of entries in @p cmds (1 to STS3215_MAX_SYNC_SERVOS).
 * @return STS3215_OK if the packet was sent, or an error status.
 */
sts3215_status_t sts3215_sync_set_positions(sts3215_bus_t *bus,
                                            const sts3215_sync_cmd_t *cmds,
                                            uint8_t count);



/**
 * @brief Calibrates the servo's current shaft position as the middle (2048).
 *
 * Writes `128` to register `0x28` as specified in the STS3215 datasheet.
 *
 * @param[in,out] bus Pointer to the bus handle.
 * @param[in]     id  Servo ID (0 to 253).
 * @return STS3215_OK on success, or an error status.
 */
sts3215_status_t sts3215_calibrate_middle(sts3215_bus_t *bus, uint8_t id);



/**
 * @brief Reads all live feedback values from a servo in a single bus read.
 *
 * Reads registers `0x38` through `0x46` (15 bytes) and fills @p out_fb with
 * position, speed, load, voltage, temperature, moving flag, hardware error
 * flags, and current draw. Even if STS3215_ERR_SERVO_FAULT is returned,
 * @p out_fb is still populated with the decoded values.
 *
 * @param[in,out] bus    Pointer to the bus handle.
 * @param[in]     id     Servo ID (0 to 253).
 * @param[out]    out_fb Struct where the decoded feedback will be stored.
 * @return STS3215_OK on success, STS3215_ERR_SERVO_FAULT if the servo has an
 *         active hardware fault, or another error status.
 */
sts3215_status_t sts3215_read_feedback(sts3215_bus_t *bus,
                                       uint8_t id,
                                       sts3215_feedback_t *out_fb);



/**
 * @brief Reads only the current position of a servo.
 *
 * @param[in,out] bus     Pointer to the bus handle.
 * @param[in]     id      Servo ID (0 to 253).
 * @param[out]    out_pos Where to store the position in steps.
 * @return STS3215_OK on success, or an error status.
 */
sts3215_status_t sts3215_read_position(sts3215_bus_t *bus,
                                       uint8_t id,
                                       int16_t *out_pos);



/**
 * @brief Locks or unlocks the servo's EEPROM so settings can be saved.
 *
 * @param[in,out] bus    Pointer to the bus handle.
 * @param[in]     id     Servo ID (0 to 253).
 * @param[in]     locked Pass false to unlock EEPROM writes, true to lock them.
 * @return STS3215_OK on success, or an error status.
 */
sts3215_status_t sts3215_set_eeprom_lock(sts3215_bus_t *bus,
                                         uint8_t id,
                                         bool locked);



/**
 * @brief Changes a servo's operating mode in EEPROM.
 *
 * Automatically unlocks EEPROM, writes the mode, and locks EEPROM back.
 *
 * @param[in,out] bus  Pointer to the bus handle.
 * @param[in]     id   Servo ID (0 to 253).
 * @param[in]     mode Desired operating mode (servo, speed, or step).
 * @return STS3215_OK on success, or an error status.
 */
sts3215_status_t sts3215_set_mode(sts3215_bus_t *bus,
                                  uint8_t id,
                                  sts3215_mode_t mode);



/**
 * @brief Sets the minimum and maximum angle limits in EEPROM.
 *
 * Set both @p min_pos and @p max_pos to 0 to enable multi-turn mode.
 * Automatically unlocks and re-locks EEPROM.
 *
 * @param[in,out] bus     Pointer to the bus handle.
 * @param[in]     id      Servo ID (0 to 253).
 * @param[in]     min_pos Minimum allowed step (0 to 4095).
 * @param[in]     max_pos Maximum allowed step (0 to 4095).
 * @return STS3215_OK on success, or an error status.
 */
sts3215_status_t sts3215_set_angle_limits(sts3215_bus_t *bus,
                                          uint8_t id,
                                          uint16_t min_pos,
                                          uint16_t max_pos);



/**
 * @brief Changes a servo's bus ID in EEPROM.
 *
 * Automatically unlocks EEPROM on @p old_id, writes @p new_id, and locks
 * EEPROM back using @p new_id.
 *
 * @param[in,out] bus    Pointer to the bus handle.
 * @param[in]     old_id Current servo ID (0 to 253).
 * @param[in]     new_id New servo ID to assign (0 to 253).
 * @return STS3215_OK on success, or an error status.
 */
sts3215_status_t sts3215_set_id(sts3215_bus_t *bus,
                                uint8_t old_id,
                                uint8_t new_id);



/**
 * @brief Converts an angle in tenths of a degree to servo steps.
 *
 * Maps 0 to 3600 (0.0 to 360.0 deg) onto 0 to 4095 steps, clamping values
 * outside that range.
 *
 * @param[in] deg_x10 Angle in tenths of a degree (for example, 1800 = 180.0 deg).
 * @return Servo position in steps (0 to 4095).
 */
int16_t sts3215_deg_x10_to_pos(int16_t deg_x10);



/**
 * @brief Converts servo steps into tenths of a degree.
 *
 * @param[in] pos Position in steps (for example, 2048 = 1800 = 180.0 deg).
 * @return Angle in tenths of a degree.
 */
int16_t sts3215_pos_to_deg_x10(int16_t pos);



/**
 * @brief Converts speed from degrees per second to servo steps per second.
 *
 * @param[in] speed_dps Speed in degrees per second (0 returns 0 = max speed).
 * @return Speed in steps per second (0 to 32767).
 */
uint16_t sts3215_dps_to_speed(uint16_t speed_dps);

#ifdef __cplusplus
}
#endif

#endif /* STS3215_H */
