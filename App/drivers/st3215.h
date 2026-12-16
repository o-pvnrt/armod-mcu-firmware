/**
 * @file st3215.h
 * @brief Driver for Feetech ST3215 serial bus servos using the Waveshare Bus Servo Adapter.
 *
 * Wiring note: Set the Waveshare adapter jumper to UART mode "A" and configure
 * the STM32 UART for 1,000,000 baud, 8 data bits, 1 stop bit, no parity.
 */

#ifndef ST3215_H
#define ST3215_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Broadcast ID that talks to all servos on the bus at once (no reply sent). */
#define ST3215_BROADCAST_ID        0xFEU

/** @brief Highest valid individual servo ID (valid range: 0 to 253). */
#define ST3215_MAX_ID              253U

/** @brief Number of encoder steps in one full 360-degree turn (12-bit sensor). */
#define ST3215_STEPS_PER_TURN      4096U

/** @brief Lowest absolute position step in angle servo mode (0.0 deg). */
#define ST3215_MIN_STEPS           0U

/** @brief Highest absolute position step in angle servo mode (~359.9 deg). */
#define ST3215_MAX_STEPS           4095U

/** @brief Center (neutral) position step (180.0 deg). */
#define ST3215_CENTER_STEPS        2048U

/** @brief Default UART wait time in ms when 0 is passed to st3215_init(). */
#define ST3215_DEFAULT_TIMEOUT_MS  10U

/** @brief Maximum number of servos allowed in one sync-write call. */
#define ST3215_MAX_SYNC_SERVOS     16U

/* ---- Hardware Error Flags (one bit per error) ---- */

/** @brief Input voltage is outside the allowed range. */
#define ST3215_ERROR_VOLTAGE       (1U << 0)

/** @brief Magnetic angle sensor error. */
#define ST3215_ERROR_SENSOR        (1U << 1)

/** @brief Servo is too hot (overheat protection active). */
#define ST3215_ERROR_OVERHEAT      (1U << 2)

/** @brief Motor current stayed too high (overcurrent protection active). */
#define ST3215_ERROR_OVERCURRENT   (1U << 3)

/** @brief Motor stalled under heavy load (overload protection active). */
#define ST3215_ERROR_OVERLOAD      (1U << 5)



/**
 * @brief Return codes for ST3215 driver functions.
 */
typedef enum
{
    ST3215_OK = 0,           /**< Command succeeded with no errors. */
    ST3215_ERR_INVALID_ARG,  /**< One or more input values were invalid. */
    ST3215_ERR_TX_FAILED,    /**< Failed to send bytes over UART. */
    ST3215_ERR_TIMEOUT,      /**< Servo did not reply in time. */
    ST3215_ERR_BAD_PACKET,   /**< Reply had a wrong ID or unexpected length. */
    ST3215_ERR_BAD_CHECKSUM, /**< Reply checksum did not match. */
    ST3215_ERR_SERVO_FAULT,  /**< Servo replied with one or more hardware error flags set. */
} st3215_status_t;



/**
 * @brief Torque modes supported by the ST3215 servo.
 */
typedef enum
{
    ST3215_TORQUE_OFF              = 0U,   /**< Motor off (shaft moves freely by hand). */
    ST3215_TORQUE_ON               = 1U,   /**< Motor on (actively holds target angle). */
    ST3215_TORQUE_DAMPING          = 2U,   /**< Soft electrical braking so arms lower gently. */
    ST3215_TORQUE_CALIBRATE_CENTER = 128U, /**< Sets current shaft angle as center (2048). */
} st3215_torque_mode_t;



/**
 * @brief Operating modes saved in servo EEPROM.
 */
typedef enum
{
    ST3215_MODE_SERVO        = 0U, /**< Angle servo mode (0 to 360 deg). */
    ST3215_MODE_SPEED_CLOSED = 1U, /**< Closed-loop constant-speed motor mode. */
    ST3215_MODE_SPEED_OPEN   = 2U, /**< Open-loop motor mode. */
    ST3215_MODE_STEP         = 3U, /**< Relative step movement mode. */
} st3215_mode_t;



/**
 * @brief Bus handle for talking to ST3215 servos on one STM32 UART.
 */
typedef struct
{
    UART_HandleTypeDef *huart;            /**< STM32 UART connected to the Waveshare servo adapter. */
    uint32_t            timeout_ms;       /**< Max wait time in ms for one UART send or reply. */
    uint8_t             last_error_flags; /**< Error flags from the most recent servo reply. */
} st3215_bus_t;



/**
 * @brief Live status and sensor readings from a single servo.
 */
typedef struct
{
    int16_t  position_steps;      /**< Current angle in steps (0 to 4095 in servo mode). */
    int16_t  speed_steps_per_sec; /**< Current speed in steps per second (signed). */
    int16_t  load_permille;       /**< Current motor load (-1000 to +1000, where 1000 = 100%). */
    uint16_t voltage_mv;          /**< Supply voltage in millivolts. */
    uint8_t  temperature_c;       /**< Internal temperature in degrees Celsius. */
    uint16_t current_ma;          /**< Motor current draw in milliamps. */
    bool     is_moving;           /**< True while the servo is moving toward its target. */
    uint8_t  error_flags;         /**< Active ST3215_ERROR_* hardware error flags. */
} st3215_feedback_t;



/**
 * @brief Move target for one servo inside st3215_sync_set_positions().
 */
typedef struct
{
    uint8_t  id;                  /**< Target servo ID (0 to 253). */
    int16_t  position_steps;      /**< Target position in steps (0 to 4095). */
    uint16_t speed_steps_per_sec; /**< Move speed in steps per second (0 = full speed). */
    uint8_t  accel;               /**< Start/stop smoothness (0 = instant, 1 to 254 = smoother). */
} st3215_sync_target_t;



/**
 * @brief Sets up an ST3215 bus handle.
 *
 * @param[out] bus        Pointer to the bus handle to fill in.
 * @param[in]  huart      Pointer to an initialized STM32 HAL UART handle.
 * @param[in]  timeout_ms Max wait time in ms (pass 0 to use ST3215_DEFAULT_TIMEOUT_MS).
 * @return ST3215_OK on success, or ST3215_ERR_INVALID_ARG if bus or huart is NULL.
 */
st3215_status_t st3215_init(st3215_bus_t *bus,
                              UART_HandleTypeDef *huart,
                              uint32_t timeout_ms);



/**
 * @brief Sends a ping packet to check if a servo is connected and replying.
 *
 * @param[in,out] bus Pointer to the bus handle.
 * @param[in]     id  Servo ID to check (0 to 253).
 * @return ST3215_OK if the servo replied with no faults, or an error status.
 */
st3215_status_t st3215_ping(st3215_bus_t *bus, uint8_t id);



/**
 * @brief Reads one or more registers in a row from a servo.
 *
 * @param[in,out] bus       Pointer to the bus handle.
 * @param[in]     id        Servo ID (0 to 253).
 * @param[in]     start_reg First register address to read.
 * @param[out]    out_data  Buffer where the read bytes will be written.
 * @param[in]     len       Number of bytes to read (1 to 32).
 * @return ST3215_OK on success, ST3215_ERR_SERVO_FAULT if data was read but
 *         the servo reported a hardware error, or another error status.
 */
st3215_status_t st3215_read_regs(st3215_bus_t *bus,
                                   uint8_t id,
                                   uint8_t start_reg,
                                   uint8_t *out_data,
                                   uint8_t len);



/**
 * @brief Writes one or more registers in a row to a servo.
 *
 * If id is ST3215_BROADCAST_ID, no reply is expected.
 *
 * @param[in,out] bus       Pointer to the bus handle.
 * @param[in]     id        Servo ID (0 to 253, or ST3215_BROADCAST_ID).
 * @param[in]     start_reg First register address to write.
 * @param[in]     data      Bytes to write.
 * @param[in]     len       Number of bytes to write (1 to 32).
 * @return ST3215_OK on success, or an error status.
 */
st3215_status_t st3215_write_regs(st3215_bus_t *bus,
                                    uint8_t id,
                                    uint8_t start_reg,
                                    const uint8_t *data,
                                    uint8_t len);



/**
 * @brief Sets a servo's torque mode (off, on, damping, or center calibration).
 *
 * @param[in,out] bus  Pointer to the bus handle.
 * @param[in]     id   Servo ID (0 to 253, or ST3215_BROADCAST_ID).
 * @param[in]     mode Desired torque mode.
 * @return ST3215_OK on success, or an error status.
 */
st3215_status_t st3215_set_torque(st3215_bus_t *bus,
                                    uint8_t id,
                                    st3215_torque_mode_t mode);



/**
 * @brief Moves a single servo to a target position.
 *
 * Sends acceleration, target position, move time (0), and move speed together.
 *
 * @param[in,out] bus                 Pointer to the bus handle.
 * @param[in]     id                  Servo ID (0 to 253, or ST3215_BROADCAST_ID).
 * @param[in]     position_steps      Target position in steps (0 to 4095 in servo mode).
 * @param[in]     speed_steps_per_sec Move speed in steps per second (0 = full speed).
 * @param[in]     accel               Start/stop smoothness (0 = instant, 1 to 254 = smoother).
 * @return ST3215_OK on success, or an error status.
 */
st3215_status_t st3215_set_position(st3215_bus_t *bus,
                                      uint8_t id,
                                      int16_t position_steps,
                                      uint16_t speed_steps_per_sec,
                                      uint8_t accel);



/**
 * @brief Moves multiple servos at the same time using one broadcast packet.
 *
 * @param[in,out] bus     Pointer to the bus handle.
 * @param[in]     targets Array of move targets (one entry per servo).
 * @param[in]     count   Number of entries in targets (1 to ST3215_MAX_SYNC_SERVOS).
 * @return ST3215_OK if the packet was sent, or an error status.
 */
st3215_status_t st3215_sync_set_positions(st3215_bus_t *bus,
                                            const st3215_sync_target_t *targets,
                                            uint8_t count);



/**
 * @brief Reads all live feedback values from a servo in one read.
 *
 * Fills out_feedback with position, speed, load, voltage, temperature, moving
 * flag, error flags, and current draw. Even if ST3215_ERR_SERVO_FAULT is
 * returned, out_feedback is still filled with the decoded values.
 *
 * @param[in,out] bus          Pointer to the bus handle.
 * @param[in]     id           Servo ID (0 to 253).
 * @param[out]    out_feedback Struct where the decoded values will be stored.
 * @return ST3215_OK on success, ST3215_ERR_SERVO_FAULT if the servo has an
 *         active hardware fault, or another error status.
 */
st3215_status_t st3215_read_feedback(st3215_bus_t *bus,
                                       uint8_t id,
                                       st3215_feedback_t *out_feedback);



/**
 * @brief Reads only the current position of a servo in steps.
 *
 * @param[in,out] bus                Pointer to the bus handle.
 * @param[in]     id                 Servo ID (0 to 253).
 * @param[out]    out_position_steps Where to store the position in steps.
 * @return ST3215_OK on success, or an error status.
 */
st3215_status_t st3215_read_position(st3215_bus_t *bus,
                                       uint8_t id,
                                       int16_t *out_position_steps);



/**
 * @brief Sets the servo's current shaft position as the new center (2048 steps).
 *
 * @param[in,out] bus Pointer to the bus handle.
 * @param[in]     id  Servo ID (0 to 253).
 * @return ST3215_OK on success, or an error status.
 */
st3215_status_t st3215_calibrate_center(st3215_bus_t *bus, uint8_t id);



/**
 * @brief Locks or unlocks the servo's permanent memory (EEPROM).
 *
 * @param[in,out] bus    Pointer to the bus handle.
 * @param[in]     id     Servo ID (0 to 253).
 * @param[in]     locked Pass false to unlock EEPROM writes, true to lock them.
 * @return ST3215_OK on success, or an error status.
 */
st3215_status_t st3215_set_eeprom_lock(st3215_bus_t *bus,
                                         uint8_t id,
                                         bool locked);



/**
 * @brief Changes a servo's operating mode in permanent memory (EEPROM).
 *
 * Unlocks EEPROM, writes the mode, and locks EEPROM back automatically.
 *
 * @param[in,out] bus  Pointer to the bus handle.
 * @param[in]     id   Servo ID (0 to 253).
 * @param[in]     mode Desired operating mode (servo, speed, or step).
 * @return ST3215_OK on success, or an error status.
 */
st3215_status_t st3215_set_mode(st3215_bus_t *bus,
                                  uint8_t id,
                                  st3215_mode_t mode);



/**
 * @brief Sets the minimum and maximum angle limits in permanent memory (EEPROM).
 *
 * Set both min_steps and max_steps to 0 to turn on multi-turn mode.
 * Unlocks and re-locks EEPROM automatically.
 *
 * @param[in,out] bus       Pointer to the bus handle.
 * @param[in]     id        Servo ID (0 to 253).
 * @param[in]     min_steps Lowest allowed step (0 to 4095).
 * @param[in]     max_steps Highest allowed step (0 to 4095).
 * @return ST3215_OK on success, or an error status.
 */
st3215_status_t st3215_set_angle_limits(st3215_bus_t *bus,
                                          uint8_t id,
                                          uint16_t min_steps,
                                          uint16_t max_steps);



/**
 * @brief Changes a servo's bus ID in permanent memory (EEPROM).
 *
 * Unlocks EEPROM on old_id, writes new_id, and locks EEPROM back on new_id.
 * Only connect one servo with old_id when calling this function.
 *
 * @param[in,out] bus    Pointer to the bus handle.
 * @param[in]     old_id Current servo ID (0 to 253).
 * @param[in]     new_id New servo ID to assign (0 to 253).
 * @return ST3215_OK on success, or an error status.
 */
st3215_status_t st3215_set_id(st3215_bus_t *bus,
                                uint8_t old_id,
                                uint8_t new_id);



/**
 * @brief Converts an angle in tenths of a degree to servo steps.
 *
 * Maps 0 to 3600 (0.0 to 360.0 deg) onto 0 to 4095 steps, clamping anything
 * outside that range.
 *
 * @param[in] deg_x10 Angle in tenths of a degree (for example, 1800 = 180.0 deg).
 * @return Position in steps (0 to 4095).
 */
int16_t st3215_deg_x10_to_steps(int16_t deg_x10);



/**
 * @brief Converts servo steps into tenths of a degree.
 *
 * @param[in] steps Position in steps (for example, 2048 = 1800 = 180.0 deg).
 * @return Angle in tenths of a degree.
 */
int16_t st3215_steps_to_deg_x10(int16_t steps);



/**
 * @brief Converts speed from degrees per second to servo steps per second.
 *
 * @param[in] speed_deg_per_sec Speed in degrees per second (0 returns 0 = full speed).
 * @return Speed in steps per second (0 to 32767).
 */
uint16_t st3215_deg_per_sec_to_steps(uint16_t speed_deg_per_sec);

#ifdef __cplusplus
}
#endif

#endif /* ST3215_H */
