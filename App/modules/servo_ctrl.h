/**
 * @file servo_ctrl.h
 * @brief High-level control for ARMOD's 10 ST3215 robot joints.
 *
 * Converts between robot joint angles (tenths of a degree, 0 = neutral center)
 * and raw ST3215 servo steps, enforces software angle limits, reads live
 * feedback one joint at a time, and puts joints into damping mode if the Pi
 * connection drops.
 */

#ifndef SERVO_CTRL_H
#define SERVO_CTRL_H

#include "armod_config.h"
#include "main.h"
#include "sbc_protocol.h"
#include "st3215.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Configuration values for one robot joint.
 */
typedef struct
{
    uint8_t id;             /**< Servo ID on the bus (1 to 10). */
    bool    invert;         /**< True to flip angle direction (for mirrored right-arm joints). */
    int16_t center_deg_x10; /**< Servo angle at robot 0.0 deg (1800 = 180.0 deg center). */
    int16_t min_deg_x10;    /**< Lowest allowed robot angle in tenths of a degree. */
    int16_t max_deg_x10;    /**< Highest allowed robot angle in tenths of a degree. */
} servo_joint_config_t;



/**
 * @brief Sets up the servo bus, checks which servos reply, and enters safe state.
 *
 * Initializes the ST3215 driver on the given UART, pings all 10 joints to
 * see which ones are online, and puts all servos into damping mode until the
 * first move command arrives.
 *
 * @param[in] huart Pointer to the STM32 HAL UART handle wired to the Waveshare adapter.
 * @return true  if the UART bus initialized (even if some servos did not reply).
 * @return false if huart is NULL or bus setup failed.
 */
bool servo_ctrl_init(UART_HandleTypeDef *huart);



/**
 * @brief Moves all 10 joints to the target angles from a Pi command.
 *
 * Turns torque on automatically if it was off. For each joint, clamps the
 * target angle to its safe min/max limits, applies mirror and center offset,
 * converts to servo steps, and sends all 10 targets in one packet.
 *
 * @param[in] command Pointer to the joint command received from the Pi.
 * @return true  if the move packet was sent.
 * @return false if servo_ctrl is not initialized, command is NULL, or send failed.
 */
bool servo_ctrl_set_joints(const sbc_set_joints_t *command);



/**
 * @brief Reads live feedback from one servo at a time in the background.
 *
 * Call this often from app_loop(). Every ARMOD_SERVO_POLL_PERIOD_MS, reads
 * angle, load, voltage, temperature, current, and error flags from the next
 * joint in order so polling does not slow down the main loop.
 */
void servo_ctrl_poll(void);



/**
 * @brief Puts all joints into safe damping mode when the Pi link is lost.
 *
 * Sends damping mode to all servos at once so the arms lower gently instead
 * of dropping hard or holding a stale target.
 */
void servo_ctrl_enter_safe_state(void);



/**
 * @brief Sets the torque mode on all servos at once using the broadcast ID.
 *
 * @param[in] mode Desired torque mode (off, on, or damping).
 * @return true  if the command was sent.
 * @return false if servo_ctrl is not initialized or send failed.
 */
bool servo_ctrl_set_torque_all(st3215_torque_mode_t mode);



/**
 * @brief Copies the latest measured angle of all 10 joints for telemetry.
 *
 * @param[out] out_deg_x10 Array of ARMOD_NUM_JOINTS angles in tenths of a degree.
 */
void servo_ctrl_get_positions(int16_t out_deg_x10[ARMOD_NUM_JOINTS]);



/**
 * @brief Copies the latest full feedback readings for one joint.
 *
 * @param[in]  joint_index  Joint index (0 to ARMOD_NUM_JOINTS - 1).
 * @param[out] out_feedback Struct where the cached feedback will be copied.
 * @return true  if joint_index and out_feedback are valid.
 * @return false otherwise.
 */
bool servo_ctrl_get_feedback(uint8_t joint_index, st3215_feedback_t *out_feedback);



/**
 * @brief Checks if any joint is offline or has an active hardware error.
 *
 * @return true  if at least one joint is not replying or reported an error.
 * @return false if all joints are online with no hardware errors.
 */
bool servo_ctrl_has_fault(void);



/**
 * @brief Checks if a specific joint replied to the last ping or feedback read.
 *
 * @param[in] joint_index Joint index (0 to ARMOD_NUM_JOINTS - 1).
 * @return true  if the joint is online.
 * @return false if the joint is offline or joint_index is out of range.
 */
bool servo_ctrl_is_joint_online(uint8_t joint_index);

#ifdef __cplusplus
}
#endif

#endif /* SERVO_CTRL_H */
