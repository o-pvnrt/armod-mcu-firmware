/**
 * @file servo_ctrl.c
 * @brief High-level control implementation for ARMOD's 10 ST3215 robot joints.
 */

#include "servo_ctrl.h"

#include <string.h>

/**
 * @brief Joint table for ARMOD (4 left arm + 4 right arm + 2 neck).
 *
 * Angles are in tenths of a degree centered at 0 (0 = neutral pose).
 * Tune IDs, invert flags, center offsets, and limits after mechanical assembly.
 */
static const servo_joint_config_t joint_configs[ARMOD_NUM_JOINTS] = {
    /* Left arm (joints 0 to 3) */
    { .id = 1U,  .invert = false, .center_deg_x10 = 1800, .min_deg_x10 = -1500, .max_deg_x10 = 1500 },
    { .id = 2U,  .invert = false, .center_deg_x10 = 1800, .min_deg_x10 = -1500, .max_deg_x10 = 1500 },
    { .id = 3U,  .invert = false, .center_deg_x10 = 1800, .min_deg_x10 = -1500, .max_deg_x10 = 1500 },
    { .id = 4U,  .invert = false, .center_deg_x10 = 1800, .min_deg_x10 = -1500, .max_deg_x10 = 1500 },

    /* Right arm (joints 4 to 7, mirrored) */
    { .id = 5U,  .invert = true,  .center_deg_x10 = 1800, .min_deg_x10 = -1500, .max_deg_x10 = 1500 },
    { .id = 6U,  .invert = true,  .center_deg_x10 = 1800, .min_deg_x10 = -1500, .max_deg_x10 = 1500 },
    { .id = 7U,  .invert = true,  .center_deg_x10 = 1800, .min_deg_x10 = -1500, .max_deg_x10 = 1500 },
    { .id = 8U,  .invert = true,  .center_deg_x10 = 1800, .min_deg_x10 = -1500, .max_deg_x10 = 1500 },

    /* Neck (joints 8 to 9) */
    { .id = 9U,  .invert = false, .center_deg_x10 = 1800, .min_deg_x10 =  -900, .max_deg_x10 =  900 },
    { .id = 10U, .invert = false, .center_deg_x10 = 1800, .min_deg_x10 =  -600, .max_deg_x10 =  600 },
};

static st3215_bus_t      servo_bus;
static bool               is_initialized     = false;
static bool               is_torque_on       = false;
static uint8_t            next_joint_to_poll = 0U;
static uint32_t           last_poll_ms       = 0U;

static int16_t            joint_angle_deg_x10[ARMOD_NUM_JOINTS];
static st3215_feedback_t joint_feedback[ARMOD_NUM_JOINTS];
static bool               joint_online[ARMOD_NUM_JOINTS];

/**
 * @brief Keeps an angle inside the allowed min/max range.
 *
 * @param[in] angle_deg_x10 Requested angle in tenths of a degree.
 * @param[in] min_deg_x10   Lowest allowed angle.
 * @param[in] max_deg_x10   Highest allowed angle.
 * @return Angle clamped between min_deg_x10 and max_deg_x10.
 */
static int16_t clamp_angle(int16_t angle_deg_x10, int16_t min_deg_x10, int16_t max_deg_x10)
{
    if (angle_deg_x10 < min_deg_x10)
    {
        return min_deg_x10;
    }

    if (angle_deg_x10 > max_deg_x10)
    {
        return max_deg_x10;
    }

    return angle_deg_x10;
}

/**
 * @brief Converts a robot joint angle into servo steps using joint settings.
 *
 * Clamps the angle to safe limits, flips direction if mirrored, adds the
 * center offset, and converts to ST3215 steps (0 to 4095).
 *
 * @param[in] config         Joint configuration entry.
 * @param[in] target_deg_x10 Desired robot joint angle in tenths of a degree.
 * @return Target servo position in steps.
 */
static int16_t joint_angle_to_servo_steps(const servo_joint_config_t *config,
                                          int16_t target_deg_x10)
{
    int16_t clamped    = clamp_angle(target_deg_x10, config->min_deg_x10, config->max_deg_x10);
    int16_t signed_deg = config->invert ? (int16_t)(-clamped) : clamped;
    int16_t servo_deg  = (int16_t)(signed_deg + config->center_deg_x10);

    return st3215_deg_x10_to_steps(servo_deg);
}

/**
 * @brief Converts raw servo steps back into a robot joint angle.
 *
 * Undoes the center offset and mirror flag so telemetry matches command units.
 *
 * @param[in] config      Joint configuration entry.
 * @param[in] servo_steps Measured servo position in steps.
 * @return Robot joint angle in tenths of a degree (0 = neutral center).
 */
static int16_t servo_steps_to_joint_angle(const servo_joint_config_t *config,
                                          int16_t servo_steps)
{
    int16_t servo_deg  = st3215_steps_to_deg_x10(servo_steps);
    int16_t signed_deg = (int16_t)(servo_deg - config->center_deg_x10);

    return config->invert ? (int16_t)(-signed_deg) : signed_deg;
}

/* ---- Public API ---- */

bool servo_ctrl_init(UART_HandleTypeDef *huart)
{
    is_initialized     = false;
    is_torque_on       = false;
    next_joint_to_poll = 0U;
    last_poll_ms       = HAL_GetTick();

    memset(joint_angle_deg_x10, 0, sizeof(joint_angle_deg_x10));
    memset(joint_feedback, 0, sizeof(joint_feedback));
    memset(joint_online, 0, sizeof(joint_online));

    if (st3215_init(&servo_bus, huart, ARMOD_SERVO_UART_TIMEOUT_MS) != ST3215_OK)
    {
        return false;
    }

    is_initialized = true;

    for (uint8_t i = 0U; i < ARMOD_NUM_JOINTS; i++)
    {
        st3215_status_t status = st3215_ping(&servo_bus, joint_configs[i].id);
        joint_online[i]         = ((status == ST3215_OK) || (status == ST3215_ERR_SERVO_FAULT));

        if (status == ST3215_ERR_SERVO_FAULT)
        {
            joint_feedback[i].error_flags = servo_bus.last_error_flags;
        }
    }

    servo_ctrl_enter_safe_state();

    return true;
}

bool servo_ctrl_set_joints(const sbc_set_joints_t *command)
{
    if (!is_initialized || (command == NULL))
    {
        return false;
    }

    if (!is_torque_on)
    {
        if (!servo_ctrl_set_torque_all(ST3215_TORQUE_ON))
        {
            return false;
        }
    }

    uint16_t              speed_steps = st3215_deg_per_sec_to_steps(command->speed_deg_per_sec);
    st3215_sync_target_t targets[ARMOD_NUM_JOINTS];

    for (uint8_t i = 0U; i < ARMOD_NUM_JOINTS; i++)
    {
        targets[i].id                  = joint_configs[i].id;
        targets[i].position_steps      = joint_angle_to_servo_steps(&joint_configs[i],
                                                                    command->target_deg_x10[i]);
        targets[i].speed_steps_per_sec = speed_steps;
        targets[i].accel               = ARMOD_SERVO_DEFAULT_ACCEL;
    }

    return (st3215_sync_set_positions(&servo_bus, targets, ARMOD_NUM_JOINTS) == ST3215_OK);
}

void servo_ctrl_poll(void)
{
    if (!is_initialized)
    {
        return;
    }

    uint32_t now = HAL_GetTick();
    if ((now - last_poll_ms) < ARMOD_SERVO_POLL_PERIOD_MS)
    {
        return;
    }
    last_poll_ms = now;

    uint8_t index      = next_joint_to_poll;
    next_joint_to_poll = (uint8_t)((next_joint_to_poll + 1U) % ARMOD_NUM_JOINTS);

    st3215_feedback_t feedback;
    st3215_status_t   status = st3215_read_feedback(&servo_bus,
                                                      joint_configs[index].id,
                                                      &feedback);

    if ((status == ST3215_OK) || (status == ST3215_ERR_SERVO_FAULT))
    {
        joint_online[index]        = true;
        joint_feedback[index]      = feedback;
        joint_angle_deg_x10[index] = servo_steps_to_joint_angle(&joint_configs[index],
                                                                feedback.position_steps);
    }
    else
    {
        joint_online[index] = false;
    }
}

void servo_ctrl_enter_safe_state(void)
{
    if (!is_initialized)
    {
        return;
    }

    (void)servo_ctrl_set_torque_all(ST3215_TORQUE_DAMPING);
}

bool servo_ctrl_set_torque_all(st3215_torque_mode_t mode)
{
    if (!is_initialized)
    {
        return false;
    }

    if (st3215_set_torque(&servo_bus, ST3215_BROADCAST_ID, mode) != ST3215_OK)
    {
        return false;
    }

    is_torque_on = (mode == ST3215_TORQUE_ON);
    return true;
}

void servo_ctrl_get_positions(int16_t out_deg_x10[ARMOD_NUM_JOINTS])
{
    if (out_deg_x10 == NULL)
    {
        return;
    }

    memcpy(out_deg_x10, joint_angle_deg_x10, sizeof(joint_angle_deg_x10));
}

bool servo_ctrl_get_feedback(uint8_t joint_index, st3215_feedback_t *out_feedback)
{
    if ((joint_index >= ARMOD_NUM_JOINTS) || (out_feedback == NULL))
    {
        return false;
    }

    *out_feedback = joint_feedback[joint_index];
    return true;
}

bool servo_ctrl_has_fault(void)
{
    if (!is_initialized)
    {
        return true;
    }

    for (uint8_t i = 0U; i < ARMOD_NUM_JOINTS; i++)
    {
        if (!joint_online[i] || (joint_feedback[i].error_flags != 0U))
        {
            return true;
        }
    }

    return false;
}

bool servo_ctrl_is_joint_online(uint8_t joint_index)
{
    if (joint_index >= ARMOD_NUM_JOINTS)
    {
        return false;
    }

    return joint_online[joint_index];
}
