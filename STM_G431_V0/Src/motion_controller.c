#include "motion_controller.h"

static float clampf(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

void motion_init(motion_controller_t* controller)
{
    controller->speed_kp = 0.04f;
    controller->speed_ki = 1.5f;
    controller->speed_integral = 0.0f;
    controller->pos_kp = 10.0f;
    controller->current_speed_ref = 0.0f;
    controller->current_position_ref = 0.0f;
}

void motion_reset(motion_controller_t* controller, float initial_position)
{
    controller->speed_integral = 0.0f;
    controller->current_speed_ref = 0.0f;
    controller->current_position_ref = initial_position;
}

void motion_step(
    motion_controller_t* controller,
    const motion_command_t* command,
    float measured_speed,
    float measured_position,
    float dt,
    float* id_ref,
    float* iq_ref)
{
    *id_ref = 0.0f;
    *iq_ref = 0.0f;

    if (command->enable == 0)
    {
        controller->speed_integral = 0.0f;
        controller->current_speed_ref = 0.0f;
        controller->current_position_ref = measured_position;
        return;
    }

    if (command->mode == CMD_MODE_TORQUE)
    {
        *iq_ref = command->target_torque;
        return;
    }

    if (command->mode == CMD_MODE_SPEED)
    {
        const float speed_error = command->target_speed - measured_speed;
        controller->speed_integral += speed_error * controller->speed_ki * dt;
        controller->speed_integral = clampf(controller->speed_integral, -command->max_speed, command->max_speed);
        *iq_ref = clampf(controller->speed_kp * speed_error + controller->speed_integral, -command->max_speed, command->max_speed);
        return;
    }

    if (command->mode == CMD_MODE_POSITION)
    {
        float pos_error = command->target_position - measured_position;
        const float max_step = command->max_accel * dt;

        if (pos_error > max_step)
        {
            pos_error = max_step;
        }
        else if (pos_error < -max_step)
        {
            pos_error = -max_step;
        }

        controller->current_position_ref = measured_position + pos_error;
        const float speed_ref = clampf(controller->pos_kp * (controller->current_position_ref - measured_position), -command->max_speed, command->max_speed);

        const float speed_error = speed_ref - measured_speed;
        controller->speed_integral += speed_error * controller->speed_ki * dt;
        controller->speed_integral = clampf(controller->speed_integral, -command->max_speed, command->max_speed);
        *iq_ref = clampf(controller->speed_kp * speed_error + controller->speed_integral, -command->max_speed, command->max_speed);
    }
}
