#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include "control_types.h"

typedef struct
{
    float speed_kp;
    float speed_ki;
    float speed_integral;
    float pos_kp;
    float current_speed_ref;
    float current_position_ref;
} motion_controller_t;

void motion_init(motion_controller_t* controller);
void motion_reset(motion_controller_t* controller, float initial_position);
void motion_step(
    motion_controller_t* controller,
    const motion_command_t* command,
    float measured_speed,
    float measured_position,
    float dt,
    float* id_ref,
    float* iq_ref);

#endif
