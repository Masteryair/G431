#ifndef FOC_CONTROLLER_H
#define FOC_CONTROLLER_H

#include "control_types.h"

typedef struct
{
    float kp_d;
    float ki_d;
    float kp_q;
    float ki_q;
    float integral_d;
    float integral_q;
    float max_voltage;
} foc_controller_t;

void foc_init(foc_controller_t* controller);
void foc_reset(foc_controller_t* controller);
void foc_step(
    foc_controller_t* controller,
    float ia,
    float ib,
    float electrical_angle,
    float id_ref,
    float iq_ref,
    float bus_voltage,
    float dt,
    control_telemetry_t* telemetry,
    pwm_command_t* pwm);

#endif
