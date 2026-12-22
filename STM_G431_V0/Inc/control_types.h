#ifndef CONTROL_TYPES_H
#define CONTROL_TYPES_H

typedef enum
{
    CONTROL_STATE_IDLE = 0,
    CONTROL_STATE_ALIGN = 1,
    CONTROL_STATE_RUN = 2,
    CONTROL_STATE_FAULT = 3
} control_state_t;

typedef enum
{
    CMD_MODE_NONE = 0,
    CMD_MODE_TORQUE = 1,
    CMD_MODE_SPEED = 2,
    CMD_MODE_POSITION = 3
} command_mode_t;

typedef struct
{
    float ia;
    float ib;
    float ic;
    float vbus;
    float position_mech;
    float speed_mech;
} measurement_t;

typedef struct
{
    float duty_a;
    float duty_b;
    float duty_c;
} pwm_command_t;

typedef struct
{
    command_mode_t mode;
    float target_torque;
    float target_speed;
    float target_position;
    float max_accel;
    float max_speed;
    int enable;
} motion_command_t;

typedef struct
{
    control_state_t state;
    float ia;
    float ib;
    float ic;
    float id_ref;
    float iq_ref;
    float id;
    float iq;
    float vd;
    float vq;
    float electrical_angle;
    float mechanical_angle;
    float electrical_speed;
    float mechanical_speed;
    float bus_voltage;
    int fault_flags;
} control_telemetry_t;

enum
{
    FAULT_NONE = 0,
    FAULT_OVERCURRENT = 1 << 0,
    FAULT_OVERVOLTAGE = 1 << 1,
    FAULT_UNDERVOLTAGE = 1 << 2,
    FAULT_SENSOR = 1 << 3
};

#endif
