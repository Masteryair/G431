#include "telemetry_protocol.h"

#include <stdio.h>
#include <string.h>

static void set_default_command(motion_command_t* command)
{
    command->mode = CMD_MODE_NONE;
    command->target_torque = 0.0f;
    command->target_speed = 0.0f;
    command->target_position = 0.0f;
    command->max_accel = 30.0f;
    command->max_speed = 20.0f;
    command->enable = 0;
}

void protocol_init(protocol_result_t* protocol)
{
    set_default_command(&protocol->command);
    protocol->command_updated = 0;
    protocol->stop_requested = 0;
    protocol->clear_fault_requested = 0;
}

void protocol_process_line(protocol_result_t* protocol, const char* line)
{
    if (line == 0 || line[0] == '\0')
    {
        return;
    }

    protocol->command_updated = 0;

    if (strncmp(line, "ENABLE ", 7) == 0)
    {
        int enable = 0;
        if (sscanf(line + 7, "%d", &enable) == 1)
        {
            protocol->command.enable = (enable != 0) ? 1 : 0;
            protocol->command_updated = 1;
        }
        return;
    }

    if (strncmp(line, "MODE ", 5) == 0)
    {
        if (strstr(line + 5, "TORQUE") != 0)
        {
            protocol->command.mode = CMD_MODE_TORQUE;
            protocol->command_updated = 1;
        }
        else if (strstr(line + 5, "SPEED") != 0)
        {
            protocol->command.mode = CMD_MODE_SPEED;
            protocol->command_updated = 1;
        }
        else if (strstr(line + 5, "POSITION") != 0)
        {
            protocol->command.mode = CMD_MODE_POSITION;
            protocol->command_updated = 1;
        }
        return;
    }

    if (strncmp(line, "TORQUE ", 7) == 0)
    {
        float value = 0.0f;
        if (sscanf(line + 7, "%f", &value) == 1)
        {
            protocol->command.target_torque = value;
            protocol->command_updated = 1;
        }
        return;
    }

    if (strncmp(line, "SPEED ", 6) == 0)
    {
        float value = 0.0f;
        if (sscanf(line + 6, "%f", &value) == 1)
        {
            protocol->command.target_speed = value;
            protocol->command_updated = 1;
        }
        return;
    }

    if (strncmp(line, "POSITION ", 9) == 0)
    {
        float value = 0.0f;
        if (sscanf(line + 9, "%f", &value) == 1)
        {
            protocol->command.target_position = value;
            protocol->command_updated = 1;
        }
        return;
    }

    if (strncmp(line, "LIMIT_SPEED ", 12) == 0)
    {
        float value = 0.0f;
        if (sscanf(line + 12, "%f", &value) == 1)
        {
            protocol->command.max_speed = value;
            protocol->command_updated = 1;
        }
        return;
    }

    if (strncmp(line, "LIMIT_ACCEL ", 12) == 0)
    {
        float value = 0.0f;
        if (sscanf(line + 12, "%f", &value) == 1)
        {
            protocol->command.max_accel = value;
            protocol->command_updated = 1;
        }
        return;
    }

    if (strncmp(line, "STOP", 4) == 0)
    {
        protocol->stop_requested = 1;
        return;
    }

    if (strncmp(line, "CLEAR_FAULT", 11) == 0)
    {
        protocol->clear_fault_requested = 1;
        return;
    }
}

void protocol_format_telemetry(const control_telemetry_t* telemetry, char* out, unsigned int out_len)
{
    const char* state_name = "IDLE";
    if (telemetry->state == CONTROL_STATE_ALIGN)
    {
        state_name = "ALIGN";
    }
    else if (telemetry->state == CONTROL_STATE_RUN)
    {
        state_name = "RUN";
    }
    else if (telemetry->state == CONTROL_STATE_FAULT)
    {
        state_name = "FAULT";
    }

    snprintf(
        out,
        out_len,
        "TEL state=%d state_name=%s fault=%d pos=%.4f spd=%.4f ia=%.4f ib=%.4f ic=%.4f id=%.4f iq=%.4f id_ref=%.4f iq_ref=%.4f vbus=%.3f\\n",
        (int)telemetry->state,
        state_name,
        telemetry->fault_flags,
        telemetry->mechanical_angle,
        telemetry->mechanical_speed,
        telemetry->ia,
        telemetry->ib,
        telemetry->ic,
        telemetry->id,
        telemetry->iq,
        telemetry->id_ref,
        telemetry->iq_ref,
        telemetry->bus_voltage);
}
