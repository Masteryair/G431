#include "app.h"

#include <stdio.h>
#include <string.h>

#include "board_if.h"
#include "foc_controller.h"
#include "motion_controller.h"
#include "protection.h"
#include "telemetry_protocol.h"

static foc_controller_t g_foc;
static motion_controller_t g_motion;
static protection_t g_protection;
static protocol_result_t g_protocol;
static control_telemetry_t g_telemetry;
static motion_command_t g_command;

static unsigned int g_align_ticks = 0U;
static unsigned int g_telemetry_ticks = 0U;

static float g_pole_pairs = 7.0f;

static control_state_t g_prev_state = CONTROL_STATE_IDLE;

static const char* state_name(control_state_t state)
{
    if (state == CONTROL_STATE_ALIGN)
    {
        return "ALIGN";
    }
    if (state == CONTROL_STATE_RUN)
    {
        return "RUN";
    }
    if (state == CONTROL_STATE_FAULT)
    {
        return "FAULT";
    }
    return "IDLE";
}

static void set_idle_pwm(void)
{
    pwm_command_t pwm;
    pwm.duty_a = 0.5f;
    pwm.duty_b = 0.5f;
    pwm.duty_c = 0.5f;
    board_apply_pwm(&pwm);
}

void app_init(void)
{
    board_init();

    foc_init(&g_foc);
    motion_init(&g_motion);
    protection_init(&g_protection);
    protocol_init(&g_protocol);

    memset(&g_telemetry, 0, sizeof(g_telemetry));
    g_telemetry.state = CONTROL_STATE_IDLE;
    g_telemetry.bus_voltage = 24.0f;
    g_prev_state = CONTROL_STATE_IDLE;

    g_command = g_protocol.command;
    board_set_enabled(0);
    set_idle_pwm();
    board_uart_write("EVT boot=1 state=IDLE\n");
}

void app_step(void)
{
    board_step_timebase();

    const float dt = board_get_dt();
    const measurement_t measurement = board_get_measurement();

    g_telemetry.bus_voltage = measurement.vbus;
    g_telemetry.mechanical_angle = measurement.position_mech;
    g_telemetry.mechanical_speed = measurement.speed_mech;
    g_telemetry.electrical_angle = measurement.position_mech * g_pole_pairs;
    g_telemetry.electrical_speed = measurement.speed_mech * g_pole_pairs;
    g_telemetry.ia = measurement.ia;
    g_telemetry.ib = measurement.ib;
    g_telemetry.ic = measurement.ic;

    char line[128];
    while (board_uart_read_line(line, sizeof(line)) != 0)
    {
        protocol_process_line(&g_protocol, line);

        if (g_protocol.command_updated)
        {
            g_command = g_protocol.command;
            g_protocol.command_updated = 0;
        }

        if (g_protocol.stop_requested)
        {
            g_command.enable = 0;
            g_command.mode = CMD_MODE_NONE;
            g_command.target_torque = 0.0f;
            g_command.target_speed = 0.0f;
            g_protocol.stop_requested = 0;
        }

        if (g_protocol.clear_fault_requested)
        {
            g_telemetry.fault_flags = FAULT_NONE;
            g_telemetry.state = CONTROL_STATE_IDLE;
            g_protocol.clear_fault_requested = 0;
        }
    }

    board_set_enabled(g_command.enable);

    if (g_telemetry.state == CONTROL_STATE_FAULT)
    {
        g_command.enable = 0;
        set_idle_pwm();
    }

    if (g_telemetry.state == CONTROL_STATE_IDLE && g_command.enable)
    {
        g_align_ticks = 0U;
        foc_reset(&g_foc);
        motion_reset(&g_motion, measurement.position_mech);
        protection_reset(&g_protection);
        g_telemetry.state = CONTROL_STATE_ALIGN;
    }

    float id_ref = 0.0f;
    float iq_ref = 0.0f;
    pwm_command_t pwm;
    pwm.duty_a = 0.5f;
    pwm.duty_b = 0.5f;
    pwm.duty_c = 0.5f;

    if (g_telemetry.state == CONTROL_STATE_ALIGN)
    {
        id_ref = 0.5f;
        iq_ref = 0.0f;
        foc_step(
            &g_foc,
            measurement.ia,
            measurement.ib,
            0.0f,
            id_ref,
            iq_ref,
            measurement.vbus,
            dt,
            &g_telemetry,
            &pwm);

        g_align_ticks++;
        if (g_align_ticks >= 2000U)
        {
            g_telemetry.state = CONTROL_STATE_RUN;
        }
    }
    else if (g_telemetry.state == CONTROL_STATE_RUN)
    {
        motion_step(
            &g_motion,
            &g_command,
            measurement.speed_mech,
            measurement.position_mech,
            dt,
            &id_ref,
            &iq_ref);

        foc_step(
            &g_foc,
            measurement.ia,
            measurement.ib,
            g_telemetry.electrical_angle,
            id_ref,
            iq_ref,
            measurement.vbus,
            dt,
            &g_telemetry,
            &pwm);
    }
    else
    {
        g_telemetry.id_ref = 0.0f;
        g_telemetry.iq_ref = 0.0f;
        g_telemetry.id = 0.0f;
        g_telemetry.iq = 0.0f;
    }

    g_telemetry.fault_flags = protection_step(
        &g_protection,
        measurement.ia,
        measurement.ib,
        measurement.ic,
        g_telemetry.iq,
        measurement.vbus,
        dt,
        g_telemetry.fault_flags);

    if (g_telemetry.fault_flags != FAULT_NONE)
    {
        g_telemetry.state = CONTROL_STATE_FAULT;
        set_idle_pwm();
    }
    else
    {
        if (g_command.enable && (g_telemetry.state == CONTROL_STATE_ALIGN || g_telemetry.state == CONTROL_STATE_RUN))
        {
            board_apply_pwm(&pwm);
        }
        else
        {
            g_telemetry.state = CONTROL_STATE_IDLE;
            set_idle_pwm();
        }
    }

    if (g_telemetry.state != g_prev_state)
    {
        char evt[96];
        snprintf(evt, sizeof(evt), "EVT state=%s fault=%d\n", state_name(g_telemetry.state), g_telemetry.fault_flags);
        board_uart_write(evt);
        g_prev_state = g_telemetry.state;
    }

    g_telemetry_ticks++;
    if (g_telemetry_ticks >= 100U)
    {
        char tx[192];
        protocol_format_telemetry(&g_telemetry, tx, (unsigned int)sizeof(tx));
        board_uart_write(tx);
        g_telemetry_ticks = 0U;
    }
}
