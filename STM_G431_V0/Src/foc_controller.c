#include "foc_controller.h"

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

static float wrap_pi(float x)
{
    while (x > 3.14159265359f)
    {
        x -= 6.28318530718f;
    }
    while (x < -3.14159265359f)
    {
        x += 6.28318530718f;
    }
    return x;
}

static float fast_sinf(float x)
{
    x = wrap_pi(x);
    const float x2 = x * x;
    return x * (1.0f - x2 * (1.0f / 6.0f) + x2 * x2 * (1.0f / 120.0f));
}

static float fast_cosf(float x)
{
    x = wrap_pi(x);
    const float x2 = x * x;
    return 1.0f - x2 * 0.5f + x2 * x2 * (1.0f / 24.0f);
}

void foc_init(foc_controller_t* controller)
{
    controller->kp_d = 2.0f;
    controller->ki_d = 200.0f;
    controller->kp_q = 2.0f;
    controller->ki_q = 200.0f;
    controller->integral_d = 0.0f;
    controller->integral_q = 0.0f;
    controller->max_voltage = 12.0f;
}

void foc_reset(foc_controller_t* controller)
{
    controller->integral_d = 0.0f;
    controller->integral_q = 0.0f;
}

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
    pwm_command_t* pwm)
{
    const float one_over_sqrt3 = 0.57735026919f;
    const float alpha = ia;
    const float beta = (ia + 2.0f * ib) * one_over_sqrt3;

    const float s = fast_sinf(electrical_angle);
    const float c = fast_cosf(electrical_angle);

    const float id = alpha * c + beta * s;
    const float iq = -alpha * s + beta * c;

    const float error_d = id_ref - id;
    const float error_q = iq_ref - iq;

    controller->integral_d += error_d * controller->ki_d * dt;
    controller->integral_q += error_q * controller->ki_q * dt;

    const float max_v = (bus_voltage > 1.0f) ? (0.577f * bus_voltage) : controller->max_voltage;
    controller->integral_d = clampf(controller->integral_d, -max_v, max_v);
    controller->integral_q = clampf(controller->integral_q, -max_v, max_v);

    const float vd = clampf(controller->kp_d * error_d + controller->integral_d, -max_v, max_v);
    const float vq = clampf(controller->kp_q * error_q + controller->integral_q, -max_v, max_v);

    const float v_alpha = vd * c - vq * s;
    const float v_beta = vd * s + vq * c;

    const float v_a = v_alpha;
    const float v_b = -0.5f * v_alpha + 0.86602540378f * v_beta;
    const float v_c = -0.5f * v_alpha - 0.86602540378f * v_beta;

    const float half_vbus = (bus_voltage > 1.0f) ? (0.5f * bus_voltage) : 6.0f;

    pwm->duty_a = clampf(0.5f + (0.5f * v_a / half_vbus), 0.02f, 0.98f);
    pwm->duty_b = clampf(0.5f + (0.5f * v_b / half_vbus), 0.02f, 0.98f);
    pwm->duty_c = clampf(0.5f + (0.5f * v_c / half_vbus), 0.02f, 0.98f);

    telemetry->id = id;
    telemetry->iq = iq;
    telemetry->vd = vd;
    telemetry->vq = vq;
    telemetry->id_ref = id_ref;
    telemetry->iq_ref = iq_ref;
}
