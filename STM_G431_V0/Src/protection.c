#include "protection.h"

static float absf(float value)
{
    if (value < 0.0f)
    {
        return -value;
    }
    return value;
}

void protection_init(protection_t* protection)
{
    protection->abs_phase_current_limit = 18.0f;
    protection->abs_iq_limit = 15.0f;
    protection->vbus_ov_trip = 27.0f;
    protection->vbus_ov_release = 25.0f;
    protection->vbus_uv_trip = 8.0f;
    protection->vbus_uv_release = 9.0f;
    protection->i2t_limit = 200.0f;
    protection->i2t_accum = 0.0f;
}

void protection_reset(protection_t* protection)
{
    protection->i2t_accum = 0.0f;
}

int protection_step(
    protection_t* protection,
    float ia,
    float ib,
    float ic,
    float iq,
    float vbus,
    float dt,
    int previous_faults)
{
    int faults = previous_faults;

    if (absf(ia) > protection->abs_phase_current_limit ||
        absf(ib) > protection->abs_phase_current_limit ||
        absf(ic) > protection->abs_phase_current_limit ||
        absf(iq) > protection->abs_iq_limit)
    {
        faults |= FAULT_OVERCURRENT;
    }

    if (vbus > protection->vbus_ov_trip)
    {
        faults |= FAULT_OVERVOLTAGE;
    }
    else if (vbus < protection->vbus_ov_release)
    {
        faults &= ~FAULT_OVERVOLTAGE;
    }

    if (vbus < protection->vbus_uv_trip)
    {
        faults |= FAULT_UNDERVOLTAGE;
    }
    else if (vbus > protection->vbus_uv_release)
    {
        faults &= ~FAULT_UNDERVOLTAGE;
    }

    protection->i2t_accum += (ia * ia + ib * ib + ic * ic) * dt;
    if (protection->i2t_accum > protection->i2t_limit)
    {
        faults |= FAULT_OVERCURRENT;
    }

    if (protection->i2t_accum > 0.0f)
    {
        protection->i2t_accum -= 0.5f * dt;
        if (protection->i2t_accum < 0.0f)
        {
            protection->i2t_accum = 0.0f;
        }
    }

    return faults;
}
