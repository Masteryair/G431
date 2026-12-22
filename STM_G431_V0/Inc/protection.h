#ifndef PROTECTION_H
#define PROTECTION_H

#include "control_types.h"

typedef struct
{
    float abs_phase_current_limit;
    float abs_iq_limit;
    float vbus_ov_trip;
    float vbus_ov_release;
    float vbus_uv_trip;
    float vbus_uv_release;
    float i2t_limit;
    float i2t_accum;
} protection_t;

void protection_init(protection_t* protection);
void protection_reset(protection_t* protection);
int protection_step(
    protection_t* protection,
    float ia,
    float ib,
    float ic,
    float iq,
    float vbus,
    float dt,
    int previous_faults);

#endif
