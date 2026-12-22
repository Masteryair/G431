#include "control_safety.h"

#include <math.h>

float ctrl_safe_divf(float numerator, float denominator, float fallback)
{
    if (!isfinite(numerator) || !isfinite(denominator)) {
        return fallback;
    }

    if (fabsf(denominator) < 1e-9f) {
        return fallback;
    }

    return numerator / denominator;
}

float ctrl_ensure_min_absf(float value, float min_abs, float fallback)
{
    if (!isfinite(value) || !isfinite(min_abs) || (min_abs <= 0.0f)) {
        return fallback;
    }

    if (fabsf(value) < min_abs) {
        return (value < 0.0f) ? -min_abs : min_abs;
    }

    return value;
}
