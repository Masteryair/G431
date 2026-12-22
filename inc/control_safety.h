#ifndef CONTROL_SAFETY_H
#define CONTROL_SAFETY_H

#include <stdint.h>

#define CTRL_MIN_I_KI 0.001f
#define CTRL_DEFAULT_I_KI 1.0f

#define CTRL_MIN_POS_KI 0.001f
#define CTRL_DEFAULT_POS_KI 0.1f

#define CTRL_MODE_TOKEN_TORQUE 838383L
#define CTRL_MODE_TOKEN_PWM 939393L
#define CTRL_MODE_TOKEN_CONST_STAND 949494L
#define CTRL_MODE_TOKEN_CONST 959595L
#define CTRL_MODE_TOKEN_PWM_STAND 969696L
#define CTRL_MODE_TOKEN_SIN 979797L
#define CTRL_MODE_TOKEN_RAMP 989898L
#define CTRL_MODE_TOKEN_BIASED_RAMP 989899L

float ctrl_safe_divf(float numerator, float denominator, float fallback);
float ctrl_ensure_min_absf(float value, float min_abs, float fallback);

#endif
