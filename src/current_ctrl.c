#include "current_ctrl.h"

#include <math.h>

#include "control_safety.h"
#include "main.h"

extern DMA_HandleTypeDef hdma_adc2;
extern ADC_HandleTypeDef hadc2;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;

extern volatile uint16_t AD[Lad * 2];
extern volatile uint16_t bias[Lad * 2];
extern volatile uint8_t tosend;

extern volatile CURRENT_STRUCT I;
extern MOTOR_STRUCT M;

static float clampf_local(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

void CurrentCtrl(void)
{
    static uint16_t j_curr = 0;
    static int8_t CP0 = 0;
    static uint32_t tim2 = 0;
    float ki_guard = ctrl_ensure_min_absf(I.ki, CTRL_MIN_I_KI, CTRL_DEFAULT_I_KI);

    hdma_adc2.DmaBaseAddress->IFCR |= 1;
    I.meas = (float)(AD[Lad * (I.CP > 0)] - bias[I.CP]) * I.factor;
    if (I.PWM < 0) {
        I.meas = -I.meas;
    }
    I.e = (I.tar - I.meas) / M.busv;
    I.int_t = I.int_l + I.e;
    I.int_t = I.int_t + I.int_h;
    if ((I.meas > I.max) || (I.meas < -I.max)) {
        M.on = 0;
    }
    if (I.int_t > I.int_max) {
        I.int_t = I.int_max;
        I.int_l = 0;
        I.int_h = I.int_t;
    }
    if (I.int_t < -I.int_max) {
        I.int_t = -I.int_max;
        I.int_l = 0;
        I.int_h = I.int_t;
    }
    I.p = I.kp * I.e;
    I.i = I.ki * I.int_t;
    I.PWM = (I.p + I.i);
    if (M.curr_mode == PWM) {
        I.PWM = (float)(I.PWMAX) * M.win_cnt / 100;
    }
    if (M.on == 0) {
        I.PWM = 0;
        I.int_t = 0;
        I.int_l = 0;
        I.int_h = 0;
    }
    if (I.PWM > I.PWMAX) {
        I.PWM16 = I.PWMAX2;
        if (I.p > I.PWMAX) {
            I.int_l = 0;
            I.int_h = 0;
        } else {
            I.int_l = (I.PWMAX - I.p) / ki_guard - I.int_h;
        }
    } else if (I.PWM >= 0) {
        I.PWM16 = I.PWM * 0.5;
        I.int_l = I.int_l + I.e;
    }
    if (I.PWM < -I.PWMAX) {
        I.PWM16 = I.PWMAX2;
        if (I.p < -I.PWMAX) {
            I.int_l = 0;
            I.int_h = 0;
        } else {
            I.int_l = (-I.PWMAX - I.p) / ki_guard - I.int_h;
        }
    } else if (I.PWM < 0) {
        I.PWM16 = -I.PWM * 0.5;
        I.int_l = I.int_l + I.e;
    }
    if (M.curr_mode == FOC) {
        float pwm_scale = fabsf(I.PWM) * 0.5f;
        float theta = M.elec_angle;
        float phase_shift = pi2 / 3.0f;

        if (pwm_scale > (float)I.PWMAX2) {
            pwm_scale = (float)I.PWMAX2;
        }
        if (I.PWM < 0) {
            theta += pi2 * 0.5f;
        }

        I.PW[0] = (uint16_t)clampf_local((float)I.PWMAX2 + pwm_scale * sinf(theta), 0.0f, (float)I.PWMAX);
        I.PW[1] = (uint16_t)clampf_local((float)I.PWMAX2 + pwm_scale * sinf(theta - phase_shift), 0.0f, (float)I.PWMAX);
        I.PW[2] = (uint16_t)clampf_local((float)I.PWMAX2 + pwm_scale * sinf(theta + phase_shift), 0.0f, (float)I.PWMAX);

        if (M.on > 0) {
            htim1.Instance->CCR1 = I.PW[0];
            htim1.Instance->CCR2 = I.PW[1];
            htim1.Instance->CCR3 = I.PW[2];
            htim1.Instance->CCER |= (1 << 3) + (1 << 7) + (1 << 11);
            htim1.Instance->EGR |= (1 << 5);
        }
    } else {
        I.PW[0] = I.PWMAX2 + I.PWM16 * ((M.polar[0] == 1) * (I.PWM > 0) + (M.polar[0] == 2) * (I.PWM <= 0) - (M.polar[0] == 2) * (I.PWM > 0) - (M.polar[0] == 1) * (I.PWM <= 0) + (M.polar[0] == 0));
        I.PW[1] = I.PWMAX2 + I.PWM16 * ((M.polar[1] == 1) * (I.PWM > 0) + (M.polar[1] == 2) * (I.PWM <= 0) - (M.polar[1] == 2) * (I.PWM > 0) - (M.polar[1] == 1) * (I.PWM <= 0) + (M.polar[1] == 0));
        I.PW[2] = I.PWMAX2 + I.PWM16 * ((M.polar[2] == 1) * (I.PWM > 0) + (M.polar[2] == 2) * (I.PWM <= 0) - (M.polar[2] == 2) * (I.PWM > 0) - (M.polar[2] == 1) * (I.PWM <= 0) + (M.polar[2] == 0));
        if (M.on > 0) {
            htim1.Instance->CCR1 = I.PW[0];
            htim1.Instance->CCR2 = I.PW[1];
            htim1.Instance->CCR3 = I.PW[2];
            htim1.Instance->CCER &= ~I.CCERN;
            htim1.Instance->CCER |= I.CCER;
            htim1.Instance->EGR |= (1 << 5);
        }
    }
    I.dir = (I.PWM >= 0) - (I.PWM < 0);
    I.CP = 1 * ((I.dir == -1) * (M.polar[1] == 1) + (I.dir == 1) * (M.polar[1] == 2)) + 2 * ((I.dir == -1) * (M.polar[2] == 1) + (I.dir == 1) * (M.polar[2] == 2));
    if (I.CP != CP0) {
        hadc2.Instance->CR |= (1 << 4);
        while ((hadc2.Instance->CR & (1 << 4)) > 0) {
        }
        hadc2.Instance->SQR1 &= ~((0b11111) << 6);
        hadc2.Instance->SQR1 |= (16 << 6) * (I.CP != 2) + (18 << 6) * (I.CP == 2);
        hadc2.Instance->CR |= (1 << 2);
        CP0 = I.CP;
    }
    I.dbg = ((htim1.Instance->CR1) & 16) == 16;
    I.dbg = htim2.Instance->CNT - tim2;
    tim2 = htim2.Instance->CNT;
    while (I.int_l > 100) {
        I.int_l = I.int_l - 100;
        I.int_h = I.int_h + 100;
    }
    while (I.int_l < -100) {
        I.int_l = I.int_l + 100;
        I.int_h = I.int_h - 100;
    }
    I.filt = I.filt * 0.95 + I.meas * 0.05;
    I.meas_hd[j_curr] = 0x7FFF + (int16_t)(I.meas);
    j_curr++;
    if (j_curr >= I.l_hd) {
        j_curr = 0;
        tosend = 1;
    }
}
