#include "command_dispatcher.h"

#include <string.h>

#include "control_safety.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim4;

extern volatile int32_t COMMAND[NR];
extern volatile int32_t CAN[LCAN / 4];

extern POSITION_STRUCT P;
extern CURRENT_STRUCT I;
extern MOTOR_STRUCT M;
extern BALAM_STRUCT BALAM;
extern COMMUNICATION_STRUCT COMM;
extern BUTTON_STRUCT BUT;
extern PROFILE_STRUCT PRF;

extern void CAN_SND(void);

void Command_Dispatch(const CommandDispatchContext *ctx)
{
    if (COMM.com_recievd <= NONE) {
        return;
    }

    if (COMM.com_recievd == UART_RCV) {
        BUT.mode = 0;
        BUT.zeroed = 0;
        memcpy((void *)CAN, (const void *)COMMAND, LCAN);
        CAN[0] = 0x40000000;
        CAN_SND();
        COMM.is_master = 1;
    }

    if (COMM.com_recievd == CAN_RCV) {
        BUT.mode = 0;
        BUT.zeroed = 0;
        COMM.is_master = 0;
    }

    *(ctx->vfilt_end) = 0;
    P.motion_comp = 0;
    P.in_win = 0;

    I.kp = (float)(COMMAND[1]) / 1000 * 15 * 170;
    I.ki = (float)(COMMAND[2]) / 1000 * 15 * 170;
    I.ki = ctrl_ensure_min_absf(I.ki, CTRL_MIN_I_KI, CTRL_DEFAULT_I_KI);
    PRF.tar_pos = COMMAND[3];
    PRF.tar_vel = COMMAND[4];
    PRF.tar_acc = COMMAND[5];
    I.int_max = ctrl_safe_divf((float)I.PWMAX, I.ki, (float)I.PWMAX / CTRL_DEFAULT_I_KI);

    *(ctx->curmax) = (float)(COMMAND[6]);
    M.win_cnt = COMMAND[7];
    *(ctx->win_t) = COMMAND[8];
    *(ctx->pos_err_lim) = COMMAND[9];

    *(ctx->pos_kp) = 0.001f * (float)(COMMAND[10]);
    *(ctx->pos_ki) = 0.001f * (float)(COMMAND[11]);
    *(ctx->pos_kd) = 0.001f * (float)(COMMAND[12]);
    *(ctx->fdfwd) = 0.001f * (float)(COMMAND[13]);
    *(ctx->pos_ki) = ctrl_ensure_min_absf(*(ctx->pos_ki), CTRL_MIN_POS_KI, CTRL_DEFAULT_POS_KI);

    M.curr_mode = FOC;
    M.stand = 0;
    ctx->gpio7_init->Mode = GPIO_MODE_INPUT;
    HAL_GPIO_Init(GPIOB, ctx->gpio7_init);
    HAL_TIM_IC_Start(&htim4, TIM_CHANNEL_1);

    if (PRF.tar_acc == CTRL_MODE_TOKEN_TORQUE) {
        M.stand = 1;
        M.curr_mode = TORQUE;
        HAL_TIM_IC_Stop(&htim4, TIM_CHANNEL_1);
        ctx->gpio7_init->Mode = GPIO_MODE_OUTPUT_PP;
        HAL_GPIO_Init(GPIOB, ctx->gpio7_init);
        HAL_GPIO_WritePin(GPIOB, 1 << 7, 0);
    }
    if (PRF.tar_acc == CTRL_MODE_TOKEN_PWM) {
        M.curr_mode = PWM;
    }
    if (PRF.tar_acc == CTRL_MODE_TOKEN_CONST_STAND) {
        M.stand = 1;
        M.curr_mode = CONST;
    }
    if (PRF.tar_acc == CTRL_MODE_TOKEN_CONST) {
        M.curr_mode = CONST;
    }
    if (PRF.tar_acc == CTRL_MODE_TOKEN_PWM_STAND) {
        M.stand = 1;
        M.curr_mode = PWM;
    }
    if (PRF.tar_acc == CTRL_MODE_TOKEN_SIN) {
        M.stand = 1;
        M.curr_mode = SIN;
        BALAM.freq = M.win_cnt * 0.00000001f;
        BALAM.t0 = htim2.Instance->CNT;
        BALAM.a = *(ctx->curmax) * (1 - 0.005f * *(ctx->win_t));
        BALAM.b = *(ctx->curmax) * (0.005f * *(ctx->win_t));
    }
    if (PRF.tar_acc == CTRL_MODE_TOKEN_RAMP) {
        M.stand = 1;
        M.curr_mode = RAMP;
        BALAM.freq = M.win_cnt * 0.00000001f;
        BALAM.t0 = htim2.Instance->CNT;
        BALAM.a = *(ctx->curmax) * (1 - 0.01f * *(ctx->win_t));
        BALAM.b = *(ctx->curmax) * (0.01f * *(ctx->win_t));
    }
    if (PRF.tar_acc == CTRL_MODE_TOKEN_BIASED_RAMP) {
        M.stand = 1;
        M.curr_mode = BIASED_RAMP;
        BALAM.freq = M.win_cnt * 0.00000001f;
        BALAM.t0 = htim2.Instance->CNT;
        BALAM.a = *(ctx->curmax) * (1 - 0.01f * *(ctx->win_t));
        BALAM.b = *(ctx->curmax) * (0.01f * *(ctx->win_t));
    }

    M.type = COMMAND[NR - 4] & 1;
    *(ctx->to_hold) = COMMAND[NR - 4] & 4;

    if ((COMMAND[NR - 4] & 2) > 0) {
        *(ctx->pos) = 0;
        PRF.pos = 0;
        PRF.pos_l = 0;
        PRF.pos_h = 0;
        P.int_l = 0;
        P.int_h = 0;
    }

    M.on = 1;
    *(ctx->com_num) = COMMAND[NR - 3];
    *(ctx->ip_max) = ctrl_safe_divf(*(ctx->curmax), *(ctx->pos_ki), *(ctx->curmax) / CTRL_DEFAULT_POS_KI);
    PRF.pos_temp = PRF.pos;

    if (M.type == FAULHABER) {
        *(ctx->hs0) = ~(*(ctx->hs0));
        *(ctx->hs0) = *(ctx->hs0) & 7;
    }

    htim1.Instance->BDTR |= (1 << 15);
    COMM.com_recievd = NONE;
}
