#ifndef COMMAND_DISPATCHER_H
#define COMMAND_DISPATCHER_H

#include "main.h"

typedef struct {
    GPIO_InitTypeDef *gpio7_init;
    volatile uint8_t *vfilt_end;
    volatile float *pos_kp;
    volatile float *pos_ki;
    volatile float *pos_kd;
    volatile float *curmax;
    volatile float *win_t;
    volatile float *pos_err_lim;
    float *fdfwd;
    volatile float *ip_max;
    volatile uint16_t *com_num;
    volatile float *to_hold;
    volatile int8_t *hs0;
    volatile float *pos;
} CommandDispatchContext;

void Command_Dispatch(const CommandDispatchContext *ctx);

#endif
