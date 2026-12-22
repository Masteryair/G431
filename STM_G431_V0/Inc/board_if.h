#ifndef BOARD_IF_H
#define BOARD_IF_H

#include <stddef.h>

#include "control_types.h"

void board_init(void);
void board_step_timebase(void);
float board_get_dt(void);
measurement_t board_get_measurement(void);
void board_apply_pwm(const pwm_command_t* pwm);
int board_uart_read_line(char* out, size_t out_len);
void board_uart_write(const char* text);
void board_set_enabled(int enabled);

#endif
