#include "uart_rx.h"

#include <string.h>

#include "main.h"

extern UART_HandleTypeDef huart2;
extern TIM_HandleTypeDef htim16;
extern DMA_HandleTypeDef hdma_usart2_rx;

extern volatile int32_t R[NR * 3];
extern volatile int32_t COMMAND[NR];
extern volatile int32_t BUF_SIZE;
extern COMMUNICATION_STRUCT COMM;

extern void STOP_MOTOR(void);

void UART_RX_Handler(void)
{
    static int32_t CS = 0;
    static int32_t CS1 = 0;
    static int32_t CS2 = 0;
    static int32_t CST = 0;
    static volatile uint32_t write_ptr = 0;
    static uint32_t read_ptr = 0;
    static uint32_t SR = sizeof(R);

    if (COMM.uart_receiving == 0) {
        if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_IDLE)) {
            __HAL_UART_CLEAR_IDLEFLAG(&huart2);
            htim16.Instance->CNT = 0;
            COMM.uart_receiving = 1;
            return;
        }
    }

    if (COMM.uart_receiving == 1) {
        if (htim16.Instance->CNT > 1000) {
            COMM.uart_receiving = 2;
        }
    }

    if (COMM.uart_receiving == 2) {
        __HAL_UART_CLEAR_FLAG(&huart2, UART_FLAG_ORE | UART_FLAG_NE | UART_FLAG_FE);
        write_ptr = (SR - hdma_usart2_rx.Instance->CNDTR) / 4;
        while (read_ptr != write_ptr) {
            if ((write_ptr - read_ptr + BUF_SIZE) % BUF_SIZE >= NR) {
                if ((R[(read_ptr + NR - 1) % BUF_SIZE] == 201) && (R[read_ptr] == 200)) {
                    CS = 0;
                    for (int x = read_ptr; x < (read_ptr + NR - 2); x++) {
                        CST = R[x % BUF_SIZE] - 2 * R[x % BUF_SIZE] * (R[x % BUF_SIZE] < 0);
                        CS1 = CST / 65536;
                        CS2 = CST - CS1 * 65536;
                        CS = CS + CS1 + CS2;
                    }
                    if (CS == R[(read_ptr + NR - 2) % BUF_SIZE]) {
                        for (int x = 0; x < NR; x++) {
                            COMMAND[x] = R[(x + read_ptr) % BUF_SIZE];
                            COMM.com_recievd = UART_RCV;
                        }
                    }
                } else if (R[read_ptr] == 255) {
                    STOP_MOTOR();
                }
            } else if (R[read_ptr] == 255) {
                STOP_MOTOR();
            }
            read_ptr = (read_ptr + 1) % BUF_SIZE;
        }
        COMM.uart_receiving = 0;
    }
}
