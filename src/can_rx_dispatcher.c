#include "can_rx_dispatcher.h"

#include <string.h>

#include "main.h"

#define CAN_FULL_LIMIT 1000U

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_RxHeaderTypeDef rxHeader1;

extern volatile int32_t rxCAN[LCAN / 4 + 1];
extern volatile int32_t COMMAND[NR];
extern volatile int32_t R[NR * 3];

extern COMMUNICATION_STRUCT COMM;
extern MOTOR_STRUCT M;
extern POSITION_STRUCT P;

extern int16_t CAN_RCV_DATA;

extern void CAN_RST(void);

void CAN_RX_Dispatch(uint16_t *can_full)
{
    while (((hfdcan1.Instance->RXF0S) & 15) > 0) {
        HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rxHeader1, (uint8_t *)rxCAN);
        if (rxCAN[0] == 0x40000000) {
            COMM.com_recievd = CAN_RCV;
            memcpy((void *)COMMAND, (const void *)rxCAN, LCAN);
            R[NR - 1] = 201;
            R[0] = 200;
        }
        if (rxCAN[0] == 0x40000001) {
            M.on = 0;
            P.int_l = 0;
            P.int_h = 0;
        }
        if (rxCAN[0] == 0) {
            CAN_RCV_DATA = (int16_t)rxCAN[1];
        }
    }

    if ((*can_full) > CAN_FULL_LIMIT) {
        CAN_RST();
        *can_full = 0;
    }
}
