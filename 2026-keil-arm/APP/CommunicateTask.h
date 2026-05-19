#ifndef _COMMUNICATETASK_H_
#define _COMMUNICATETASK_H_
#include "uart_bsp.h"
#include "ArmBehavior.h"
#include "cmsis_os.h"
typedef struct {
	FDCAN_HandleTypeDef *hcan;
    FDCAN_TxHeaderTypeDef Header;
    uint8_t Data[8];
}FDCAN_TxFrame_TypeDef;//发送数据结构体
void ChassisKeyControl(Motor_Parameters *RC_datas);
void CAN_cmd_TwoBoard(int16_t vx,int16_t vy,int16_t wz,int16_t Mode);
#endif
