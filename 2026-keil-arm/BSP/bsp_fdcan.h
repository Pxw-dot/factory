#ifndef _BSP_FDCAN_H_
#define _BSP_FDCAN_H_

#include "main.h"
#include "fdcan.h"
#include "struct_typedef.h"
#include "detect_task.h"

#define hcan_t FDCAN_HandleTypeDef

#define CAN_CLASS   0
#define CAN_FD_BRS  1

#define CAN_BR_125K 0
#define CAN_BR_200K 1
#define CAN_BR_250K 2
#define CAN_BR_500K 3
#define CAN_BR_1M   4
#define CAN_BR_2M   5
#define CAN_BR_2M5  6
#define CAN_BR_3M2  7
#define CAN_BR_4M   8
#define CAN_BR_5M   9


/*****************DJI电机数据回收结构体********************/ 
typedef struct 
{
		uint16_t ecd; //转子机械角度 0-8191
    int16_t rpm; // 转子转速值 r/min
    int16_t given_current; //当前电流值 -16384-16384
    uint8_t temperate; //Temp/度
    uint16_t last_ecd; //上一次的机械角度
		uint8_t error_fed;
		//8--超压				9--欠压		A--过电流		B--MOS过温		C--电机线圈过温
		//D--通讯丢失		E--过载
}Revice_Motro;



void bsp_can_init(void);
void CAN_cmd_chassis(int16_t M1,int16_t M2);
void fdcanx_send_data(hcan_t *hfdcan, uint16_t id, uint8_t *data, uint32_t len);
void DJI_Get_Motor_Data(uint8_t i,uint8_t data[],Revice_Motro* Revice_Data);
Revice_Motro *get_Chassis_Motor_Measure_Point(uint8_t i);

#endif



