#ifndef __FDCAN_USER_H
#define __FDCAN_USER_H
#include "fdcan.h"
#include "stdbool.h"

typedef struct {
	FDCAN_HandleTypeDef *hcan;
    FDCAN_TxHeaderTypeDef Header;
    uint8_t Data[8];
}FDCAN_TxFrame_TypeDef;//发送数据结构体
typedef struct {
	FDCAN_HandleTypeDef *hcan;
    FDCAN_RxHeaderTypeDef Header;
    uint8_t Data[8];
} FDCAN_RxFrame_TypeDef;//接收数据结构体
typedef enum{

  DM_4310,
  DM_6220,
  DM_6215,
  DM_Motor_Type_Num,

}DM_Motor_Type_e;


typedef struct 
{
  int16_t  State; 	/*!< Motor ERROR Message */
  uint16_t  P_int;
  uint16_t  V_int;
  uint16_t  T_int;
  float  Position;   /*!< Motor Positon */
  float  Velocity;   /*!< Motor Velocity  */
  float  Torque;  /*!< Motor Torque */
  float  Temperature_MOS;   /*!< Motor Temperature_MOS */
  float  Temperature_Rotor;   /*!< Motor Temperature_Rotor */
  float  Angle;	
}DM_Motor_GeneralInfo_Typedef;


typedef struct
{
  uint32_t TxStdId;   
  uint32_t RxStdId;  
}DM_Motor_CANFrameInfo_typedef;

typedef struct
{
	bool Init;
	uint16_t ID;
    DM_Motor_CANFrameInfo_typedef DM_Motor_CANFrameInfo;
	DM_Motor_Type_e Type;
	DM_Motor_GeneralInfo_Typedef Data;   /*!< information for the Motor Device */

}DM_Motor_Info_Typedef;

typedef struct
{
    uint16_t ecd;				//转子机械角度0-8191
    int16_t speed_rpm;			//转子转速
    int16_t last_speed_rpm;
    int16_t given_current;		//电流值-16384-16384
    uint8_t temperate;			
    int16_t last_ecd;
} motor_measure_t;

typedef enum
{
    CAN_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x203,
    CAN_3508_M4_ID = 0x204,
    
    CAN_GIMBAL_ALL_ID = 0x1FE,
    CAN_6020_M1_ID = 0x205,
    CAN_6020_M2_ID = 0x206,
    CAN_6020_M3_ID = 0x207,
    CAN_6020_M4_ID = 0x208,
    
    CAN_DM_ID = 0x3FE,
    CAN_8009_ID = 0x301,
    
} can_msg_id_e;
void DJ_Motor_Enable(FDCAN_TxFrame_TypeDef *TxFrame,uint32_t TxStdId,int16_t current1,int16_t current2,int16_t current3,int16_t current4);
void dm_current_set(FDCAN_TxFrame_TypeDef *TxFrame,uint32_t TxStdId,int16_t current1,int16_t current2,int16_t current3,int16_t current4);
void fdcan1_filter_init(void);
void fdcan2_filter_init(void);
void fdcan3_filter_init(void);
const motor_measure_t *get_chassis_drive_motor_measure_point(uint8_t i);
const motor_measure_t *get_chassis_course_motor_measure_point(uint8_t i);
#endif
