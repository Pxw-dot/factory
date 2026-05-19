/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       can_receive.c/h
  * @brief      there is CAN interrupt function  to receive motor data,
  *             and CAN send function to send motor current to control motor.
  *             这里是CAN中断接收函数，接收电机数据,CAN发送函数发送电机电流控制电机.
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "CAN_receive.h"
#include "main.h"



extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
//motor.data read
#define get_motor_measure(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
    }
    
void dm_motor_1_to_4_fbdata(motor_measure_t*motor,uint8_t Data[8])
{
    motor->last_ecd = motor->ecd;
    motor->ecd = (uint16_t)(Data[0] << 8 | Data[1]);
    motor->speed_rpm = (uint16_t)(Data[2] << 8 | Data[3]);
    motor->speed_rpm = (float)motor->speed_rpm/100.0f;
    motor->given_current = (uint16_t)(Data[4] << 8 | Data[5]);  
    motor->temperate = Data[6]; 
}

//void Cha_Get_Motor_Data(uint8_t i,uint8_t data[],motor_measure_t* Revice_Data)//?????????
//{
//	Revice_Data[i].last_ecd = motor_measure_t.;
//	Revice_Data[i].ecd = (data[0]<<8)|data[1];
//	Revice_Data[i].given_current = (data[4]<<8)|data[5];
//	Revice_Data[i].speed_rpm = (data[2]<<8)|data[3];
//	Revice_Data[i].temperate = data[6];
//}

//void Gim_Get_Motor_Data(uint8_t i,uint8_t data[],motor_measure_t* Revice_Data)//?????????
//{
//	Revice_Data[i].last_ecd = motor_measure_t.ecd;
//	Revice_Data[i].ecd = (data[0]<<8)|data[1];
//	Revice_Data[i].given_current = (data[4]<<8)|data[5];
//	Revice_Data[i].speed_rpm = (data[2]<<8)|data[3];
//	Revice_Data[i].temperate = data[6];
//}
motor_measure_t motor_joint[7];
motor_measure_t motor_damiao;

static CAN_TxHeaderTypeDef  gimbal_tx_message;
static uint8_t              gimbal_can_send_data[8];
static CAN_TxHeaderTypeDef  chassis_tx_message;
static uint8_t              chassis_can_send_data[8];

/**
  * @brief          hal CAN fifo call back, receive motor data
  * @param[in]      hcan, the point to CAN handle
  * @retval         none
  */
/**
  * @brief          hal库CAN回调函数,接收电机数据
  * @param[in]      hcan:CAN句柄指针
  * @retval         none
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
  if(hcan==&hcan1)
  {
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);

    switch (rx_header.StdId)
    {
        case CAN_3508_M1_ID:
            get_motor_measure(&motor_joint[0], rx_data);
        break;
        case CAN_3508_M2_ID:
            get_motor_measure(&motor_joint[3], rx_data);
        break;
        case CAN_3508_M3_ID:
			get_motor_measure(&motor_joint[4], rx_data);
        break;
        case CAN_3508_M4_ID:
            get_motor_measure(&motor_joint[5], rx_data);
        break;
//        case 0x302:
//            dm_motor_1_to_4_fbdata(&motor_damiao,rx_data);
//        break;
        default:
        {
            break;
        }
    }
  }
  else if(hcan==&hcan2)
  {
    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data);
    switch (rx_header.StdId)
    {
        case CAN_6020_M1_ID:
            get_motor_measure(&motor_joint[1], rx_data);
        break;
        case CAN_6020_M2_ID:
            get_motor_measure(&motor_joint[2], rx_data);
        break;
//         case CAN_6020_M3_ID:
//            get_motor_measure(&motor_joint[6], rx_data);
//        break;
        default:
        {
            break;
        }
    }
  }

}
/**
  * @brief          发送电机控制电流(0x205,0x206,0x207,0x208)
  * @param[in]      yaw: (0x205) 6020电机控制电流, 范围 [-30000,30000]
  * @param[in]      pitch: (0x206) 6020电机控制电流, 范围 [-30000,30000]
  * @param[in]      shoot: (0x207) 2006电机控制电流, 范围 [-10000,10000]
  * @param[in]      rev: (0x208) 保留，电机控制电流
  * @retval         none
  */
void CAN_cmd_gimbal(int16_t current1, int16_t current2, int16_t current3, int16_t current4)
{
    uint32_t send_mail_box;
    gimbal_tx_message.StdId = 0x1fe;
//    gimbal_tx_message.StdId = 0x1ff;
    gimbal_tx_message.IDE = CAN_ID_STD;
    gimbal_tx_message.RTR = CAN_RTR_DATA;
    gimbal_tx_message.DLC = 0x08;
    gimbal_can_send_data[0] = (current1 >> 8);
    gimbal_can_send_data[1] = current1;
    gimbal_can_send_data[2] = (current2 >> 8);
    gimbal_can_send_data[3] = current2;
    gimbal_can_send_data[4] = (current3 >> 8);
    gimbal_can_send_data[5] = current3;
    gimbal_can_send_data[6] = (current4 >> 8);
    gimbal_can_send_data[7] = current4;
    HAL_CAN_AddTxMessage(&GIMBAL_CAN, &gimbal_tx_message, gimbal_can_send_data, &send_mail_box);
}
/**
  * @brief          发送电机控制电流(0x201,0x202,0x203,0x204)
  * @param[in]      motor1: (0x201) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor2: (0x202) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor3: (0x203) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor4: (0x204) 3508电机控制电流, 范围 [-16384,16384]
  * @retval         none
  */
void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box;
	
	//CAN发送设置
    chassis_tx_message.StdId = 0x200;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08;
	
	//电流期望值拆分
    chassis_can_send_data[0] = motor1 >> 8;
    chassis_can_send_data[1] = motor1;
    chassis_can_send_data[2] = motor2 >> 8;
    chassis_can_send_data[3] = motor2;
    chassis_can_send_data[4] = motor3 >> 8;
    chassis_can_send_data[5] = motor3;
    chassis_can_send_data[6] = motor4 >> 8;
    chassis_can_send_data[7] = motor4;

	//CAN发送函数
    HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}
/**
  * @brief          返回底盘电机 3508电机数据指针
  * @param[in]      i: 电机编号,范围[0,3]
  * @retval         电机数据指针
  */
const motor_measure_t *get_joint_motor_measure_point(uint8_t i)
{
    return &motor_joint[i];
}

void CAN_cmd_damiao(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box;
	
	//CAN发送设置
    chassis_tx_message.StdId = 0x3FE;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08;
	
	//电流期望值拆分
    chassis_can_send_data[0] = motor1;
    chassis_can_send_data[1] = motor1>> 8;
    chassis_can_send_data[2] = motor2;
    chassis_can_send_data[3] = motor2>> 8;
    chassis_can_send_data[4] = motor3;
    chassis_can_send_data[5] = motor3>> 8;
    chassis_can_send_data[6] = motor4;
    chassis_can_send_data[7] = motor4>> 8;

	//CAN发送函数
    HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}
