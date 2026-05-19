#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "main.h"

#define CHASSIS_CAN hcan1
#define GIMBAL_CAN hcan2

/* CAN send and receive ID */
typedef enum
{
    CAN_CHASSIS_ALL_ID = 0x200,
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x203,
    CAN_3508_M4_ID = 0x204,
    
    CAN_GIMBAL_ALL_ID = 0x1fe,
    CAN_6020_M1_ID = 0x205,
    CAN_6020_M2_ID = 0x206,
    CAN_6020_M3_ID = 0x207,
    CAN_6020_M4_ID = 0x208,
} can_msg_id_e;

//rm motor data  电机数据回收结构体
typedef struct
{
    uint16_t ecd;				//转子机械角度0-8191
    int16_t speed_rpm;			//转子转速
    int16_t given_current;		//电流值-16384-16384
    uint8_t temperate;			
    int16_t last_ecd;
	int ecd_SUM;   // 总编码值
	int Last_ecd;  // 上一次的编码值
	int ecd_error; // 编码值变化量
//	int16_t	 	speed_rpm;
//    int16_t  	real_current;
//    int16_t  	given_current;
//    uint8_t  	hall;
//	uint16_t 	angle;				//abs angle range:[0,8191]
//	uint16_t 	last_angle;	//abs angle range:[0,8191]
//	uint16_t	offset_angle;
//	int32_t		round_cnt;
//	int32_t		total_angle;
//	uint8_t			buf_idx;
//	int16_t			angle_buf[FILTER_BUF_LEN];
//	int16_t			fited_angle;
//	uint32_t			msg_cnt;
} motor_measure_t;
/**
  * @brief          发送电机控制电流(0x205,0x206,0x207,0x208)
  * @param[in]      yaw: (0x205) 6020电机控制电流, 范围 [-30000,30000]
  * @param[in]      pitch: (0x206) 6020电机控制电流, 范围 [-30000,30000]
  * @param[in]      shoot: (0x207) 2006电机控制电流, 范围 [-10000,10000]
  * @param[in]      rev: (0x208) 保留，电机控制电流
  * @retval         none
  */
extern void CAN_cmd_gimbal(int16_t current1, int16_t current2, int16_t current3, int16_t current4);


/**
  * @brief          发送电机控制电流(0x201,0x202,0x203,0x204)
  * @param[in]      motor1: (0x201) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor2: (0x202) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor3: (0x203) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor4: (0x204) 3508电机控制电流, 范围 [-16384,16384]
  * @retval         none
  */
extern void CAN_cmd_chassis(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);

/**
  * @brief          返回joint电机 3508,6020电机数据指针
  * @param[in]      i: 电机编号,范围[0,6]
  * @retval         电机数据指针
  */
extern const motor_measure_t *get_joint_motor_measure_point(uint8_t i);
void dm_motor_1_to_4_fbdata(motor_measure_t*motor,uint8_t Data[8]);
void CAN_cmd_damiao(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);

#endif
