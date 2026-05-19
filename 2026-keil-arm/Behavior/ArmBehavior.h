#ifndef _ARMBEHAVIOR_H_
#define _ARMBEHAVIOR_H_

#include "main.h"
#include "pid.h"
#include "uart_bsp.h"
#include "bsp_fdcan.h"
#include "user_lib.h"
#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"


//YAW 4340p
#define PID_YAW_LOCATION_KP  1.1f
#define PID_YAW_LOCATION_KI  0.0f
#define PID_YAW_LOCATION_KD  0.1f
#define PID_YAW_LOCATION_MAXOUT  100.0f
#define PID_YAW_LOCATION_MAXIOUT  0.0f

#define PID_YAW_SPEED_KP  3.0f
#define PID_YAW_SPEED_KI  0.0f
#define PID_YAW_SPEED_KD  4.0f
#define PID_YAW_SPEED_MAXOUT  25.0f
#define PID_YAW_SPEED_MAXIOUT  0.0f

//PITCH1 8009
#define PID_PITCH1_LOCATION_KP  1.15f
#define PID_PITCH1_LOCATION_KI  0.0f
#define PID_PITCH1_LOCATION_KD  0.55f
#define PID_PITCH1_LOCATION_MAXOUT  50.0f
#define PID_PITCH1_LOCATION_MAXIOUT  0.0f

#define PID_PITCH1_SPEED_KP  2.40f
#define PID_PITCH1_SPEED_KI  0.0f
#define PID_PITCH1_SPEED_KD  3.85f
#define PID_PITCH1_SPEED_MAXOUT  50.0f
#define PID_PITCH1_SPEED_MAXIOUT  0.0f

//PITCH2	 6248
#define PID_PITCH2_LOCATION_KP  1.0f
#define PID_PITCH2_LOCATION_KI  0.0f
#define PID_PITCH2_LOCATION_KD  0.0f
#define PID_PITCH2_LOCATION_MAXOUT  50.0f
#define PID_PITCH2_LOCATION_MAXIOUT  0.0f

#define PID_PITCH2_SPEED_KP  5.0f
#define PID_PITCH2_SPEED_KI  0.0f
#define PID_PITCH2_SPEED_KD  4.0f
#define PID_PITCH2_SPEED_MAXOUT  50.0f
#define PID_PITCH2_SPEED_MAXIOUT  0.0f

//ROLL1	 4310
#define PID_ROLL1_LOCATION_KP  0.0f
#define PID_ROLL1_LOCATION_KI  0.0f
#define PID_ROLL1_LOCATION_KD  0.0f
#define PID_ROLL1_LOCATION_MAXOUT  0.0f
#define PID_ROLL1_LOCATION_MAXIOUT  0.0f

#define PID_ROLL1_SPEED_KP  0.0f
#define PID_ROLL1_SPEED_KI  0.0f
#define PID_ROLL1_SPEED_KD  0.0f
#define PID_ROLL1_SPEED_MAXOUT  0.0f
#define PID_ROLL1_SPEED_MAXIOUT  0.0f

//PITCH3	 3508
#define PID_PITCH3_LOCATION_KP  125.0f
#define PID_PITCH3_LOCATION_KI  0.3f
#define PID_PITCH3_LOCATION_KD  20.0f
#define PID_PITCH3_LOCATION_MAXOUT  10000.0f
#define PID_PITCH3_LOCATION_MAXIOUT  5000.0f

#define PID_PITCH3_SPEED_KP  8.2f
#define PID_PITCH3_SPEED_KI  0.0f
#define PID_PITCH3_SPEED_KD  3.5f
#define PID_PITCH3_SPEED_MAXOUT  15000.0f
#define PID_PITCH3_SPEED_MAXIOUT  0.0f

//ROLL2	 2006
#define PID_ROLL2_LOCATION_KP  90.0f
#define PID_ROLL2_LOCATION_KI  0.0f
#define PID_ROLL2_LOCATION_KD  20.0f
#define PID_ROLL2_LOCATION_MAXOUT  9000.0f
#define PID_ROLL2_LOCATION_MAXIOUT  1000.0f

#define PID_ROLL2_SPEED_KP  8.0f
#define PID_ROLL2_SPEED_KI  0.0f
#define PID_ROLL2_SPEED_KD  4.0f
#define PID_ROLL2_SPEED_MAXOUT  9000.0f
#define PID_ROLL2_SPEED_MAXIOUT  0.0f

//grip	 3507
#define PID_GRIP_LOCATION_KP  0.0f
#define PID_GRIP_LOCATION_KI  0.0f
#define PID_GRIP_LOCATION_KD  0.0f
#define PID_GRIP_LOCATION_MAXOUT  0.0f
#define PID_GRIP_LOCATION_MAXIOUT  0.0f

#define PID_GRIP_SPEED_KP  0.0f
#define PID_GRIP_SPEED_KI  0.0f
#define PID_GRIP_SPEED_KD  0.0f
#define PID_GRIP_SPEED_MAXOUT  0.0f
#define PID_GRIP_SPEED_MAXIOUT  0.0f



// 常数集中定义
#define PI_MATH 3.1415926535f
#define PI (3.14159265358979323846f)
//夹爪开闭
typedef enum
{
	grip_OFF,
	grip_ON,
} Grip_Mode_e;

//模式枚举
typedef enum
{
    ROBOTARM_RELAX = 0,
    ROBOTARM_RC,
    ROBOTARM_INIT,
    ROBOTARM_KEY,
    ROBOTARM_CUSTOMER,
    ROBOTARM_ACTION,
    ROBOTARM_DISIBLE
}Robot_Arm_Mode_e;

//机械臂位置信息
typedef enum
{
	AXIE_Yaw = 0,      //4310
	AXIE_Pitch1,    //8009
	AXIE_Pitch2,    //6248
	AXIE_Roll1,      //4310
	AXIE_Pitch3,    //3508
	AXIE_Roll2,     //6220
	AXIE_grip,      //3507

	AXIE_EYE,
} Axie_e;

typedef struct
{
	Revice_Motro *DJI_Revice_MotorData; 
	motor_t *DM_Revice_MotorData;
	float ecd_SUM;   // 总编码值
	float Last_ecd;  // 上一次的编码值
	float ecd_error; // 编码值变化量
	float Speed_Set;   // 设定速度
} Robot_Arm_Motor_Encoder_Typedef_s;



typedef struct
{
	float Ratio;	 // 转换比例	(编码值 -> 角度 ) 单位：( dge / ecd )
	float Angle;	 // 当前角度
	float Angle_Max; // 最大角度
	float Angle_Min; // 最小角度
} Joint_Parameter_Typedef_s;

//机械臂位置结构体
typedef struct
{
	float Yaw;      //4310
	float Pitch1;    //8009
	float Pitch2;    //6248
	float Roll1;      //4310
	float Pitch3;    //3508
	float Roll2;     //6220
	float grip;      //4310

} Arm_Location_Typedef_s;

// typedef struct
// {
// 	Robot_Arm_Motor_Encoder_Typedef_s MotorData[7]; // 7个电机的数据

// } Robot_Arm_Motor_Typedef_s;

// // 关节到位情况，供路径点使用
typedef enum
{
	ROBOTARM_LOCATION_NOTREADY,
	ROBOTARM_LOCATION_READY,
} RobotArm_Location_State_Typedef_e;	

typedef struct 
{
    RobotArm_Location_State_Typedef_e Yaw;      //4310
    RobotArm_Location_State_Typedef_e Pitch1;    //8009
    RobotArm_Location_State_Typedef_e Pitch2;    //6248
    RobotArm_Location_State_Typedef_e Roll1;      //4310
    RobotArm_Location_State_Typedef_e Pitch3;    //3508
    RobotArm_Location_State_Typedef_e Roll2;     //2006
    RobotArm_Location_State_Typedef_e grip;      //4310
} RobotArm_Location_States_Typedef_s;  //关节到位情况,给到每个位置判断


typedef struct 
{
    union 
    {
        Arm_Location_Typedef_s Struct; // 通过结构体访问成员，方便对单个成员操作
        float Array[7];             // 通过数组访问成员，方便循环操作
	} Arm_Location_Aim;				   // 机械臂目标位置	

    union 
    {
        Arm_Location_Typedef_s Struct; // 通过结构体访问成员，方便对单个成员操作
        float Array[7];             // 通过数组访问成员，方便循环操作
	} Arm_Location_Now;				   // 机械臂目标位置	

	union
	{
		RobotArm_Location_States_Typedef_s Struct;	// 通过结构体访问成员，方便对单个成员操作
		RobotArm_Location_State_Typedef_e Array[7]; // 通过数组访问结构体成员，方便写循环
	} RobotArm_Location_States;						// 机械臂到位情况
   
	Robot_Arm_Motor_Encoder_Typedef_s All[7];	// 电机数据

	Joint_Parameter_Typedef_s Joint_Parameters[7];	// 电机参数

	const RC_ctrl_t *RC_Data;

	Robot_Arm_Mode_e RobotArm_Mode;
	Robot_Arm_Mode_e RobotArm_Mode_Last;

	Grip_Mode_e Grip_Mode;
    
}Motor_Parameters;



static const float JOINT_MOTOR_LOCATION_KP[7] = {PID_YAW_LOCATION_KP,PID_PITCH1_LOCATION_KP,PID_PITCH2_LOCATION_KP, PID_ROLL1_LOCATION_KP,PID_PITCH3_LOCATION_KP,PID_ROLL2_LOCATION_KP,PID_GRIP_LOCATION_KP};
static const float JOINT_MOTOR_LOCATION_KI[7] = {PID_YAW_LOCATION_KI,PID_PITCH1_LOCATION_KI,PID_PITCH2_LOCATION_KI, PID_ROLL1_LOCATION_KI,PID_PITCH3_LOCATION_KI,PID_ROLL2_LOCATION_KI,PID_GRIP_LOCATION_KI};
static const float JOINT_MOTOR_LOCATION_KD[7] = {PID_YAW_LOCATION_KD,PID_PITCH1_LOCATION_KD,PID_PITCH2_LOCATION_KD, PID_ROLL1_LOCATION_KD,PID_PITCH3_LOCATION_KD,PID_ROLL2_LOCATION_KD,PID_GRIP_LOCATION_KD};
static const float JOINT_MOTOR_LOCATION_MAXOUT[7] = {PID_YAW_LOCATION_MAXOUT,PID_PITCH1_LOCATION_MAXOUT,PID_PITCH2_LOCATION_MAXOUT, PID_ROLL1_LOCATION_MAXOUT,PID_PITCH3_LOCATION_MAXOUT,PID_ROLL2_LOCATION_MAXOUT,PID_GRIP_LOCATION_MAXOUT};
static const float JOINT_MOTOR_LOCATION_MAXIOUT[7] = {PID_YAW_LOCATION_MAXIOUT,PID_PITCH1_LOCATION_MAXIOUT,PID_PITCH2_LOCATION_MAXIOUT, PID_ROLL1_LOCATION_MAXIOUT,PID_PITCH3_LOCATION_MAXIOUT,PID_ROLL2_LOCATION_MAXIOUT,PID_GRIP_LOCATION_MAXIOUT};
												
static const float JOINT_MOTOR_SPEED_KP[7] = {PID_YAW_SPEED_KP,PID_PITCH1_SPEED_KP,PID_PITCH2_SPEED_KP, PID_ROLL1_SPEED_KP,PID_PITCH3_SPEED_KP,PID_ROLL2_SPEED_KP,PID_GRIP_SPEED_KP};
static const float JOINT_MOTOR_SPEED_KI[7] = {PID_YAW_SPEED_KI,PID_PITCH1_SPEED_KI,PID_PITCH2_SPEED_KI, PID_ROLL1_SPEED_KI,PID_PITCH3_SPEED_KI,PID_ROLL2_SPEED_KI,PID_GRIP_SPEED_KI};
static const float JOINT_MOTOR_SPEED_KD[7] = {PID_YAW_SPEED_KD,PID_PITCH1_SPEED_KD,PID_PITCH2_SPEED_KD, PID_ROLL1_SPEED_KD,PID_PITCH3_SPEED_KD,PID_ROLL2_SPEED_KD,PID_GRIP_SPEED_KD};
static const float JOINT_MOTOR_SPEED_MAXOUT[7] = {PID_YAW_SPEED_MAXOUT,PID_PITCH1_SPEED_MAXOUT,PID_PITCH2_SPEED_MAXOUT, PID_ROLL1_SPEED_MAXOUT,PID_PITCH3_SPEED_MAXOUT,PID_ROLL2_SPEED_MAXOUT,PID_GRIP_SPEED_MAXOUT};
static const float JOINT_MOTOR_SPEED_MAXIOUT[7] = {PID_YAW_SPEED_MAXIOUT,PID_PITCH1_SPEED_MAXIOUT,PID_PITCH2_SPEED_MAXIOUT, PID_ROLL1_SPEED_MAXIOUT,PID_PITCH3_SPEED_MAXIOUT,PID_ROLL2_SPEED_MAXIOUT,PID_GRIP_SPEED_MAXIOUT};
												


// 关节数据	/*-------------------------------------------------*/
static const float JOINT_ANGLE_INIT[7] = {0, 0, 0, 0, 0, 0, 0};// [0]Yaw, [1]Pitch1, [2]Pitch2,[3]Roll1, [4]Pitch3, [5]Roll2, [6]grip
extern float JOINT_ANGLE_MAX[7];	// [0]Yaw1, [1]Yaw2, [2]Roll,[3]Pitch
extern float JOINT_ANGLE_MIN[7];	// [0]Yaw1, [1]Yaw2, [2]Roll,[3]Pitch
static const float JOINT_RATIO[7]={
	360.0f /3.14f/2.0f  , //4340
	360.0f /12.5f/4.0f * 9.0f, //8009
	360.0f /3.14f/2.0f,//6248p
	360.0f /3.14f/2.0f,//4310
	1.0f / ((8191 * (3591.0f / 187.0f)) / 360.0f) * (25.0f/35.0f),//3508
	1.0f / ((8191 * 36.0f) / 360.0f) * (22.0f/34.0f),//2006
	360.0f /12.5f/2.0f
	}; // 转换比例	(编码值 -> 角度 ) 单位：( dge / ecd )


//11

/****************函数声明区*********************** */
Motor_Parameters * get_Robot_Arm_Datas_Point(void);
void Joint_init(void);
void elseInit(void);
void Motors_Data_Update(void);
void PID_Loop(void);
void Motors_Control_Loop(void);
void RobotArmMotorControl(Motor_Parameters *RobotArmLocationControl);

void RobotArmAimLocationSet_Free(Motor_Parameters *RobotArmLocation, Axie_e Axie, float Value);
void RobotArmAimLocationSet(Motor_Parameters *RobotArmLocation, Axie_e Axie, float Value);
void RobotArmAimLocationDeltaSet(Motor_Parameters *RobotArmLocation, Axie_e Axie, float DeltaValue);



#endif
