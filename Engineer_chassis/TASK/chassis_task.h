#ifndef __CHASSIS_TASK_H
#define __CHASSIS_TASK_H
#include "struct_typedef.h"
#include "pid.h"
#include "FDCAN_user.h"
#include "remote_control.h"
#include "BMI088driver.h"
#include "user_lib.h"
#include "communicate_task.h"
#define HALF_MAX_SPEED  1.80f
#define MAX_SPEED		3.50f

/* --------------------------------------yaw轴-------------------------------------------------*/

#define YAW_ANGLE_PID_KP                 30.0f
#define YAW_ANGLE_PID_KI                 0.05f
#define YAW_ANGLE_PID_KD                 15.0f
#define YAW_PID_MAX_OUT            7.0f //最大输出值
#define YAW_PID_MAX_IOUT           0.5f

#define YAW_SPEED_PID_KP                 100.0f
#define YAW_SPEED_PID_KI                 1.0f
#define YAW_SPEED_PID_KD                 0.0f
#define YAW_SPEED_PID_MAX_OUT            10000.0f //最大输出值
#define YAW_SPEED_PID_MAX_IOUT           100.0f

/* --------------------------------------舵轮1-------------------------------------------------*/
//驱动电机速度环
#define DRIVE_MOTOR1_SPEED_PID_KP                 20000.0f //30000.0f
#define DRIVE_MOTOR1_SPEED_PID_KI                 200.0f
#define DRIVE_MOTOR1_SPEED_PID_KD                 0.0f
#define DRIVE_MOTOR1_SPEED_PID_MAX_OUT            16384.0f //最大输出值
#define DRIVE_MOTOR1_SPEED_PID_MAX_IOUT           0.0f //2000.0f //最大输出电流


//航向电机角度环
#define COURSE_MOTOR1_ANGLE_PID_KP                 	7.0f//9.0f
#define COURSE_MOTOR1_ANGLE_PID_KI                	0.07f
#define COURSE_MOTOR1_ANGLE_PID_KD                 	3.5f
#define COURSE_MOTOR1_ANGLE_PID_MAX_OUT							358.0f //最大输出角度
#define COURSE_MOTOR1_ANGLE_PID_MAX_IOUT						2.0f			



//航向电机速度环
#define COURSE_MOTOR1_SPEED_PID_KP                 	100.0f
#define COURSE_MOTOR1_SPEED_PID_KI                	1.0f
#define COURSE_MOTOR1_SPEED_PID_KD                 	0.0f
#define COURSE_MOTOR1_SPEED_PID_MAX_OUT							15000.0f//最大输出速度   -30000  -   30000
#define COURSE_MOTOR1_SPEED_PID_MAX_IOUT						1000.0f			

/* --------------------------------------舵轮2-------------------------------------------------*/
//驱动电机速度环
#define DRIVE_MOTOR2_SPEED_PID_KP                 20000.0f //30000.0f
#define DRIVE_MOTOR2_SPEED_PID_KI                 200.0f
#define DRIVE_MOTOR2_SPEED_PID_KD                 0.0f
#define DRIVE_MOTOR2_SPEED_PID_MAX_OUT            16384.0f //最大输出值
#define DRIVE_MOTOR2_SPEED_PID_MAX_IOUT           0.0f //3000.0f //最大输出电流


//航向电机角度环
#define COURSE_MOTOR2_ANGLE_PID_KP                 	7.0f//8.0f//20
#define COURSE_MOTOR2_ANGLE_PID_KI                	0.07f
#define COURSE_MOTOR2_ANGLE_PID_KD                 	3.5f
#define COURSE_MOTOR2_ANGLE_PID_MAX_OUT							358.0f //最大输出角度
#define COURSE_MOTOR2_ANGLE_PID_MAX_IOUT						2.0f			



//航向电机速度环
#define COURSE_MOTOR2_SPEED_PID_KP                 	100.0f
#define COURSE_MOTOR2_SPEED_PID_KI                	1.0f
#define COURSE_MOTOR2_SPEED_PID_KD                 	0.0f
#define COURSE_MOTOR2_SPEED_PID_MAX_OUT							15000.0f//最大输出速度   -30000  -   30000
#define COURSE_MOTOR2_SPEED_PID_MAX_IOUT						1000.0f		
/* --------------------------------------舵轮3-------------------------------------------------*/
//驱动电机速度环
#define DRIVE_MOTOR3_SPEED_PID_KP                 20000.0f //30000.0f
#define DRIVE_MOTOR3_SPEED_PID_KI                 200.0f
#define DRIVE_MOTOR3_SPEED_PID_KD                 0.0f
#define DRIVE_MOTOR3_SPEED_PID_MAX_OUT            16384.0f //最大输出值
#define DRIVE_MOTOR3_SPEED_PID_MAX_IOUT           0.0f //3000.0f //最大输出电流


//航向电机角度环
#define COURSE_MOTOR3_ANGLE_PID_KP                 	7.0f//6.50f//35
#define COURSE_MOTOR3_ANGLE_PID_KI                	0.07f
#define COURSE_MOTOR3_ANGLE_PID_KD                 	3.5f
#define COURSE_MOTOR3_ANGLE_PID_MAX_OUT							358.0f //最大输出角度
#define COURSE_MOTOR3_ANGLE_PID_MAX_IOUT						2.0f			



//航向电机速度环
#define COURSE_MOTOR3_SPEED_PID_KP                 	100.0f
#define COURSE_MOTOR3_SPEED_PID_KI                	1.0f
#define COURSE_MOTOR3_SPEED_PID_KD                 	0.0f
#define COURSE_MOTOR3_SPEED_PID_MAX_OUT							15000.0f//最大输出速度   -30000  -   30000
#define COURSE_MOTOR3_SPEED_PID_MAX_IOUT						1000.0f		
/* --------------------------------------舵轮4-------------------------------------------------*/
//驱动电机速度环
#define DRIVE_MOTOR4_SPEED_PID_KP                 20000.0f //30000.0f
#define DRIVE_MOTOR4_SPEED_PID_KI                 300.0f
#define DRIVE_MOTOR4_SPEED_PID_KD                 0.0f
#define DRIVE_MOTOR4_SPEED_PID_MAX_OUT            16384.0f //最大输出值
#define DRIVE_MOTOR4_SPEED_PID_MAX_IOUT           0.0f //500.0f //最大输出电流


//航向电机角度环
#define COURSE_MOTOR4_ANGLE_PID_KP                 	7.0f
#define COURSE_MOTOR4_ANGLE_PID_KI                	0.07f
#define COURSE_MOTOR4_ANGLE_PID_KD                 	3.5f
#define COURSE_MOTOR4_ANGLE_PID_MAX_OUT							358.0f //最大输出角度
#define COURSE_MOTOR4_ANGLE_PID_MAX_IOUT						2.0f			



//航向电机速度环
#define COURSE_MOTOR4_SPEED_PID_KP                 	100.0f
#define COURSE_MOTOR4_SPEED_PID_KI                	1.0f
#define COURSE_MOTOR4_SPEED_PID_KD                 	0.0f
#define COURSE_MOTOR4_SPEED_PID_MAX_OUT							15000.0f//最大输出速度   -30000  -   30000
#define COURSE_MOTOR4_SPEED_PID_MAX_IOUT						1000.0f
//时间常数，与滤波器的截止频率相关，越大，滤波效果越好
#define CHASSIS_ACCEL_X_NUM 0.01666667//0.1666666667f
#define CHASSIS_ACCEL_Y_NUM 0.01666667//0.1666666667f
#define CHASSIS_ACCEL_W_NUM 0.01666667//0.1666666667f
//采样时间，与任务控制时间一致1ms
#define CHASSIS_CONTROL_TIME 0.001f   
#define CHASSIS_CONTROL_TIME_W 0.001f 

#define NORMAL_MAX_CHASSIS_SPEED_X 3.597498f
#define NORMAL_MAX_CHASSIS_SPEED_Y 3.597498f
#define NORMAL_MAX_CHASSIS_SPEED_W 3.597498f

/* --------------------------------------S型加减速--------------------------------------*/
//控制周期：chassis_task主循环含2次osDelay(1)，实际约2ms（若修改任务时序请同步修改）
#define CHASSIS_S_CURVE_DT          0.002f
//速度限幅 m/s（与现有目标速度限幅一致，仅作安全兜底）
#define CHASSIS_S_CURVE_V_MAX       NORMAL_MAX_CHASSIS_SPEED_X
//最大加速度 m/s^2：决定加减速快慢，主要手感参数
#define CHASSIS_S_CURVE_A_MAX       2.0f
//最大加加速度 m/s^3：决定加速度变化的平顺程度（0到a_max所需时间约 a_max/j_max）
#define CHASSIS_S_CURVE_J_MAX       5.0f
//电机码盘值最大以及中值
#define HALF_ECD_RANGE  4096
#define ECD_RANGE       8191
#define MOTOR_ECD_TO_RAD 0.0439453125f
//1:14减速比
#define M3508_MOTOR_RPM_TO_VECTOR 	WHEEL_CIRCUMFERENCE/60.0f/14	
#define CHASSIS_MOTOR_RPM_TO_VECTOR_SEN M3508_MOTOR_RPM_TO_VECTOR

//轮子半径  m 
#define WHEEL_HALF_SIZE 	0.054f

//轮子周长	m
#define WHEEL_CIRCUMFERENCE				WHEEL_HALF_SIZE*2*3.1415926f  
//轮距300mm 0.3m
#define TRACK_WIDTH							0.3f
//轴距300mm 0.3m
#define WHEEL_BASE							0.3f

//小陀螺半径 m 车体是正方形则直接×1.414
#define MOTOR_DISTANCE_TO_CENTER 	WHEEL_BASE/2.0f*1.414f

//小陀螺周长
#define SMALL_TOP_CIRCUMFERENCE	 	MOTOR_DISTANCE_TO_CENTER*2*3.1415926f		

#define CHASSIS_X_CHANNEL 3
#define CHASSIS_Y_CHANNEL 2
#define CHASSIS_W_CHANNEL 0

//摇杆死区
#define CHASSIS_RC_DEADLINE 50

//减速比14，rpm: 圈/min
//遥控器前进摇杆（max 660）转化成车体前进速度（m/s）的比例	
#define CHASSIS_VX_RC_SEN            0.0054507f

//遥控器左右摇杆（max 660）转化成车体左右速度（m/s）的比例
#define CHASSIS_VY_RC_SEN 					 0.0054507f

//不跟随云台的时候 遥控器的yaw遥杆（max 660）转化成车体旋转速度的比例
#define CHASSIS_WZ_RC_SEN 					 0.0054507f
	
typedef struct
{
	float data1;
	float data2;
	float data3;
	float data4;
	float data5;
	float data6;
}DebugData;

typedef enum
{
  CHASSIS_VECTOR_DIRECTION_FOLLOW_GIMBAL_YAW,   //chassis will follow yaw gimbal motor relative angle.底盘会跟随云台相对角度
  CHASSIS_VECTOR_ZERO_FORCE,                 //control-current will be sent to CAN bus derectly.
} chassis_mode_e;

typedef struct
{
  const motor_measure_t *chassis_motor_measure;//电机数据反馈值
  fp32 accel;
  fp32 speed;
  fp32 speed_set;
  int16_t give_current;
} chassis_motor_t;

typedef struct
{
	const Remote_Info_Typedef *chassis_RC;               					//底盘使用的遥控器指针, the point to remote control
  chassis_motor_t motor_chassis[8];          					//chassis motor data.底盘电机数据
	const bmi088_real_data_t *chassis_bmi088_data;     										//获取陀螺仪解算出的欧拉角指针
	const gimbal_data_t *get_gimbal_data;								//底盘获得云台数据
  pid_type_def chassis_drive_speed_pid[4];             //驱动电机速度pid
  pid_type_def chassis_course_angle_pid[4];            //航向电机角度pid
  pid_type_def chassis_course_speed_pid[4];						 //航向电机速度pid	
  pid_type_def yaw_pid;
  pid_type_def J8009P_pid;
	
  s_curve_filter_type_t chassis_cmd_slow_set_vx;  //S型加减速滤波减缓设定值
  s_curve_filter_type_t chassis_cmd_slow_set_vy;  //S型加减速滤波减缓设定值
  s_curve_filter_type_t chassis_cmd_slow_set_wz;  //S型加减速滤波减缓设定值
	
	fp32 course_angle[4];																//6020角度 
  fp32 course_set_angle[4];       										//6020最终设定角度
	fp32 course_set_last_angle[4];       								//6020上次设定角度
  fp32 drive_set_speed[4]; 														//3508最终计算出的速度	

	
  chassis_mode_e chassis_mode;               					//底盘控制状态机
  chassis_mode_e last_chassis_mode;          					//底盘上次控制状态机
	fp32 vx_set;																				// m/s
	fp32 vy_set;																				// m/s
	fp32 wz_set;																				// m/s
	fp32 wz_rad;																				// rad/s
	
	
	fp32 vx_max_speed;  //前进方向最大速度 单位m/s
  fp32 vx_min_speed;  //后退方向最大速度 单位m/s
  fp32 vy_max_speed;  //左方向最大速度 单位m/s
  fp32 vy_min_speed;  //右方向最大速度 单位m/s
  fp32 wz_max_speed;  //左方向最大速度 单位m/s
  fp32 wz_min_speed;  //右方向最大速度 单位m/s
	
	fp32 chassis_yaw;   //陀螺仪和云台电机叠加的yaw角度
  fp32 chassis_pitch; //陀螺仪和云台电机叠加的pitch角度
  fp32 chassis_roll;  //陀螺仪和云台电机叠加的roll角度

	DebugData chassis_debug_data;

	
} chassis_move_t;

void SearchMax(float *Max,float *Data);//找Data数组中的最大值
static float Find_min_Angle(int16_t angle1,float angle2);
static void chassis_init(chassis_move_t *init);
static void chassis_set_mode(chassis_move_t *chassis_move_mode);
static void chassis_set_contorl(chassis_move_t *chassis_move_control);
static void chassis_feedback_update(chassis_move_t *feedback_update);
static void chassis_control_loop(chassis_move_t *chassis_move_control_loop);
static float motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd);
static void chassis_vector_to_agv_calculate(float wheel_angle[2],float wheel_speed[4],float vx_set,float vy_set,float wz_set);
#endif
