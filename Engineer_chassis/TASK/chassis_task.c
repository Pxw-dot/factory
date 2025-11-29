#include "FDCAN_user.h"
#include "cmsis_os.h"
#include "chassis_task.h"
#include "dma.h"
#include "fdcan.h"
#include "usart.h"
#include "bsp_fdcan.h"
#include "pid.h"
#include "task.h"
#include "FreeRTOS.h"
#include "main.h"
#include "bsp_uart.h"
#include "usart.h"
#include "remote_control.h"
#include "arm_math.h"
#include "pid.h"
#include "ins_task.h"
#include "chassis_behaviour.h"
#include "chassis_power_contrl.h"
#include "detect_task.h"

extern motor_measure_t motor_drive[4],motor_course[4];//4个驱动电机，4个航向电机

extern FDCAN_TxFrame_TypeDef WheelTxFrame;
extern FDCAN_TxFrame_TypeDef DirectionTxFrame;
extern motor_t motor[num];//达妙电机
extern Remote_Info_Typedef remote_ctrl_t;

float INIT_ECD[5] = {395.0f,1814.0f,5026.0f,3597.0f,0.0f};
float yaw_diff=0;
uint8_t Dir = 0;

void SearchMax(float *Max,float *Data);//找Data数组中的最大值
static uint8_t chassis_motor_detect(void);
static float Find_min_Angle(int16_t angle1,float angle2);
static void chassis_init(chassis_move_t *init);
static void chassis_set_mode(chassis_move_t *chassis_move_mode);
static void chassis_set_contorl(chassis_move_t *chassis_move_control);
static void chassis_feedback_update(chassis_move_t *feedback_update);
static void chassis_control_loop(chassis_move_t *chassis_move_control_loop);
static float motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd);
static void chassis_vector_to_agv_calculate(float wheel_angle[2],float wheel_speed[4],float vx_set,float vy_set,float wz_set);
static float dm_motor_angle_change(float init_theta,float theta);
chassis_move_t chassis_move;

void chassis_task(void const * argument)//烧录代码前要把轮子摆正，为了初始化航向电机中值
{
    osDelay(100);
    fdcan1_filter_init();//fdcan1初始化
    fdcan2_filter_init();//fdcan2初始化
    fdcan3_filter_init();
    
    DJ_Motor_Enable(&DirectionTxFrame,CAN_GIMBAL_ALL_ID,0,0,0,0);
    osDelay(1);

//   while(motor_yaw.ecd == 0)
//	{
//		osDelay(1);
//	}
    INIT_ECD[0] = motor_course[0].ecd;
    INIT_ECD[1] = motor_course[1].ecd;
    INIT_ECD[2] = motor_course[2].ecd;
    INIT_ECD[3] = motor_course[3].ecd;
//	while(gimbal_data.GimbalInit == 0)
//	{
//    //等待云台初始化完成
//		vTaskDelay(CHASSIS_TASK_INIT_TIME);
//	}
/*......................................................................................................*/
//    can2_filter_init();
    dm_motor_init();//电机结构体初始化
//    osDelay(10);
//    write_motor_data(motor[MotorYaw].id, 10, mit_mode, 0, 0, 0);    // 修改电机为MIT模式
//    osDelay(100);
//    save_motor_data(motor[MotorYaw].id, 10);        // 保存电机参数
//    osDelay(100);
    MotorEnableSend();//发送使能DAMIAO
    osDelay(500);
    dm_motor_ctrl_send(&hfdcan2, &motor[MotorYaw]);
    osDelay(500);
    INIT_ECD[4] = motor[MotorYaw].para.pos;//init_theta
    chassis_init(&chassis_move);//底盘初始化
/*......................................................................................................*/
    //判断底盘电机是否都在线
    DJ_Motor_Enable(&DirectionTxFrame,CAN_GIMBAL_ALL_ID,0,0,0,0);
    DJ_Motor_Enable(&WheelTxFrame,CAN_GIMBAL_ALL_ID,0,0,0,0);
    while(chassis_motor_detect())
    {
        vTaskDelay(1000);//保证全部初始化完毕
    }
    //试试把CAN2改成fifo1
    while(1)
    {
        //底盘控制模式选择
			chassis_set_mode(&chassis_move);
		//底盘数据更新
			chassis_feedback_update(&chassis_move);
        //底盘控制量设置（设置遥控器输入控制量）
            chassis_set_contorl(&chassis_move);
		//底盘控制
			chassis_control_loop(&chassis_move);	
               
         if(toe_is_error(DBUS_TOE))
         {
             DJ_Motor_Enable(&DirectionTxFrame,CAN_GIMBAL_ALL_ID,0,0,0,0);
             osDelay(1);
             DJ_Motor_Enable(&WheelTxFrame,CAN_GIMBAL_ALL_ID,0,0,0,0);
         }
         
       else
        {
            dm_motor_ctrl_send(&hfdcan2, &motor[MotorYaw]);
            osDelay(1);
         DJ_Motor_Enable(&WheelTxFrame,CAN_CHASSIS_ALL_ID,
         chassis_move.chassis_drive_speed_pid[0].out,
         chassis_move.chassis_drive_speed_pid[1].out,
         chassis_move.chassis_drive_speed_pid[2].out,
         chassis_move.chassis_drive_speed_pid[3].out);
        
        osDelay(1);
        
         DJ_Motor_Enable(&DirectionTxFrame,CAN_GIMBAL_ALL_ID,
         chassis_move.chassis_course_speed_pid[0].out,
         chassis_move.chassis_course_speed_pid[1].out,
         chassis_move.chassis_course_speed_pid[2].out,
         chassis_move.chassis_course_speed_pid[3].out);
       }
	    osDelay(1);
    }
}

static void chassis_init(chassis_move_t *init)
{
	uint8_t i=0;
	
	static float PID_SPEED_DRIVE[4][3]={DRIVE_MOTOR1_SPEED_PID_KP,DRIVE_MOTOR1_SPEED_PID_KI,DRIVE_MOTOR1_SPEED_PID_KD,
										DRIVE_MOTOR2_SPEED_PID_KP,DRIVE_MOTOR2_SPEED_PID_KI,DRIVE_MOTOR2_SPEED_PID_KD,
										DRIVE_MOTOR3_SPEED_PID_KP,DRIVE_MOTOR3_SPEED_PID_KI,DRIVE_MOTOR3_SPEED_PID_KD,
										DRIVE_MOTOR4_SPEED_PID_KP,DRIVE_MOTOR4_SPEED_PID_KI,DRIVE_MOTOR4_SPEED_PID_KD};
	
	static float PID_ANGLE_COURSE[4][3]={COURSE_MOTOR1_ANGLE_PID_KP,COURSE_MOTOR1_ANGLE_PID_KI,COURSE_MOTOR1_ANGLE_PID_KD,
										 COURSE_MOTOR2_ANGLE_PID_KP,COURSE_MOTOR2_ANGLE_PID_KI,COURSE_MOTOR2_ANGLE_PID_KD,
										 COURSE_MOTOR3_ANGLE_PID_KP,COURSE_MOTOR3_ANGLE_PID_KI,COURSE_MOTOR3_ANGLE_PID_KD,
										 COURSE_MOTOR4_ANGLE_PID_KP,COURSE_MOTOR4_ANGLE_PID_KI,COURSE_MOTOR4_ANGLE_PID_KD};
	
	static float PID_SPEED_COURSE[4][3]={COURSE_MOTOR1_SPEED_PID_KP,COURSE_MOTOR1_SPEED_PID_KI,COURSE_MOTOR1_SPEED_PID_KD,
										 COURSE_MOTOR2_SPEED_PID_KP,COURSE_MOTOR2_SPEED_PID_KI,COURSE_MOTOR2_SPEED_PID_KD,
									     COURSE_MOTOR3_SPEED_PID_KP,COURSE_MOTOR3_SPEED_PID_KI,COURSE_MOTOR3_SPEED_PID_KD,
										 COURSE_MOTOR4_SPEED_PID_KP,COURSE_MOTOR4_SPEED_PID_KI,COURSE_MOTOR4_SPEED_PID_KD};
	
	static float YAW_ANGLE_PID[3] = {YAW_ANGLE_PID_KP,YAW_ANGLE_PID_KI,YAW_ANGLE_PID_KD};
	
	static float SPEED_PID_MAX_OUT_DRIVE[4]={DRIVE_MOTOR1_SPEED_PID_MAX_OUT,DRIVE_MOTOR2_SPEED_PID_MAX_OUT,DRIVE_MOTOR3_SPEED_PID_MAX_OUT,DRIVE_MOTOR4_SPEED_PID_MAX_OUT}; 
	static float SPEED_PID_MAX_IOUT_DRIVE[4]={DRIVE_MOTOR1_SPEED_PID_MAX_IOUT,DRIVE_MOTOR2_SPEED_PID_MAX_IOUT,DRIVE_MOTOR3_SPEED_PID_MAX_IOUT,DRIVE_MOTOR4_SPEED_PID_MAX_IOUT}; 
	
	static float SPEED_PID_MAX_OUT_COURSE[4] = {COURSE_MOTOR1_SPEED_PID_MAX_OUT,COURSE_MOTOR2_SPEED_PID_MAX_OUT,COURSE_MOTOR3_SPEED_PID_MAX_OUT,COURSE_MOTOR4_SPEED_PID_MAX_OUT};
	static float SPEED_PID_MAX_IOUT_COURSE[4] = {COURSE_MOTOR1_SPEED_PID_MAX_IOUT,COURSE_MOTOR2_SPEED_PID_MAX_IOUT,COURSE_MOTOR3_SPEED_PID_MAX_IOUT,COURSE_MOTOR4_SPEED_PID_MAX_IOUT};

	static float ANGLE_PID_MAX_OUT_COURSE[4] = {COURSE_MOTOR1_ANGLE_PID_MAX_OUT,COURSE_MOTOR2_ANGLE_PID_MAX_OUT,COURSE_MOTOR3_ANGLE_PID_MAX_OUT,COURSE_MOTOR4_ANGLE_PID_MAX_OUT};
	static float ANGLE_PID_MAX_IOUT_COURSE[4] = {COURSE_MOTOR1_ANGLE_PID_MAX_IOUT,COURSE_MOTOR2_ANGLE_PID_MAX_IOUT,COURSE_MOTOR3_ANGLE_PID_MAX_IOUT,COURSE_MOTOR4_ANGLE_PID_MAX_IOUT};
	
	static float YAW_PID_MAX[2] = {YAW_PID_MAX_OUT,YAW_PID_MAX_IOUT};
	const static float chassis_x_order_filter[1] = {CHASSIS_ACCEL_X_NUM};
    const static float chassis_y_order_filter[1] = {CHASSIS_ACCEL_Y_NUM};
    const static float chassis_w_order_filter[1] = {CHASSIS_ACCEL_W_NUM};
	
	
	init->chassis_RC=get_remote_control_point();
	init->chassis_bmi088_data = get_INS_data_point();
	init->get_gimbal_data = get_gimbal_data_point();
	PID_init(&init->yaw_pid,DATA_NORMAL,YAW_ANGLE_PID,YAW_PID_MAX[0],YAW_PID_MAX[1],NONE);//初始化底盘PID
	//PID_init(&init->GM6020_pid,PID_POSITION,DATA_NORMAL,GM6020_SPEED_PID,GM6020_PID_MAX_OUT[0],GM6020_PID_MAX_OUT[1]);
	//初始化驱动速度PID 并获取电机数据
	for(i=0;i<4;i++)
	{
		init->motor_chassis[i].chassis_motor_measure = get_chassis_drive_motor_measure_point(i);//获取底盘3508的数据，接收电机的反馈结构体		
		PID_init(&init->chassis_drive_speed_pid[i],DATA_NORMAL,PID_SPEED_DRIVE[i],SPEED_PID_MAX_OUT_DRIVE[i],SPEED_PID_MAX_IOUT_DRIVE[i],NONE);//初始化底盘PID
		init->drive_set_speed[i]=0.0f;
	}
	
	//初始化航向电机速度和角度PID并获取电机数据
	for(i=0;i<4;i++)
	{
		init->motor_chassis[i+4].chassis_motor_measure = get_chassis_course_motor_measure_point(i);//获取航向电机的数据，接收电机的反馈结构体
		PID_init(&init->chassis_course_speed_pid[i],DATA_NORMAL,PID_SPEED_COURSE[i],SPEED_PID_MAX_OUT_COURSE[i],SPEED_PID_MAX_IOUT_COURSE[i],NONE);//初始化速度PID
		PID_init(&init->chassis_course_angle_pid[i],DATA_NORMAL,PID_ANGLE_COURSE[i],ANGLE_PID_MAX_OUT_COURSE[i],ANGLE_PID_MAX_IOUT_COURSE[i],NONE);//初始化角度PID
		init->course_set_angle[i]=0.0f;
	}
	//用一阶滤波
  first_order_filter_init(&init->chassis_cmd_slow_set_vx, CHASSIS_CONTROL_TIME, chassis_x_order_filter);
  first_order_filter_init(&init->chassis_cmd_slow_set_vy, CHASSIS_CONTROL_TIME, chassis_y_order_filter);
  first_order_filter_init(&init->chassis_cmd_slow_set_wz, CHASSIS_CONTROL_TIME_W, chassis_w_order_filter);
	
	//最大 最小速度
  init->vx_max_speed = NORMAL_MAX_CHASSIS_SPEED_X;
  init->vx_min_speed = -NORMAL_MAX_CHASSIS_SPEED_X;

  init->vy_max_speed = NORMAL_MAX_CHASSIS_SPEED_Y;
  init->vy_min_speed = -NORMAL_MAX_CHASSIS_SPEED_Y;

  init->wz_max_speed = NORMAL_MAX_CHASSIS_SPEED_W;
  init->wz_min_speed = -NORMAL_MAX_CHASSIS_SPEED_W;

	
	//更新底盘数据
	chassis_feedback_update(init);
}
/**
  * @brief          计算ecd与offset_ecd之间的相对角度
  * @param[in]      ecd: 电机当前编码
  * @param[in]      offset_ecd: 电机中值编码
  * @retval         相对角度，单位rad
  */
static float motor_ecd_to_angle_change(uint16_t ecd, uint16_t offset_ecd)
{
    int32_t relative_ecd = ecd - offset_ecd;
    if (relative_ecd > HALF_ECD_RANGE)
    {
        relative_ecd -= ECD_RANGE;
    }
    else if (relative_ecd < -HALF_ECD_RANGE)
    {
        relative_ecd += ECD_RANGE;
    }

    return relative_ecd * MOTOR_ECD_TO_RAD;//正负4096对应正负180度
}
static float dm_motor_angle_change(float init_theta,float theta)//计算达妙yaw_diff
{
    float diff;
    if(init_theta<0)
    {
        init_theta+=2*PI;
        if(init_theta<0)
        {init_theta+=2*PI;}
    }
    else if(init_theta>=2*PI)
    {
        init_theta-=2*PI;
        if(init_theta<=2*PI)
        {init_theta-=2*PI;}
    }
    if(theta<0)
    {
        theta+=2*PI;
        if(theta<0)
        {theta+=2*PI;}
    }
    else if(theta>=2*PI)
    {
        theta-=2*PI;
        if(theta<=2*PI)
        {theta-=2*PI;}
    }
   diff=theta-init_theta;
    if (diff > PI)
    {
        diff -= 2*PI;
    }
    else if (diff < -PI)
    {
        diff += 2*PI;
    }
    return diff;
}
/**
  * @brief          底盘测量数据更新，包括电机速度，欧拉角度，机器人速度
  * @param[out]     gimbal_feedback_update:"gimbal_control"变量指针.
  * @retval         none
  */
static void chassis_feedback_update(chassis_move_t *feedback_update)
{
	uint8_t i = 0;
	
	//更新驱动电机实际速度-->额定3.15m/s  (3.54m/s,电机转不到)
	for (i = 0; i < 4; i++)
	{
		feedback_update->motor_chassis[i].speed = feedback_update->motor_chassis[i].chassis_motor_measure->speed_rpm * (CHASSIS_MOTOR_RPM_TO_VECTOR_SEN);
	}

	feedback_update->wz_rad = feedback_update->chassis_bmi088_data->gyro[INS_GYRO_X_ADDRESS_OFFSET];

	feedback_update->chassis_yaw = feedback_update->chassis_bmi088_data->INS_angle[INS_YAW_ADDRESS_OFFSET];

	yaw_diff = dm_motor_angle_change(INIT_ECD[4],motor[MotorYaw].para.pos);
   
	for(i=0;i<4;i++)
	feedback_update->course_angle[i] = Angle_Limit((feedback_update->motor_chassis[4+i].chassis_motor_measure->ecd - INIT_ECD[i])*360/8192,360);

//	chassis_power_feedback(&PowerLimit);
//	#ifdef CHASSIS_DEBUG
//	Chassis_Debug_get_data();
//	#endif
}
extern uint8_t RotateGrade;
/**
  * @brief          设置底盘控制设置值, 三运动控制值是通过chassis_behaviour_control_set函数设置的
  * @param[out]     chassis_move_update:"chassis_move"变量指针.
  * @retval         none
  */
static void chassis_set_contorl(chassis_move_t *chassis_move_control)
{
		//检查是否为空指针
    if (chassis_move_control == NULL)
    {
        return;
    }
			//设置速度
		
    float vx_set = 0.0f, vy_set = 0.0f, wz_set = 0.0f;

			//根据底盘状态设置来计算vx_set，vy_set，wz_set
    chassis_behaviour_control_set(&vx_set,&vy_set,&wz_set,chassis_move_control);
    
		//跟随云台yaw
		if (chassis_move_control->chassis_mode == CHASSIS_VECTOR_DIRECTION_FOLLOW_GIMBAL_YAW)
    {
			static float angle_diff;
			angle_diff=yaw_diff;
			chassis_move_control->vx_set = vy_set * sin(angle_diff) + vx_set * cos(angle_diff);
			chassis_move_control->vy_set = vy_set * cos(angle_diff) - vx_set * sin(angle_diff);

			PID_calc(&chassis_move_control->yaw_pid,angle_diff,0);
			chassis_move_control->wz_set = chassis_move_control->yaw_pid.out;
        
            motor[MotorYaw].ctrl.vel_set=chassis_move_control->wz_set/0.45f;
            motor[MotorYaw].ctrl.kp_set=0;
            motor[MotorYaw].ctrl.kd_set=5;
        
			chassis_move_control->wz_set = fp32_constrain(chassis_move_control->wz_set, chassis_move_control->wz_min_speed, chassis_move_control->wz_max_speed);
			chassis_move_control->vy_set = fp32_constrain(vx_set, chassis_move_control->vx_min_speed, chassis_move_control->vx_max_speed);
			chassis_move_control->vx_set = fp32_constrain(vy_set, chassis_move_control->vy_min_speed, chassis_move_control->vy_max_speed);
	}


		//小陀螺模式
    else if (chassis_move_control->chassis_mode == CHASSIS_VECTOR_TOP_FOLLOW_GIMBAL_YAW)
		{
//			if(chassis_move_control->last_chassis_mode != CHASSIS_VECTOR_TOP_FOLLOW_GIMBAL_YAW)
//			{
//				Dir++;
//				Dir%=2;4
			Dir = 0;
//			}
			float angle_diff=yaw_diff;
			 chassis_move_control->vx_set = vy_set * sin(angle_diff) +vx_set * cos(angle_diff);
			 chassis_move_control->vy_set = vy_set * cos(angle_diff) -vx_set * sin(angle_diff);
			
			if(Dir)
			{	
				if(OPEN_SUPERPOWER)
				{
					RotateGrade = 1;
//					if(Key_ScanValue.Key_Value.W || Key_ScanValue.Key_Value.A || Key_ScanValue.Key_Value.S || Key_ScanValue.Key_Value.D)
//						chassis_move_control->wz_set = 1.0f;	
//					else
//						chassis_move_control->wz_set = 2.5f;	
				}
				else
				{
					RotateGrade = 0;
					chassis_move_control->wz_set = 1.8f;
				}
			}
			else
			{
				if(OPEN_SUPERPOWER  )
				{
					RotateGrade = 1;
//					if(Key_ScanValue.Key_Value.W || Key_ScanValue.Key_Value.A || Key_ScanValue.Key_Value.S || Key_ScanValue.Key_Value.D)
//						chassis_move_control->wz_set = -1.0f;	
//					else
//						chassis_move_control->wz_set = -2.5f;	
				}
				else
				{
					RotateGrade = 0;
					chassis_move_control->wz_set = -1.8;
				}
			}
            motor[MotorYaw].ctrl.vel_set=chassis_move_control->wz_set/0.45f;
            motor[MotorYaw].ctrl.kp_set=0;
            motor[MotorYaw].ctrl.kd_set=5;
			 chassis_move_control->wz_set = fp32_constrain(chassis_move_control->wz_set, chassis_move_control->wz_min_speed, chassis_move_control->wz_max_speed);
			 chassis_move_control->vx_set = fp32_constrain(chassis_move_control->vx_set, chassis_move_control->vx_min_speed, chassis_move_control->vx_max_speed);
			 chassis_move_control->vy_set = fp32_constrain(chassis_move_control->vy_set, chassis_move_control->vy_min_speed, chassis_move_control->vy_max_speed);
			
		}
		
		//底盘无力，现在改成了平移，旋转
    else if (chassis_move_control->chassis_mode == CHASSIS_VECTOR_ZERO_FORCE)
    {
//				 chassis_move_control->vx_set = 0;
//				 chassis_move_control->vy_set = 0;
//				 chassis_move_control->wz_set = 0;
             chassis_move_control->wz_set = wz_set;
			 chassis_move_control->vx_set = vx_set;
			 chassis_move_control->vy_set = vy_set;
             motor[MotorYaw].ctrl.vel_set=0;
             motor[MotorYaw].ctrl.pos_set=INIT_ECD[4];
             motor[MotorYaw].ctrl.kp_set=6;
             motor[MotorYaw].ctrl.kd_set=0.5;
             chassis_move_control->wz_set = fp32_constrain(chassis_move_control->wz_set, chassis_move_control->wz_min_speed, chassis_move_control->wz_max_speed);
			 chassis_move_control->vx_set = fp32_constrain(chassis_move_control->vx_set, chassis_move_control->vx_min_speed, chassis_move_control->vx_max_speed);
			 chassis_move_control->vy_set = fp32_constrain(chassis_move_control->vy_set, chassis_move_control->vy_min_speed, chassis_move_control->vy_max_speed);
    }
		//底盘不跟随
	else if(chassis_move_control->chassis_mode == CHASSIS_VECTOR_ALONE)
	{
             motor[MotorYaw].ctrl.vel_set=0;
             motor[MotorYaw].ctrl.pos_set=0;
             motor[MotorYaw].ctrl.kp_set=0;
             motor[MotorYaw].ctrl.kd_set=0;
			float angle_diff=yaw_diff;
			 
			chassis_move_control->vx_set = vy_set * sin(angle_diff) + vx_set * cos(angle_diff);
			chassis_move_control->vy_set = vy_set * cos(angle_diff) - vx_set * sin(angle_diff);

			chassis_move_control->wz_set = 0;
			chassis_move_control->vx_set = fp32_constrain(chassis_move_control->vx_set, chassis_move_control->vx_min_speed, chassis_move_control->vx_max_speed);
			chassis_move_control->vy_set = fp32_constrain(chassis_move_control->vy_set, chassis_move_control->vy_min_speed, chassis_move_control->vy_max_speed);
	}
}


/**
  * @brief          设置底盘控制模式，主要在'chassis_behaviour_mode_set'函数中改变
  * @param[out]     chassis_move_mode:"chassis_move"变量指针.
  * @retval         none
  */
static void chassis_set_mode(chassis_move_t *chassis_move_mode)
{
    if (chassis_move_mode == NULL)
    {
        return;
    }
    chassis_behaviour_mode_set(chassis_move_mode);
}
//6020
//3 2  0x208 0x207
//0 1  0x205 0x206
//角速度w要换算成线速度
//3508
//3 2    0x204 0x203
//0 1    0x201 0x202
float drct[4] = {1,1,1,1};
static void chassis_vector_to_agv_calculate(float wheel_angle[4],float wheel_speed[4],float vx_set,float vy_set,float wz_set)
{
	//上一次角度
    //前x,左y,上z
	static float last_wheel_angle[4];
//0左下
		wheel_angle[0]=Angle_Limit(atan2(vy_set + wz_set*0.707f,vx_set + wz_set*0.707f)/PI*180.0,360.0f); //225(-135)(0 -- 360)
        wheel_angle[0]=-wheel_angle[0];
        wheel_angle[0]=Angle_Limit(wheel_angle[0],360.f);
		//寻找最小转角然后驱动3508正反转，然后再由pid的过零处理算出来正确的err
		//比如：ref:30   set:130
		//经以下函数得wheel_angle[0] = 130+180 = 310;
		//pid计算ecd_zero(set, ref, ecd_range);算出来err=-80，
		//然后计算后得数据就是让6020反转80度到达-50度，与130度刚好构成180度，此时让drct取反了，所以优劣弧生效
		if(fabs(Find_min_Angle(chassis_move.course_angle[0],wheel_angle[0]))>90)
		{
				wheel_angle[0] += 180;
				wheel_angle[0]=Angle_Limit(wheel_angle[0],360);
				drct[0] = 1;
		}
		else
				drct[0] = -1;
		wheel_speed[0] = drct[0]*sqrt(pow((vy_set + wz_set*0.707f),2)+pow((vx_set + wz_set*0.707f),2));

//1右下
		wheel_angle[1]=Angle_Limit(atan2(vy_set + wz_set*0.707f,vx_set - wz_set*0.707f)/PI*180.0,360.0f);//315(-45)  (0 -- 360)
        wheel_angle[1]=-wheel_angle[1];
        wheel_angle[1]=Angle_Limit(wheel_angle[1],360.f);
		if(fabs(Find_min_Angle(chassis_move.course_angle[1],wheel_angle[1]))>90)
		{
				wheel_angle[1] += 180;		
				wheel_angle[1]=Angle_Limit(wheel_angle[1],360);
				drct[1] = -1;
		}
		else
				drct[1]= 1;
		wheel_speed[1] = drct[1]*sqrt(pow((vy_set + wz_set*0.707f),2)+pow((vx_set - wz_set*0.707f),2));

//2右上
        wheel_angle[2]=Angle_Limit(atan2(vy_set - wz_set*0.707f,vx_set - wz_set*0.707f)/PI*180.0,360.0f);//315(-45)  (0 -- 360)
        wheel_angle[2]=-wheel_angle[2];
        wheel_angle[2]=Angle_Limit(wheel_angle[2],360.f);
		if(fabs(Find_min_Angle(chassis_move.course_angle[2],wheel_angle[2]))>90)
		{
				wheel_angle[2] += 180;		
				wheel_angle[2]=Angle_Limit(wheel_angle[2],360);
				drct[2] = 1;
		}
		else
				drct[2]= -1;
		wheel_speed[2] = drct[2]*sqrt(pow((vy_set - wz_set*0.707f),2)+pow((vx_set - wz_set*0.707f),2));
//3左上
        wheel_angle[3]=Angle_Limit(atan2(vy_set - wz_set*0.707f,vx_set + wz_set*0.707f)/PI*180.0,360.0f);// (0 -- 360)
        wheel_angle[3]=-wheel_angle[3];
        wheel_angle[3]=Angle_Limit(wheel_angle[3],360.f);
		if(fabs(Find_min_Angle(chassis_move.course_angle[3],wheel_angle[3]))>90)
		{
				wheel_angle[3] += 180;		
				wheel_angle[3]=Angle_Limit(wheel_angle[3],360);
				drct[3] = -1;
		}
		else
				drct[3]= 1;
		wheel_speed[3] = drct[3]*sqrt(pow((vy_set - wz_set*0.707f),2)+pow((vx_set + wz_set*0.707f),2));
		
		if(vx_set == 0 && vy_set == 0 && wz_set == 0)//摇杆回中时，保持6020角度
		{
			for(int i=0;i<4;i++)
			wheel_angle[i] = last_wheel_angle[i];
		}
		else
		{
			for(int i=0;i<4;i++)
			{
				last_wheel_angle[i]=wheel_angle[i];
			}
		}
		for(int i=0;i<4;i++)//减少手抖误差 和回中误差
		{
			if(fabs(wheel_angle[i]-last_wheel_angle[i])<10)//小于10度维持原值
			{
				wheel_angle[i]=last_wheel_angle[i];
			}
		}	


	for(uint8_t i=0;i<4;i++)
	{
		wheel_speed[i] = fp32_constrain(wheel_speed[i], chassis_move.vy_min_speed, chassis_move.vy_max_speed);
//		PowerLimit.RadioDriveArray[i] = arm_cos_f32(Find_min_Angle(chassis_move.course_angle[i],wheel_angle[i])*PI/180.0f);
//		PowerLimit.RadioCourseArray[i] = arm_sin_f32(Find_min_Angle(chassis_move.course_angle[i],wheel_angle[i])*PI/180.0f);
	}
//	SearchMax(&PowerLimit.RadioDrive,PowerLimit.RadioDriveArray);
//	SearchMax(&PowerLimit.RadioCourse,PowerLimit.RadioCourseArray);
}
/**
  * @brief          控制循环，根据控制设定值，计算电机电流值，进行控制
  * @param[out]     chassis_move_control_loop:"chassis_move"变量指针.
  * @retval         none
*/
static void chassis_control_loop(chassis_move_t *chassis_move_control_loop)
{
	//求航向电机的角度
	chassis_vector_to_agv_calculate(chassis_move_control_loop->course_set_angle,chassis_move_control_loop->drive_set_speed,
									chassis_move_control_loop->vx_set,chassis_move_control_loop->vy_set,chassis_move_control_loop->wz_set);


	//计算pid
	for (int i = 0; i < 4; i++)
		{
        PID_calc(&chassis_move_control_loop->chassis_drive_speed_pid[i], 
				  chassis_move_control_loop->motor_chassis[i].speed,chassis_move_control_loop->drive_set_speed[i]);
		}
					//计算6020角度串速度环，速度环做内环，角度环做外环
		for(int i=0;i<4;i++)
		{
				//角度环
				PID_Calc_Ecd(&chassis_move_control_loop->chassis_course_angle_pid[i],
					chassis_move_control_loop->course_angle[i],chassis_move_control_loop->course_set_angle[i],360.0f);//这里不用PID_calc是因为里面加了低通滤波，对6020角度环不好
				//速度环
				PID_calc(&chassis_move_control_loop->chassis_course_speed_pid[i],
					      chassis_move_control_loop->motor_chassis[i+4].chassis_motor_measure->speed_rpm,
					      chassis_move_control_loop->chassis_course_angle_pid[i].out);
		}
//		#ifdef CHASSIS_POWER_CONTROL
//		chassis_power_control();
//		#endif
}

void SearchMax(float *Max,float *Data)
{
	*Max = Data[0];
	for(uint8_t i=1;Data[i] != '\0';i++)
	{
		*Max = *Max > Data[i] ? *Max:Data[i];
	}
}
/**
	* @brief 寻找最小转动角度
	* @param  angle1,angle2 一个为目标角度，一个为当前角度
  * @retval 角度差值
  * @attention	返回的差值是经过计算后限制在0-360之间的
  */
static float Find_min_Angle(int16_t angle1,float angle2)
{
	float err;
    err = (float)angle1 - angle2;
    if(fabs(err) > 180)
    {
        err = 360 - fabs(err);
    }
    return err;
}
static uint8_t chassis_motor_detect(void)
{
	return 	toe_is_error(DRIVE_MOTOR1_TOE)  || toe_is_error(DRIVE_MOTOR2_TOE)  || toe_is_error(DRIVE_MOTOR3_TOE)  || toe_is_error(DRIVE_MOTOR4_TOE)
		|| toe_is_error(COURSE_MOTOR1_TOE)  ||toe_is_error(COURSE_MOTOR2_TOE)  ||toe_is_error(COURSE_MOTOR3_TOE)  ||toe_is_error(COURSE_MOTOR4_TOE);
}
