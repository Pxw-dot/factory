#include "MotorTask.h"
#include "math.h"
#include "usart.h"
#include "user_lib.h"
#include "string.h"
#include "DataChange.h"

const RC_ctrl_t *local_rc_ctrl;
extern motor_measure_t motor_joint[6];//数组下标为0，3，4，5的是3508，下标为1，2的是6020
extern Referee_System_t Send_pack;

pid_type_def RobotArm_PID_Speed[6];
pid_type_def RobotArm_PID_Position[6];

float Joint_Speed_PID[6][3]={J1_Speed_Kp,J1_Speed_Ki,J1_Speed_Kd,
                             J2_Speed_Kp,J2_Speed_Ki,J2_Speed_Kd,
                             J3_Speed_Kp,J3_Speed_Ki,J3_Speed_Kd,
                             J4_Speed_Kp,J4_Speed_Ki,J4_Speed_Kd,
                             J5_Speed_Kp,J5_Speed_Ki,J5_Speed_Kd,
                             J6_Speed_Kp,J6_Speed_Ki,J6_Speed_Kd};

float Joint_Speed_Max_Iout[6]={J1_Speed_Max_Iout,J2_Speed_Max_Iout,J3_Speed_Max_Iout,
                               J4_Speed_Max_Iout,J5_Speed_Max_Iout,J6_Speed_Max_Iout};

float Joint_Speed_Max_Out[6]={J1_Speed_Max_Out,J2_Speed_Max_Out,J3_Speed_Max_Out,
                              J4_Speed_Max_Out,J5_Speed_Max_Out,J6_Speed_Max_Out};

float Joint_Location_PID[6][3]={J1_Location_Kp,J1_Location_Ki,J1_Location_Kd,
                                J2_Location_Kp,J2_Location_Ki,J2_Location_Kd,
                                J3_Location_Kp,J3_Location_Ki,J3_Location_Kd,
                                J4_Location_Kp,J4_Location_Ki,J4_Location_Kd,
                                J5_Location_Kp,J5_Location_Ki,J5_Location_Kd,
                                J6_Location_Kp,J6_Location_Ki,J6_Location_Kd};

float Joint_Location_Max_Iout[6]={J1_Location_Max_Iout,J2_Location_Max_Iout,J3_Location_Max_Iout,
                                  J4_Location_Max_Iout,J5_Location_Max_Iout,J6_Location_Max_Iout};

float Joint_Location_Max_Out[6]={J1_Location_Max_Out,J2_Location_Max_Out,J3_Location_Max_Out,
                                 J4_Location_Max_Out,J4_Location_Max_Out,J6_Location_Max_Out};

float mg=-9200;//重力
float a=0.001f;
float out[6]={0.0f,0.0f,0.0f,0.0f,0.0f,0.0f};

float JOINT_ANGLE_MAX[7] = 
{
	80.0f,	// YAW
	0.0f,	// PITCH1
    180.0f,	// PITCH2
	180.0f,	// ROLL1
	5.0f,	// PITCH3
	360.0f,	// ROLL2
	0,  //grip
};
float JOINT_ANGLE_MIN[7] = 
{
	-80.0f,	// YAW
	-180.0f,	// PITCH1
	-360.0f,	// PITCH2
	-180.0f,	// ROLL1
	-150.0f,	// PITCH3
	-360.0f,	// ROLL2
	0,  //grip
};
                                 
float MotorAngle[7];
int32_t angle_int32[7]={0,0,0,0,0,0,0};
joint Arm;
uint8_t claw_flag=1,claw_state=0;

void MotorInit(void);
void Motors_Data_Update(void);
void PID_Loop(void);


void MotorTask_F(void *argument)
{
	can_filter_init();
//	remote_control_init();
//	local_rc_ctrl=get_remote_control_point();
    osDelay(100);
    MotorInit();

	while(1)
	{
		PID_Loop();
		CAN_cmd_chassis(RobotArm_PID_Speed[0].out,RobotArm_PID_Speed[3].out,RobotArm_PID_Speed[4].out,RobotArm_PID_Speed[5].out);
		CAN_cmd_gimbal(RobotArm_PID_Speed[1].out+mg*cos(MotorAngle[1]/180.0f*PI),RobotArm_PID_Speed[2].out,0,0);
//        CAN_cmd_damiao(2000, 2000, 2000, 2000);
        Motors_Data_Update();
        SendControlData(&Arm,30);
        if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_15)==0)
        {
            if(claw_flag)
            {
                claw_state=(claw_state+1)%3;
                claw_flag=0;
            }
        }
        else if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_15)==1)
        {
            claw_flag=1;
        }

        HAL_UART_Transmit_IT(&huart1,(uint8_t *)&Send_pack,sizeof(Send_pack));
//        HAL_UART_Transmit_IT(&huart1,(uint8_t*)&Arm,sizeof(Arm));
	    osDelay(35);
//        while (HAL_UART_GetState(&huart1) == HAL_UART_STATE_BUSY_TX) 
//        {
//        // 可以在这里插入osDelay(1)（如果使用RTOS），或处理其他简单任务
//        }
	}
}

void MotorInit()
{
//数据初始化
	for(uint8_t i = 0;i<6;i++)
    {
      PID_init(&RobotArm_PID_Speed[i],DATA_NORMAL,Joint_Speed_PID[i],Joint_Speed_Max_Out[i],Joint_Speed_Max_Iout[i],NONE);
	  PID_init(&RobotArm_PID_Position[i],DATA_NORMAL,Joint_Location_PID[i],Joint_Location_Max_Out[i],Joint_Location_Max_Iout[i],NONE);
	  motor_joint[i].ecd_SUM = 0;
	  motor_joint[i].ecd_error = 0;
	  motor_joint[i].Last_ecd = motor_joint[i].ecd;
    }
}

/******************电机数据更新***************************/
void Motors_Data_Update(void)
{
    for(uint8_t i = 0;i<6;i++)
    {
	  motor_joint[i].ecd_error = motor_joint[i].ecd - motor_joint[i].Last_ecd;
	  motor_joint[i].ecd_error = motor_joint[i].ecd_error < -4095 ? motor_joint[i].ecd_error + 8191 :motor_joint[i].ecd_error;
	  motor_joint[i].ecd_error = motor_joint[i].ecd_error > 4095 ? motor_joint[i].ecd_error - 8191 :motor_joint[i].ecd_error;
	  motor_joint[i].ecd_SUM += motor_joint[i].ecd_error;
	  motor_joint[i].Last_ecd = motor_joint[i].ecd;
      MotorAngle[i]+=(float)motor_joint[i].ecd_error * (360.0f/8191.0f);
      MotorAngle[i]=a*out[i]+(1.0f-a)*MotorAngle[i];
      fp32_constrain(&MotorAngle[i],JOINT_ANGLE_MIN[i],JOINT_ANGLE_MAX[i]);
      out[i]=MotorAngle[i];
    }
   
//    angle_int32[0]=-(int32_t)(MotorAngle[0]*100.0f);
//    angle_int32[1]=(int32_t)(MotorAngle[1]*100.0f);
//    angle_int32[2]=-(int32_t)(MotorAngle[2]*100.0f);
//    angle_int32[3]=-(int32_t)(MotorAngle[3]*100.0f);
//    angle_int32[4]=-(int32_t)(MotorAngle[4]*100.0f);
//    angle_int32[5]=(int32_t)(MotorAngle[5]*100.0f);
//    angle_int32[6]=1;

    Arm.yaw=-MotorAngle[0];
    Arm.pitch1=MotorAngle[1];
    Arm.pitch2=-MotorAngle[2];
    Arm.roll1=-MotorAngle[3];
    Arm.pitch3=-MotorAngle[4];
    Arm.roll2=MotorAngle[5];
    if(claw_state==0)
    {Arm.Key_state=0.0f;}
    else if(claw_state==1)
    {Arm.Key_state=1.0f;}
    else if(claw_state==2)
    {Arm.Key_state=2.0f;}
}

//pid计算
void PID_Loop(void)
{
    //给电机加阻尼
    for(uint8_t i = 0;i<6;i++)
    {
        PID_calc(&RobotArm_PID_Speed[i],motor_joint[i].speed_rpm,0);
    }
}
