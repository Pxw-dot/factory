#include "ArmBehavior.h"
#include "dm_motor_drv.h"
#include "math.h"
//#include "CustomControler.h"

Motor_Parameters Robot_Arm_Datas;
float T1=0.0f,T2=0.0f;
float m1g=8.5f,l1=1.57f,d1=0.75f,m2g=9.5f,d2=0.6f,theta1=0.0f,theta2=0.0f;
extern uint8_t arm_mg_flag;
extern referee_mappingdata_t referee_mapping_data;

pid_type_def RobotArm_PID_Position[7];
pid_type_def RobotArm_PID_Speed[7];

float JOINT_ANGLE_MAX[7] = {
	80.0f,	// YAW
	0,	    // PITCH1
    360.0f,	// PITCH2
	180.0f,	// ROLL1
	150.0f,	// PITCH3
	360.0f,	// ROLL2
	0,      // grip
};
float JOINT_ANGLE_MIN[7] = {
	-80.0f,	    // YAW
	-180.0f,	// PITCH1
	-180.0f,	        // PITCH2
	-180.0f,	// ROLL1
	-5.0f,	// PITCH3
	-360.0f,	// ROLL2
	0,          // grip
};

#define FABS(A) (((A) < 0) ? -(A) : (A))
#define ReadyDetectionTime 250
#define ReadyDetectPrecision 2.5f



//函数声明区
uint8_t RobotArm_Location_State_Update(void);

/**************************返回电机结构体***************************/
Motor_Parameters * get_Robot_Arm_Datas_Point(void)
{
    return &Robot_Arm_Datas;
}

/*******************初始化函数*********************************/
void Joint_init(void)
{
    //电机上电后位置初始化
    for (int i = 0; i < 7; i++)
    {
        Robot_Arm_Datas.Arm_Location_Now.Array[i] = JOINT_ANGLE_INIT[i];
        Robot_Arm_Datas.Arm_Location_Aim.Array[i] = JOINT_ANGLE_INIT[i];
    }
    //编码值转换为角度
    for (uint8_t i = 0; i < 7; i++)
    {
        Robot_Arm_Datas.Joint_Parameters[i].Ratio = JOINT_RATIO[i];
    }
    //pid参数初始化
    for (int i = 0; i < 7; i++)// 速度环
    {
        float Joint_Speed_PID[3] = {JOINT_MOTOR_SPEED_KP[i], JOINT_MOTOR_SPEED_KI[i], JOINT_MOTOR_SPEED_KD[i]};
        PID_init(&RobotArm_PID_Speed[i],0,Joint_Speed_PID,JOINT_MOTOR_SPEED_MAXOUT[i],JOINT_MOTOR_SPEED_MAXIOUT[i]);
    }
    for (int i = 0; i < 7; i++)// 位置环
    {
        float Joint_Location_PID[3] = {JOINT_MOTOR_LOCATION_KP[i], JOINT_MOTOR_LOCATION_KI[i], JOINT_MOTOR_LOCATION_KD[i]};
        PID_init(&RobotArm_PID_Position[i],0,Joint_Location_PID,JOINT_MOTOR_LOCATION_MAXOUT[i],JOINT_MOTOR_LOCATION_MAXIOUT[i]);
    }

    //电机关联
    Robot_Arm_Datas.All[0].DM_Revice_MotorData = motor_address_get(0);
    Robot_Arm_Datas.All[1].DM_Revice_MotorData = motor_address_get(1);
    Robot_Arm_Datas.All[2].DM_Revice_MotorData = motor_address_get(2);
    Robot_Arm_Datas.All[3].DM_Revice_MotorData = motor_address_get(3);
    Robot_Arm_Datas.All[4].DJI_Revice_MotorData = get_Chassis_Motor_Measure_Point(0);
    Robot_Arm_Datas.All[5].DJI_Revice_MotorData = get_Chassis_Motor_Measure_Point(1);
    Robot_Arm_Datas.All[6].DM_Revice_MotorData = motor_address_get(6);

     // 数据初始化
    for(uint8_t i = 0; i < 4; i++)
    {
        Robot_Arm_Datas.All[i].ecd_SUM = 0;
        Robot_Arm_Datas.All[i].ecd_error = 0;
        Robot_Arm_Datas.All[i].Last_ecd = Robot_Arm_Datas.All[i].DM_Revice_MotorData->para.pos;
    }
    for(uint8_t i = 0; i < 2; i++)
    {
        Robot_Arm_Datas.All[4+i].ecd_SUM = 0;
        Robot_Arm_Datas.All[4+i].ecd_error = 0;
        Robot_Arm_Datas.All[4+i].Last_ecd = Robot_Arm_Datas.All[4+i].DJI_Revice_MotorData->ecd;
    }
    
        Robot_Arm_Datas.All[6].ecd_SUM = 0;
        Robot_Arm_Datas.All[6].ecd_error = 0;
        Robot_Arm_Datas.All[6].Last_ecd = Robot_Arm_Datas.All[6].DM_Revice_MotorData->para.pos;
    
}

void elseInit(void)
{
    //遥控器初始化
    Robot_Arm_Datas.RC_Data = get_remote_control_point();
    //dm初始化
    dm_motor_init();
    //dm发送使能
    MotorEnableSend();


}
/******************电机数据更新***************************/
void Motors_Data_Update(void)
{
    for (int i = 0; i < 4; i++)
    {
        Robot_Arm_Datas.All[i].ecd_error = Robot_Arm_Datas.All[i].DM_Revice_MotorData->para.pos - Robot_Arm_Datas.All[i].Last_ecd;
        Robot_Arm_Datas.All[i].ecd_error = Robot_Arm_Datas.All[i].ecd_error > 3.14f ? Robot_Arm_Datas.All[i].ecd_error - 6.28f : Robot_Arm_Datas.All[i].ecd_error;
        Robot_Arm_Datas.All[i].ecd_error = Robot_Arm_Datas.All[i].ecd_error < -3.14f ? Robot_Arm_Datas.All[i].ecd_error + 6.28f : Robot_Arm_Datas.All[i].ecd_error;
        Robot_Arm_Datas.All[i].ecd_SUM += Robot_Arm_Datas.All[i].ecd_error;
        Robot_Arm_Datas.All[i].Last_ecd = Robot_Arm_Datas.All[i].DM_Revice_MotorData->para.pos;
    }
//     for (int i = 0; i < 4; i++)
//     {
//         Robot_Arm_Datas.All[i].ecd_error = Robot_Arm_Datas.All[i].DM_Revice_MotorData->para.pos - Robot_Arm_Datas.All[i].Last_ecd;
//         Robot_Arm_Datas.All[i].ecd_error = Robot_Arm_Datas.All[i].ecd_error > 12.5 ? Robot_Arm_Datas.All[i].ecd_error - 25.0 : Robot_Arm_Datas.All[i].ecd_error;
//         Robot_Arm_Datas.All[i].ecd_error = Robot_Arm_Datas.All[i].ecd_error < -12.5 ? Robot_Arm_Datas.All[i].ecd_error + 25.0 : Robot_Arm_Datas.All[i].ecd_error;
//         Robot_Arm_Datas.All[i].ecd_SUM += Robot_Arm_Datas.All[i].ecd_error;
//         Robot_Arm_Datas.All[i].Last_ecd = Robot_Arm_Datas.All[i].DM_Revice_MotorData->para.pos;
//     }
    for (int i = 0; i < 2; i++)
    {
    Robot_Arm_Datas.All[4+i].ecd_error = Robot_Arm_Datas.All[4+i].DJI_Revice_MotorData->ecd - Robot_Arm_Datas.All[4+i].Last_ecd;
    Robot_Arm_Datas.All[4+i].ecd_error = Robot_Arm_Datas.All[4+i].ecd_error > 4095 ? Robot_Arm_Datas.All[4+i].ecd_error - 8191 : Robot_Arm_Datas.All[4+i].ecd_error;
    Robot_Arm_Datas.All[4+i].ecd_error = Robot_Arm_Datas.All[4+i].ecd_error < -4095 ? Robot_Arm_Datas.All[4+i].ecd_error + 8191 : Robot_Arm_Datas.All[4+i].ecd_error;
    Robot_Arm_Datas.All[4+i].ecd_SUM += Robot_Arm_Datas.All[4+i].ecd_error;
    Robot_Arm_Datas.All[4+i].Last_ecd = Robot_Arm_Datas.All[4+i].DJI_Revice_MotorData->ecd;
    }
        Robot_Arm_Datas.All[6].ecd_error = Robot_Arm_Datas.All[6].DM_Revice_MotorData->para.pos - Robot_Arm_Datas.All[6].Last_ecd;
        Robot_Arm_Datas.All[6].ecd_error = Robot_Arm_Datas.All[6].ecd_error > 3.14f ? Robot_Arm_Datas.All[6].ecd_error - 6.28f : Robot_Arm_Datas.All[6].ecd_error;
        Robot_Arm_Datas.All[6].ecd_error = Robot_Arm_Datas.All[6].ecd_error < -3.14f ? Robot_Arm_Datas.All[6].ecd_error + 6.28f : Robot_Arm_Datas.All[6].ecd_error;
        Robot_Arm_Datas.All[6].ecd_SUM += Robot_Arm_Datas.All[6].ecd_error;
        Robot_Arm_Datas.All[6].Last_ecd = Robot_Arm_Datas.All[6].DM_Revice_MotorData->para.pos;
    
    //编码值数据转换
    Robot_Arm_Datas.Arm_Location_Now.Struct.Yaw += Robot_Arm_Datas.All[0].ecd_error * Robot_Arm_Datas.Joint_Parameters[0].Ratio;
    Robot_Arm_Datas.Arm_Location_Now.Struct.Pitch1 += Robot_Arm_Datas.All[1].ecd_error * Robot_Arm_Datas.Joint_Parameters[1].Ratio;
    Robot_Arm_Datas.Arm_Location_Now.Struct.Pitch2 += Robot_Arm_Datas.All[2].ecd_error * Robot_Arm_Datas.Joint_Parameters[2].Ratio;
    Robot_Arm_Datas.Arm_Location_Now.Struct.Roll1 += Robot_Arm_Datas.All[3].ecd_error *180/3.14f;
    Robot_Arm_Datas.Arm_Location_Now.Struct.Pitch3 += Robot_Arm_Datas.All[4].ecd_error * Robot_Arm_Datas.Joint_Parameters[4].Ratio;
    Robot_Arm_Datas.Arm_Location_Now.Struct.Roll2 += Robot_Arm_Datas.All[5].ecd_error * Robot_Arm_Datas.Joint_Parameters[5].Ratio;
    Robot_Arm_Datas.Arm_Location_Now.Struct.grip += Robot_Arm_Datas.All[6].ecd_error * Robot_Arm_Datas.Joint_Parameters[6].Ratio;

    RobotArm_Location_State_Update();
}

//机械臂各关节到位情况
uint8_t RobotArm_Location_State_Update(void)
{
    return 0;
}

//pid计算
void PID_Loop(void)
{
    //位置环计算
    PID_calc(&RobotArm_PID_Position[0], Robot_Arm_Datas.Arm_Location_Now.Struct.Yaw, Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw);
    PID_calc(&RobotArm_PID_Position[1], Robot_Arm_Datas.Arm_Location_Now.Struct.Pitch1, Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1);
    PID_calc(&RobotArm_PID_Position[2], Robot_Arm_Datas.Arm_Location_Now.Struct.Pitch2, Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2);
    // PID_calc(&RobotArm_PID_Position[3], Robot_Arm_Datas.Arm_Location_Now.Struct.Roll1, Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1);
    PID_calc(&RobotArm_PID_Position[4], Robot_Arm_Datas.Arm_Location_Now.Struct.Pitch3, Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3);
    PID_calc(&RobotArm_PID_Position[5], Robot_Arm_Datas.Arm_Location_Now.Struct.Roll2, Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2);
    PID_calc(&RobotArm_PID_Position[6], Robot_Arm_Datas.Arm_Location_Now.Struct.grip, Robot_Arm_Datas.Arm_Location_Aim.Struct.grip);


    //速度环计算
    motor[MotorYaw].ctrl.tor_set = PID_calc(&RobotArm_PID_Speed[0], Robot_Arm_Datas.All[0].DM_Revice_MotorData->para.vel, RobotArm_PID_Position[0].out);
    motor[MotorPitch1].ctrl.tor_set = PID_calc(&RobotArm_PID_Speed[1], Robot_Arm_Datas.All[1].DM_Revice_MotorData->para.vel, RobotArm_PID_Position[1].out);
    motor[MotorPitch2].ctrl.tor_set = PID_calc(&RobotArm_PID_Speed[2], Robot_Arm_Datas.All[2].DM_Revice_MotorData->para.vel, RobotArm_PID_Position[2].out);
    // motor[MotorRoll1].ctrl.tor_set = PID_calc(&RobotArm_PID_Speed[3], Robot_Arm_Datas.All[3].DM_Revice_MotorData->para.vel, RobotArm_PID_Position[3].out);
    PID_calc(&RobotArm_PID_Speed[4], Robot_Arm_Datas.All[4].DJI_Revice_MotorData->rpm, RobotArm_PID_Position[4].out);
    PID_calc(&RobotArm_PID_Speed[5], Robot_Arm_Datas.All[5].DJI_Revice_MotorData->rpm, RobotArm_PID_Position[5].out);
//    if(Robot_Arm_Datas.RobotArm_Mode==ROBOTARM_CUSTOMER)
//    {motor[MotorGrip].ctrl.tor_set = Robot_Arm_Datas.RC_Data->rc.ch[RC_CHANNEL_RV]/660.0f;}

    //4310位置速度模式设置
    motor[MotorRoll1].ctrl.pos_set = (Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1 /180.0f)*PI;
    motor[MotorRoll1].ctrl.vel_set = PI;
    if(referee_mapping_data.ext_customcontroler_data.Key_State==1.0f)
    {motor[MotorGrip].ctrl.tor_set =0.7f;}
    else if(referee_mapping_data.ext_customcontroler_data.Key_State==2.0f)
    {motor[MotorGrip].ctrl.tor_set = -1.0f;}
    else if(referee_mapping_data.ext_customcontroler_data.Key_State==0.0f)
    {motor[MotorGrip].ctrl.tor_set =0.0f;}
    
        theta1=-motor[MotorPitch1].para.pos+0.063f;
        theta2=motor[MotorPitch2].para.pos-0.0266f;
        
        T2=m2g*d2*cos(theta2-theta1);
        T1=m1g*d1*cos(theta1)+m2g*l1*cos(theta1)-m2g*d2*cos(theta2-theta1);
        motor[MotorPitch1].ctrl.tor_set-=T1;
        motor[MotorPitch2].ctrl.tor_set+=T2;
        
//        motor[MotorPitch1].ctrl.tor_set=-T1;
//        motor[MotorPitch1].ctrl.tor_set=0;
//        motor[MotorPitch2].ctrl.tor_set=T2;
    
}

//电机闭环控制
void Motors_Control_Loop(void)
{
    if(Robot_Arm_Datas.RobotArm_Mode != ROBOTARM_RELAX)
    {
        PID_Loop();
    }
    else if (Robot_Arm_Datas.RobotArm_Mode == ROBOTARM_RELAX) 
    {
        uint8_t i = 0;
        for(i=0;i<7;++i)
        {
            PID_clear(&RobotArm_PID_Position[i]);
            PID_clear(&RobotArm_PID_Speed[i]);
        }
    }
}

//电机控制发送
int EnableFlag = 0;//当为0时再发送一次DM电机使能
void Motors_Control_Send(void)
{
    if(EnableFlag == 0)
    {
        MotorEnableSend();
        EnableFlag = 1;
    }
//    motor[MotorYaw].ctrl.tor_set=0;
//    motor[MotorPitch1].ctrl.tor_set=0;
//    motor[MotorPitch2].ctrl.tor_set=0;
//    motor[MotorGrip].ctrl.tor_set =0;
    MotorCtrlSend();//DM电机发送扭矩
    CAN_cmd_chassis(RobotArm_PID_Speed[4].out,RobotArm_PID_Speed[5].out);//DJI电机发送电流
//    CAN_cmd_chassis(0,0);
}

//电机失能
void Motors_Control_Disable(void)
{
    MotorDisableSend();
    CAN_cmd_chassis(0,0);
    EnableFlag = 0;
}

//机械臂电机控制
void RobotArmMotorControl(Motor_Parameters *RobotArmLocationControl)
{
    switch (RobotArmLocationControl->RobotArm_Mode)
    {
    case ROBOTARM_RELAX:
        MotorEnableSend( );
        break;
    
    case ROBOTARM_RC:
        Motors_Control_Send();
        break;
    
    case ROBOTARM_DISIBLE:
        Motors_Control_Disable();
        break;

    case ROBOTARM_CUSTOMER:
        Motors_Control_Send();
        break;
    
     case ROBOTARM_ACTION:
        Motors_Control_Send();
        break;
    
    default:
        break;
    }
}

//机械臂目标位置设置
void RobotArmAimLocationSet_Free(Motor_Parameters *RobotArmLocation, Axie_e Axie, float Value)
{
    switch(Axie)
    {
        case AXIE_Yaw:
            RobotArmLocation->Arm_Location_Aim.Struct.Yaw = Value;
            break;
        case AXIE_Pitch1:
            RobotArmLocation->Arm_Location_Aim.Struct.Pitch1 = Value;
            break;
        case AXIE_Pitch2:
            RobotArmLocation->Arm_Location_Aim.Struct.Pitch2 = Value;
            break;
        case AXIE_Roll1:
            RobotArmLocation->Arm_Location_Aim.Struct.Roll1 = Value;
            break;
        case AXIE_Pitch3:
            RobotArmLocation->Arm_Location_Aim.Struct.Pitch3 = Value;
            break;
        case AXIE_Roll2:
            RobotArmLocation->Arm_Location_Aim.Struct.Roll2 = Value;
            break;
        case AXIE_grip:
            RobotArmLocation->Arm_Location_Aim.Struct.grip = Value;
            break;
        default:
            break;
    }
}


//机械臂目标位置设置（含限幅）
void RobotArmAimLocationSet(Motor_Parameters *RobotArmLocation, Axie_e Axie, float Value)
{
    switch(Axie)
    {
        case AXIE_Yaw:
            //不需要限幅
            RobotArmLocation->Arm_Location_Aim.Struct.Yaw = fp32_constrain(Value, JOINT_ANGLE_MIN[0], JOINT_ANGLE_MAX[0]);
//            RobotArmLocation->Arm_Location_Aim.Struct.Yaw = Value;
            break;
        case AXIE_Pitch1:
            RobotArmLocation->Arm_Location_Aim.Struct.Pitch1 = fp32_constrain(Value, JOINT_ANGLE_MIN[1], JOINT_ANGLE_MAX[1]);
            break;
        case AXIE_Pitch2:
            RobotArmLocation->Arm_Location_Aim.Struct.Pitch2 = fp32_constrain(Value, JOINT_ANGLE_MIN[2], JOINT_ANGLE_MAX[2]);
            break;
        case AXIE_Roll1:
            RobotArmLocation->Arm_Location_Aim.Struct.Roll1 = fp32_constrain(Value, JOINT_ANGLE_MIN[3], JOINT_ANGLE_MAX[3]);
//            RobotArmLocation->Arm_Location_Aim.Struct.Roll1 = Value;
            break;
        case AXIE_Pitch3:
            RobotArmLocation->Arm_Location_Aim.Struct.Pitch3 = fp32_constrain(Value, JOINT_ANGLE_MIN[4], JOINT_ANGLE_MAX[4]);
            break;
        case AXIE_Roll2:
            RobotArmLocation->Arm_Location_Aim.Struct.Roll2 = fp32_constrain(Value, JOINT_ANGLE_MIN[5], JOINT_ANGLE_MAX[5]);
            break;
        case AXIE_grip:
            RobotArmLocation->Arm_Location_Aim.Struct.grip = fp32_constrain(Value, JOINT_ANGLE_MIN[6], JOINT_ANGLE_MAX[6]);
            break;
        default:
            break;
    }
}

//机械臂目标位置增量设置(含限幅)
void RobotArmAimLocationDeltaSet(Motor_Parameters *RobotArmLocation, Axie_e Axie, float DeltaValue)
{
    switch (Axie)
    {
    case AXIE_Yaw:
        RobotArmLocation->Arm_Location_Aim.Struct.Yaw += DeltaValue;
        // RobotArmLocation->Arm_Location_Aim.Struct.Yaw = fp32_constrain(RobotArmLocation->Arm_Location_Aim.Struct.Yaw, JOINT_ANGLE_MIN[0], JOINT_ANGLE_MAX[0]);
        break;
    
    case AXIE_Pitch1:
        RobotArmLocation->Arm_Location_Aim.Struct.Pitch1 += DeltaValue;
        RobotArmLocation->Arm_Location_Aim.Struct.Pitch1 = fp32_constrain(RobotArmLocation->Arm_Location_Aim.Struct.Pitch1, JOINT_ANGLE_MIN[1], JOINT_ANGLE_MAX[1]);
        break;
    
    case AXIE_Pitch2:
        RobotArmLocation->Arm_Location_Aim.Struct.Pitch2 += DeltaValue;
        RobotArmLocation->Arm_Location_Aim.Struct.Pitch2 = fp32_constrain(RobotArmLocation->Arm_Location_Aim.Struct.Pitch2, JOINT_ANGLE_MIN[2], JOINT_ANGLE_MAX[2]);
        break;
    
    case AXIE_Roll1:
        RobotArmLocation->Arm_Location_Aim.Struct.Roll1 += DeltaValue;
        RobotArmLocation->Arm_Location_Aim.Struct.Roll1 = fp32_constrain(RobotArmLocation->Arm_Location_Aim.Struct.Roll1, JOINT_ANGLE_MIN[3], JOINT_ANGLE_MAX[3]);
        break;
    
    case AXIE_Pitch3:
        RobotArmLocation->Arm_Location_Aim.Struct.Pitch3 += DeltaValue;
        RobotArmLocation->Arm_Location_Aim.Struct.Pitch3 = fp32_constrain(RobotArmLocation->Arm_Location_Aim.Struct.Pitch3, JOINT_ANGLE_MIN[4], JOINT_ANGLE_MAX[4]);
        break;
    
    case AXIE_Roll2:
        RobotArmLocation->Arm_Location_Aim.Struct.Roll2 += DeltaValue;
        RobotArmLocation->Arm_Location_Aim.Struct.Roll2 = fp32_constrain(RobotArmLocation->Arm_Location_Aim.Struct.Roll2, JOINT_ANGLE_MIN[5], JOINT_ANGLE_MAX[5]);
        break;

    case AXIE_grip:
        RobotArmLocation->Arm_Location_Aim.Struct.grip += DeltaValue;
        RobotArmLocation->Arm_Location_Aim.Struct.grip = fp32_constrain(RobotArmLocation->Arm_Location_Aim.Struct.grip, JOINT_ANGLE_MIN[6], JOINT_ANGLE_MAX[6]);
        break;
    
    default:
        break;
    }
}
