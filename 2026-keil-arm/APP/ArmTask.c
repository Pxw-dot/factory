#include "ArmTask.h"
#include "ArmBehavior.h"
#include "DecideTask.h"
#include "uart_bsp.h"
#include "action_group.h"

extern decide_move_t decide_move;
extern Motor_Parameters Robot_Arm_Datas;
extern uint8_t arm_flag;
//函数声明区
void RobotArmModeSet(Motor_Parameters *RobotArmMode);
static void RobotArmControl_fun(Motor_Parameters *RobotArmControl);
void RobotArmRCControl_fun(Motor_Parameters *RobotArmRCControl);
void RobotArmKeyControl(Motor_Parameters *RobotArmRCControl);

//死区限制
#define rc_deadline_limit(input, output, dealine)        \
	{                                                    \
		if ((input) > (dealine) || (input) < -(dealine)) \
		{                                                \
			(output) = (input);                          \
		}                                                \
		else                                             \
		{                                                \
			(output) = 0;                                \
		}                                                \
	}
//遥控器转换比例
#define SEN_PITCH1 0.3f
#define SEN_PITCH2 0.3f
#define SEN_ROLL1 0.5f
#define SEN_GRIP 0.01f
#define SEN_YAW 0.22f
#define SEN_PITCH3 0.3f
#define SEN_ROLL2 0.3f

float temp=0;
void ArmTask_F(void const * argument)
{
	elseInit();
	osDelay(500);
	Joint_init();

//	save_pos_zero(&hfdcan2,0x04,POS_MODE);
//  save_pos_zero(&hfdcan1,0x03,MIT_MODE);
	osDelay(500);
	while(1)
	{
		Motors_Data_Update();
        RobotArmModeSet(&Robot_Arm_Datas);
		RobotArmControl_fun(&Robot_Arm_Datas);
		Motors_Control_Loop();
		RobotArmMotorControl(&Robot_Arm_Datas);
		osDelay(1);
	}
}


//决策模式转换到机械臂模式
void RobotArmModeSet(Motor_Parameters *RobotArmMode)
{
	if(RobotArmMode == NULL)
	{
		return;
	}
    RobotArmMode->RobotArm_Mode_Last = RobotArmMode->RobotArm_Mode;
	switch (decide_move.decide_mode)
	{
	case DECIDE_RELAX:
		RobotArmMode->RobotArm_Mode = ROBOTARM_RELAX;
		break;
	case DECIDE_RC:
		RobotArmMode->RobotArm_Mode = ROBOTARM_RC;
		break;
	case DECIDE_DISIBLE:
		RobotArmMode->RobotArm_Mode = ROBOTARM_DISIBLE;
		break;
	case DECIDE_CUSTOMER:
		RobotArmMode->RobotArm_Mode = ROBOTARM_CUSTOMER;
		break;
    case DECIDE_ACTION:
		RobotArmMode->RobotArm_Mode = ROBOTARM_ACTION;
		break;
	default:
		RobotArmMode->RobotArm_Mode = ROBOTARM_RELAX;
		break;
	}
     
}

//机械臂模式转换到实际操控
static void RobotArmControl_fun(Motor_Parameters *RobotArmControl)
{
	if(RobotArmControl == NULL)
	{
		return;
	}

	switch (RobotArmControl->RobotArm_Mode)
	{
	case ROBOTARM_RELAX:
		// 机械臂放松
		// RobotArmRelax(RobotArmControl);
		break;
	case ROBOTARM_RC:
		// 遥控器控制机械臂
		RobotArmRCControl_fun(RobotArmControl);
		break;
	case ROBOTARM_KEY:
		// 键盘控制机械臂
		RobotArmKeyControl(RobotArmControl);
		break;
	
	case ROBOTARM_CUSTOMER:
		DataCombine();
		break;
    
    case ROBOTARM_ACTION:
//		action_fun();
		break;
	
	default:
		// 机械臂放松
		// RobotArmRelax(RobotArmControl);
		break;
	}
}

//机械臂遥控器控制
void RobotArmRCControl_fun(Motor_Parameters *RobotArmRCControl)
{
	float Channal_Yaw,Channal_Pitch1,Channal_Pitch2,Channal_Roll1,Channal_Pitch3,Channal_Roll2,Channal_grip;

	if(RobotArmRCControl->RobotArm_Mode_Last != ROBOTARM_RC)
	{
		// 切换到遥控器控制模式，进行初始化
		RobotArmAimLocationSet(RobotArmRCControl, AXIE_Yaw, RobotArmRCControl->Arm_Location_Now.Struct.Yaw);
		RobotArmAimLocationSet(RobotArmRCControl, AXIE_Pitch1, RobotArmRCControl->Arm_Location_Now.Struct.Pitch1);
		RobotArmAimLocationSet(RobotArmRCControl, AXIE_Pitch2, RobotArmRCControl->Arm_Location_Now.Struct.Pitch2);
		RobotArmAimLocationSet(RobotArmRCControl, AXIE_Roll1, RobotArmRCControl->Arm_Location_Now.Struct.Roll1);
		RobotArmAimLocationSet(RobotArmRCControl, AXIE_Pitch3, RobotArmRCControl->Arm_Location_Now.Struct.Pitch3);
//		RobotArmAimLocationSet(RobotArmRCControl, AXIE_Roll2, RobotArmRCControl->Arm_Location_Now.Struct.Roll2);
		RobotArmAimLocationSet(RobotArmRCControl, AXIE_grip, RobotArmRCControl->Arm_Location_Now.Struct.grip);
	}
    if(arm_flag==1)
   {
    rc_deadline_limit(RobotArmRCControl->RC_Data->rc.ch[RC_CHANNEL_RH],Channal_Yaw,30);//右水平，控制yaw
    rc_deadline_limit(RobotArmRCControl->RC_Data->rc.ch[RC_CHANNEL_LV],Channal_Pitch1,30);//左垂直，控制pitch1
    rc_deadline_limit(RobotArmRCControl->RC_Data->rc.ch[RC_CHANNEL_RV],Channal_Pitch2,30);//右垂直，控制pitch2
    // rc_deadline_limit(RobotArmRCControl->RC_Data->rc.ch[RC_CHANNEL_LH],Channal_grip,30);//左垂直，控制grip	
   	

	Channal_Yaw *= SEN_YAW/660.0f; //转换为角度增量
	Channal_Pitch1 *= SEN_PITCH1/660.0f; //转换为角度增量
	Channal_Pitch2 *= SEN_PITCH2/660.0f; //转换为角度增量
	
	// Channal_grip *= SEN_GRIP/660.0f; //转换为角度增量

	RobotArmAimLocationSet(RobotArmRCControl, AXIE_Yaw, RobotArmRCControl->Arm_Location_Aim.Struct.Yaw + Channal_Yaw);
	RobotArmAimLocationSet(RobotArmRCControl, AXIE_Pitch1, RobotArmRCControl->Arm_Location_Aim.Struct.Pitch1 + Channal_Pitch1);
	RobotArmAimLocationSet(RobotArmRCControl, AXIE_Pitch2, RobotArmRCControl->Arm_Location_Aim.Struct.Pitch2 + Channal_Pitch2);
	
	// RobotArmAimLocationSet(RobotArmRCControl, AXIE_grip, RobotArmRCControl->Arm_Location_Aim.Struct.grip + Channal_grip);
   }
   else if(arm_flag==2)
   {
      rc_deadline_limit(RobotArmRCControl->RC_Data->rc.ch[RC_CHANNEL_LH],Channal_Pitch3,30);//左水平，控制pitch3
      rc_deadline_limit(RobotArmRCControl->RC_Data->rc.ch[RC_CHANNEL_LV],Channal_Roll2,30);//左垂直，控制roll2
      rc_deadline_limit(RobotArmRCControl->RC_Data->rc.ch[RC_CHANNEL_RV],Channal_grip,30);//右垂直，控制夹爪
      rc_deadline_limit(RobotArmRCControl->RC_Data->rc.ch[RC_CHANNEL_RH],Channal_Roll1,30);//右水平

      Channal_Roll1 *= SEN_ROLL1/660.0f; //转换为角度增量
      Channal_Pitch3 *= SEN_PITCH3/660.0f; //转换为角度增量
	  Channal_Roll2 *= SEN_ROLL2/660.0f; //转换为角度增量
      motor[MotorGrip].ctrl.tor_set=(Channal_grip/660.0f)*0.9f;
      
      RobotArmAimLocationSet(RobotArmRCControl, AXIE_Roll1, RobotArmRCControl->Arm_Location_Aim.Struct.Roll1 + Channal_Roll1);
      RobotArmAimLocationSet(RobotArmRCControl, AXIE_Pitch3, RobotArmRCControl->Arm_Location_Aim.Struct.Pitch3 + Channal_Pitch3);
	  RobotArmAimLocationSet(RobotArmRCControl, AXIE_Roll2, RobotArmRCControl->Arm_Location_Aim.Struct.Roll2 + Channal_Roll2);
   }
}

#define YAW_RATIO_KEY 0.01f
#define PITCH1_RATIO_KEY 0.01f
#define PITCH2_RATIO_KEY 0.01f
#define GRIP_RATIO_KEY 0.01f
void RobotArmKeyControl(Motor_Parameters *ControlDatas)
{
	float Channal_Yaw,Channal_Pitch1,Channal_Pitch2,Channal_grip;

	if(ISKEYDOWN_SHIFT(ControlDatas->RC_Data))
    {
		Channal_Yaw += (float)IfKeyDown(ControlDatas->RC_Data->key.v, KEY_PRESSED_OFFSET_Z) * YAW_RATIO_KEY;
		Channal_Yaw -= (float)IfKeyDown(ControlDatas->RC_Data->key.v, KEY_PRESSED_OFFSET_C) * YAW_RATIO_KEY;
		Channal_Pitch1 += (float)IfKeyDown(ControlDatas->RC_Data->key.v, KEY_PRESSED_OFFSET_A) * PITCH1_RATIO_KEY;
		Channal_Pitch1 -= (float)IfKeyDown(ControlDatas->RC_Data->key.v, KEY_PRESSED_OFFSET_Q) * PITCH1_RATIO_KEY;
		Channal_Pitch2 += (float)IfKeyDown(ControlDatas->RC_Data->key.v, KEY_PRESSED_OFFSET_S) * PITCH2_RATIO_KEY;
		Channal_Pitch2 -= (float)IfKeyDown(ControlDatas->RC_Data->key.v, KEY_PRESSED_OFFSET_W) * PITCH2_RATIO_KEY;
	
	}
	
	abs_limit(&Channal_Yaw, 1.0f);
	abs_limit(&Channal_Pitch1, 1.0f);
	abs_limit(&Channal_Pitch2, 1.0f);

	RobotArmAimLocationDeltaSet(ControlDatas, AXIE_Yaw, Channal_Yaw);
	RobotArmAimLocationDeltaSet(ControlDatas, AXIE_Pitch1, Channal_Pitch1);
	RobotArmAimLocationDeltaSet(ControlDatas, AXIE_Pitch2, Channal_Pitch2);
}
