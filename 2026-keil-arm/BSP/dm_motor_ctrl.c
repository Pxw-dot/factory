#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "ArmBehavior.h"

//在dm_motor_drv.h里的结构体：motor_t
extern motor_t motor[num];

motor_t *motor_address_get(uint8_t i)
{
	return &motor[i];
}

/**
************************************************************************
* @brief:      	dm_motor_init: 达妙电机初始化函数
* @param:      	void
* @retval:     	void
* @details:    	初始化1个DM4310型号的电机，设置默认参数和控制模式。
*               设置ID、控制模式和命令模式等信息。
************************************************************************
**/
void dm_motor_init(void) 
{
	//初始化电机
	memset(&motor[MotorYaw],0, sizeof(motor[MotorYaw]));
	memset(&motor[MotorPitch1],0, sizeof(motor[MotorPitch1]));
	memset(&motor[MotorPitch2],0, sizeof(motor[MotorPitch2]));
	memset(&motor[MotorRoll1],0, sizeof(motor[MotorRoll1]));
//    memset(&motor[MotorPitch3],0, sizeof(motor[MotorPitch3]));
//	memset(&motor[MotorRoll2],0, sizeof(motor[MotorRoll2]));
	memset(&motor[MotorGrip],0, sizeof(motor[MotorGrip]));
	//MotorYaw的电机信息
	motor[MotorYaw].id			  = 0x01;
	motor[MotorYaw].mst_id		  = 0x11;
	motor[MotorYaw].tmp.read_flag = 1;
	motor[MotorYaw].ctrl.mode	  =mit_mode;
	motor[MotorYaw].ctrl.vel_set  = 0.0f;
	motor[MotorYaw].ctrl.pos_set  = 0.0f;
	motor[MotorYaw].ctrl.tor_set  = 0.0f;
	motor[MotorYaw].ctrl.cur_set  = 0.0f;
	motor[MotorYaw].ctrl.kp_set	  = 0.0f;
	motor[MotorYaw].ctrl.kd_set	  = 0.0f;
	motor[MotorYaw].tmp.PMAX	  = 3.14f;
	motor[MotorYaw].tmp.VMAX	  = 10.0f;
	motor[MotorYaw].tmp.TMAX	  = 28.0f;
	//MotorPitch1的电机信息
	motor[MotorPitch1].id			  = 0x02;
	motor[MotorPitch1].mst_id		  = 0x22; 
	motor[MotorPitch1].tmp.read_flag = 1;
	motor[MotorPitch1].ctrl.mode	  =mit_mode;
	motor[MotorPitch1].ctrl.vel_set  = 0.0f;
	motor[MotorPitch1].ctrl.pos_set  = 0.0f;
	motor[MotorPitch1].ctrl.tor_set  = 0.0f;
	motor[MotorPitch1].ctrl.cur_set  = 0.0f;
	motor[MotorPitch1].ctrl.kp_set	  = 0.0f;
	motor[MotorPitch1].ctrl.kd_set	  = 0.0f;
	motor[MotorPitch1].tmp.PMAX	  = 3.14f;
	motor[MotorPitch1].tmp.VMAX	  = 45.0f;
	motor[MotorPitch1].tmp.TMAX	  = 54.0f;
	//MotorPitch2的电机信息
	motor[MotorPitch2].id			  = 0x03;
	motor[MotorPitch2].mst_id		  = 0x33; 
	motor[MotorPitch2].tmp.read_flag = 1;
	motor[MotorPitch2].ctrl.mode	  =mit_mode;
	motor[MotorPitch2].ctrl.vel_set  = 0.0f;
	motor[MotorPitch2].ctrl.pos_set  = 0.0f;
	motor[MotorPitch2].ctrl.tor_set  = 0.0f;
	motor[MotorPitch2].ctrl.cur_set  = 0.0f;
	motor[MotorPitch2].ctrl.kp_set	  = 0.0f;
	motor[MotorPitch2].ctrl.kd_set	  = 0.0f;
	motor[MotorPitch2].tmp.PMAX	  = 3.14f;
	motor[MotorPitch2].tmp.VMAX	  = 20.0f;
	motor[MotorPitch2].tmp.TMAX	  = 120.0f;
	// //MotorRoll1的电机信息
	// motor[MotorRoll1].id			  = 0x04;
	// motor[MotorRoll1].mst_id		  = 0x44; 
	// motor[MotorRoll1].tmp.read_flag = 1;
	// motor[MotorRoll1].ctrl.mode	  =mit_mode;
	// motor[MotorRoll1].ctrl.vel_set  = 0.0f;
	// motor[MotorRoll1].ctrl.pos_set  = 0.0f;
	// motor[MotorRoll1].ctrl.tor_set  = 0.0f;
	// motor[MotorRoll1].ctrl.cur_set  = 0.0f;
	// motor[MotorRoll1].ctrl.kp_set	  = 0.0f;
	// motor[MotorRoll1].ctrl.kd_set	  = 0.0f;
	// motor[MotorRoll1].tmp.PMAX	  = 3.14f;
	// motor[MotorRoll1].tmp.VMAX	  = 30.0f;
	// motor[MotorRoll1].tmp.TMAX	  = 10.0f;

	//MotorRoll1的电机信息
	motor[MotorRoll1].id			  = 0x04;
	motor[MotorRoll1].mst_id		  = 0x44; 
	motor[MotorRoll1].tmp.read_flag = 1;
	motor[MotorRoll1].ctrl.mode	  =pos_mode;
	motor[MotorRoll1].ctrl.vel_set  = 3.1415926f;
	motor[MotorRoll1].ctrl.pos_set  = 6.283f;
	// motor[MotorRoll1].ctrl.tor_set  = 0.0f;
	// motor[MotorRoll1].ctrl.cur_set  = 0.0f;
	// motor[MotorRoll1].ctrl.kp_set	  = 0.0f;
	// motor[MotorRoll1].ctrl.kd_set	  = 0.0f;
	motor[MotorRoll1].tmp.PMAX	  = 3.14f;
	motor[MotorRoll1].tmp.VMAX	  = 30.0f;
	motor[MotorRoll1].tmp.TMAX	  = 10.0f;
    
    //MotorPitch3的电机信息
//	motor[MotorPitch3].id			  = 0x05;
//	motor[MotorPitch3].mst_id		  = 0x55; 
//	motor[MotorPitch3].tmp.read_flag = 1;
//	motor[MotorPitch3].ctrl.mode	  =mit_mode;
//	motor[MotorPitch3].ctrl.vel_set  = 0.0f;
//	motor[MotorPitch3].ctrl.pos_set  = 0.0f;
//	motor[MotorPitch3].ctrl.tor_set  = 0.0f;
//	motor[MotorPitch3].ctrl.cur_set  = 0.0f;
//	motor[MotorPitch3].ctrl.kp_set	  = 0.0f;
//	motor[MotorPitch3].ctrl.kd_set	  = 0.0f;
//	motor[MotorPitch3].tmp.PMAX	  = 3.14f;
//	motor[MotorPitch3].tmp.VMAX	  = 30.0f;
//	motor[MotorPitch3].tmp.TMAX	  = 10.0f;

	// 设置MotorRoll2的电机信息
//	motor[MotorRoll2].id			  = 0x06;
//	motor[MotorRoll2].mst_id		  = 0x66; 
//	motor[MotorRoll2].tmp.read_flag = 1;
//	motor[MotorRoll2].ctrl.mode	  =mit_mode;
//	motor[MotorRoll2].ctrl.vel_set  = 0.0f;
//	motor[MotorRoll2].ctrl.pos_set  = 0.0f;
//	motor[MotorRoll2].ctrl.tor_set  = 0.0f;
//	motor[MotorRoll2].ctrl.cur_set  = 0.0f;
//	motor[MotorRoll2].ctrl.kp_set	  = 0.0f;
//	motor[MotorRoll2].ctrl.kd_set	  = 0.0f;
//	motor[MotorRoll2].tmp.PMAX	  = PI;
//	motor[MotorRoll2].tmp.VMAX	  = 45.0f;
//	motor[MotorRoll2].tmp.TMAX	  = 10.0f;
	// 设置grip的电机信息
	motor[MotorGrip].id			  = 0x07;
	motor[MotorGrip].mst_id		  = 0x77; 
	motor[MotorGrip].tmp.read_flag = 1;
	motor[MotorGrip].ctrl.mode	  =mit_mode;
	motor[MotorGrip].ctrl.vel_set  = 0.0f;
	motor[MotorGrip].ctrl.pos_set  = 0.0f;
	motor[MotorGrip].ctrl.tor_set  = 0.0f;
	motor[MotorGrip].ctrl.cur_set  = 0.0f;
	motor[MotorGrip].ctrl.kp_set	  = 0.0f;
	motor[MotorGrip].ctrl.kd_set	  = 0.0f;
	motor[MotorGrip].tmp.PMAX	  = 3.14f;
	motor[MotorGrip].tmp.VMAX	  = 50.0f;
	motor[MotorGrip].tmp.TMAX	  = 5.0f;
}

/**
************************************************************************
* @brief:      	receive_motor_data: 接收电机返回的数据信息
* @param:      	motor_t：电机参数结构体
* @param:      	data：接收的数据
* @retval:     	void
* @details:    	逐次接收电机回传的参数信息
************************************************************************
**/
void receive_motor_data(motor_t *motor, uint8_t *data)
{
	if(motor->tmp.read_flag == 0)
		return ;
	
	float_type_u y;
	
	if(data[2] == 0x33)
	{
		uint16_t rid_value = data[3];
		y.b_val[0] = data[4];
		y.b_val[1] = data[5];
		y.b_val[2] = data[6];
		y.b_val[3] = data[7];
		
		switch (rid_value) 
		{
			case RID_UV_VALUE: motor->tmp.UV_Value = y.f_val; motor->tmp.read_flag =  2; break;
			case RID_KT_VALUE: motor->tmp.KT_Value = y.f_val; motor->tmp.read_flag =  3; break;
			case RID_OT_VALUE: motor->tmp.OT_Value = y.f_val; motor->tmp.read_flag =  4; break;
			case RID_OC_VALUE: motor->tmp.OC_Value = y.f_val; motor->tmp.read_flag =  5; break;
			case RID_ACC:      motor->tmp.ACC      = y.f_val; motor->tmp.read_flag =  6; break;
			case RID_DEC:      motor->tmp.DEC      = y.f_val; motor->tmp.read_flag =  7; break;
			case RID_MAX_SPD:  motor->tmp.MAX_SPD  = y.f_val; motor->tmp.read_flag =  8; break;
			case RID_MST_ID:   motor->tmp.MST_ID   = y.u_val; motor->tmp.read_flag =  9; break;
			case RID_ESC_ID:   motor->tmp.ESC_ID   = y.u_val; motor->tmp.read_flag = 10; break;
			case RID_TIMEOUT:  motor->tmp.TIMEOUT  = y.u_val; motor->tmp.read_flag = 11; break;
			case RID_CMODE:    motor->tmp.cmode    = y.u_val; motor->tmp.read_flag = 12; break;
			case RID_DAMP:     motor->tmp.Damp     = y.f_val; motor->tmp.read_flag = 13; break;
			case RID_INERTIA:  motor->tmp.Inertia  = y.f_val; motor->tmp.read_flag = 14; break;
			case RID_HW_VER:   motor->tmp.hw_ver   = y.u_val; motor->tmp.read_flag = 15; break;
			case RID_SW_VER:   motor->tmp.sw_ver   = y.u_val; motor->tmp.read_flag = 16; break;
			case RID_SN:       motor->tmp.SN       = y.u_val; motor->tmp.read_flag = 17; break;
			case RID_NPP:      motor->tmp.NPP      = y.u_val; motor->tmp.read_flag = 18; break;
			case RID_RS:       motor->tmp.Rs       = y.f_val; motor->tmp.read_flag = 19; break;
			case RID_LS:       motor->tmp.Ls       = y.f_val; motor->tmp.read_flag = 20; break;
			case RID_FLUX:     motor->tmp.Flux     = y.f_val; motor->tmp.read_flag = 21; break;
			case RID_GR:       motor->tmp.Gr       = y.f_val; motor->tmp.read_flag = 22; break;
			case RID_PMAX:     motor->tmp.PMAX     = y.f_val; motor->tmp.read_flag = 23; break;
			case RID_VMAX:     motor->tmp.VMAX     = y.f_val; motor->tmp.read_flag = 24; break;
			case RID_TMAX:     motor->tmp.TMAX     = y.f_val; motor->tmp.read_flag = 25; break;
			case RID_I_BW:     motor->tmp.I_BW     = y.f_val; motor->tmp.read_flag = 26; break;
			case RID_KP_ASR:   motor->tmp.KP_ASR   = y.f_val; motor->tmp.read_flag = 27; break;
			case RID_KI_ASR:   motor->tmp.KI_ASR   = y.f_val; motor->tmp.read_flag = 28; break;
			case RID_KP_APR:   motor->tmp.KP_APR   = y.f_val; motor->tmp.read_flag = 29; break;
			case RID_KI_APR:   motor->tmp.KI_APR   = y.f_val; motor->tmp.read_flag = 30; break;
			case RID_OV_VALUE: motor->tmp.OV_Value = y.f_val; motor->tmp.read_flag = 31; break;
			case RID_GREF:     motor->tmp.GREF     = y.f_val; motor->tmp.read_flag = 32; break;
			case RID_DETA:     motor->tmp.Deta     = y.f_val; motor->tmp.read_flag = 33; break;
			case RID_V_BW:     motor->tmp.V_BW     = y.f_val; motor->tmp.read_flag = 34; break;
			case RID_IQ_CL:    motor->tmp.IQ_cl    = y.f_val; motor->tmp.read_flag = 35; break;
			case RID_VL_CL:    motor->tmp.VL_cl    = y.f_val; motor->tmp.read_flag = 36; break;
			case RID_CAN_BR:   motor->tmp.can_br   = y.u_val; motor->tmp.read_flag = 37; break;
			case RID_SUB_VER:  motor->tmp.sub_ver  = y.u_val; motor->tmp.read_flag = 38; break;
			case RID_U_OFF:    motor->tmp.u_off    = y.f_val; motor->tmp.read_flag = 39; break;
			case RID_V_OFF:    motor->tmp.v_off    = y.f_val; motor->tmp.read_flag = 40; break;
			case RID_K1:       motor->tmp.k1       = y.f_val; motor->tmp.read_flag = 41; break;
			case RID_K2:       motor->tmp.k2       = y.f_val; motor->tmp.read_flag = 42; break;
			case RID_M_OFF:    motor->tmp.m_off    = y.f_val; motor->tmp.read_flag = 43; break;
			case RID_DIR:      motor->tmp.dir      = y.f_val; motor->tmp.read_flag = 44; break;
			case RID_P_M:      motor->tmp.p_m      = y.f_val; motor->tmp.read_flag = 45; break;
			case RID_X_OUT:    motor->tmp.x_out    = y.f_val; motor->tmp.read_flag = 0 ; break;
		}
	}
}

/**
 * @brief 按照已设定好的参数发送电机控制命令
 * @param  void
 */
void MotorCtrlSend(void) 
{
	dm_motor_ctrl_send(&hfdcan1, &motor[MotorYaw]);
	dm_motor_ctrl_send(&hfdcan1, &motor[MotorPitch1]);
	osDelay(2);
	dm_motor_ctrl_send(&hfdcan1, &motor[MotorPitch2]);
	dm_motor_ctrl_send(&hfdcan2, &motor[MotorRoll1]);
    
//  dm_motor_ctrl_send(&hfdcan2, &motor[MotorPitch3]);
//	dm_motor_ctrl_send(&hfdcan2, &motor[MotorRoll2]);
    osDelay(2);
	dm_motor_ctrl_send(&hfdcan2, &motor[MotorGrip]);
}

/**
 * @brief 发送电机使能
 * @param  void
 */
void MotorEnableSend(void) 
{
	dm_motor_enable(&hfdcan1, &motor[MotorYaw]);
	osDelay(2);
	dm_motor_enable(&hfdcan1, &motor[MotorPitch1]);
	osDelay(2);
	dm_motor_enable(&hfdcan1, &motor[MotorPitch2]);
	osDelay(2);
	dm_motor_enable(&hfdcan2, &motor[MotorRoll1]);
	osDelay(2);
//  dm_motor_enable(&hfdcan2, &motor[MotorPitch3]);
//	osDelay(2);
//	dm_motor_enable(&hfdcan2, &motor[MotorRoll2]);
//	osDelay(2);
	dm_motor_enable(&hfdcan2, &motor[MotorGrip]);
}

/**
 * @brief 发送电机使能
 * @param  void
 */
void MotorDisableSend(void)
{
	dm_motor_disable(&hfdcan1, &motor[MotorYaw]);
	dm_motor_disable(&hfdcan1, &motor[MotorPitch1]);
    osDelay(2);
	dm_motor_disable(&hfdcan1, &motor[MotorPitch2]);
	dm_motor_disable(&hfdcan2, &motor[MotorRoll1]);
    
//    dm_motor_disable(&hfdcan2, &motor[MotorPitch3]);
//	dm_motor_disable(&hfdcan2, &motor[MotorRoll2]);
    osDelay(2);
	dm_motor_disable(&hfdcan2, &motor[MotorGrip]);
}


/**
 * @brief 获取电机编码器位置
 * @param motor 
 * @return 
 */
float MotorGetPosition(motor_t *motor) {
    return motor->para.pos;
}

/**
 * @brief 获取电机转速
 * @param motor 
 * @return 
 */
float MotorGetVelocity(motor_t *motor) {
    return motor->para.vel;
}

/**
 * @brief 获取电机扭矩
 * @param motor 
 * @return 
 */
float MotorGetTorque(motor_t *motor) {
    return motor->para.tor;
}

/**
 * @brief 获取电机位置映射范围
 * @param motor
 * @return
 */
float MotorGetPMax(motor_t *motor) {
    return motor->tmp.PMAX;
}

/**
 * @brief 获取电机转速映射范围
 * @param motor
 * @return
 */
float MotorGetVMax(motor_t *motor) {
    return motor->tmp.VMAX;
}

/**
 * @brief 设置电机位置
 * @param motor 
 * @param pos （弧度）
 */
void MotorSetPosition(motor_t *motor, float pos) {
    motor->ctrl.pos_set = pos;
}

/**
 * @brief 设置电机转速
 * @param motor 
 * @param vel 
 */
void MotorSetVelocity(motor_t *motor, float vel) {
    motor->ctrl.vel_set = vel;
}

// 角度转弧度
float deg_to_rad(float deg) {
	return deg * (3.1415926f / 180.0f);
}

// 弧度转角度
float rad_to_deg(float rad) {
	return rad * (180.0f / 3.1415926f);
}

int StatusFlag[num],StatusPreFlag[num]; //电机状态变量
void DMAMotorlive(motor_t *MotorData,uint8_t i)
{
    // 判断该时间段内是否接收过电机数据
    if(StatusFlag[i] == StatusPreFlag[i])
    {
        // 电机断开连接
        MotorData->status = Motor_DM_Status_DISABLE;
    }
    else
    {
        // 电机保持连接
        MotorData->status = Motor_DM_Status_ENABLE;
    }

    StatusPreFlag[i] = StatusFlag[i];

    if(MotorData->status == Motor_DM_Status_ENABLE)
    {
			if(MotorData->status !=1)
				dm_motor_clear_err(&hfdcan2,MotorData);
			
      	dm_motor_enable(&hfdcan2,MotorData);
    }
}
