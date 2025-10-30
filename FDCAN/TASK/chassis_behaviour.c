#include "chassis_task.h"
#include "chassis_behaviour.h"
#include "remote_control.h"
extern chassis_move_t chassis_move;
chassis_behaviour_e chassis_behaviour_mode = CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW;

/**
  * @brief          通过逻辑判断，赋值"chassis_behaviour_mode"成哪种模式
  * @param[in]      chassis_move_mode: 底盘数据
  * @retval         none
  */
void chassis_behaviour_mode_set(chassis_move_t *chassis_move_mode)
{
	static uint8_t halt = 0;
	static uint8_t flag=0;
    if (chassis_move_mode == NULL)
    {
        return;
    }
			chassis_move_mode->last_chassis_mode = chassis_move_mode->chassis_mode;
//		//跟随云台
//    if (chassis_move_mode->get_gimbal_data->rc_data.rc_sl==1)
//    {
//        chassis_behaviour_mode = CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW;
//    }
//		
		//键鼠操作
//		if(TOE_IS_ERR_RC && !TOE_IS_ERR_IMAGETRANSFER)
//		{
//			if(halt)
//				chassis_behaviour_mode = CHASSIS_ZERO_FORCE;
//			else
//			{
//				if(chassis_move.get_gimbal_data->rc_data.rc_key_v & KEY_PRESSED_OFFSET_F)
//					 chassis_behaviour_mode = CHASSIS_FLY;
//				else if(chassis_move.get_gimbal_data->rc_data.rc_key_v & KEY_PRESSED_OFFSET_Q)
//					 chassis_behaviour_mode = CHASSIS_ALONE;
//				else
//				{
//					if(flag == 1)
//						chassis_behaviour_mode = CHASSIS_TOP_FOLLOW_GIMBAL_YAW;
//					else if(flag == 0)
//						chassis_behaviour_mode = CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW;
//					
//					if(Key_ScanValue.Key_Value.E || Key_ScanValue.Key_Value.FN_1)//&& !Key_ScanValue.Key_Value_Last.E)
//					{
//						if(chassis_behaviour_mode == CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW)
//						{
//							chassis_behaviour_mode = CHASSIS_TOP_FOLLOW_GIMBAL_YAW;
//							flag = 1;
//						}
//						else if(chassis_behaviour_mode == CHASSIS_TOP_FOLLOW_GIMBAL_YAW)
//						{
//							chassis_behaviour_mode = CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW;
//							flag = 0;
//						}
//					}
//				}
//			}

//		}
//    else if ( !TOE_IS_ERR_RC && chassis_move_mode->get_gimbal_data->rc_data.rc_sl==1)
//    {
//				if(chassis_move.get_gimbal_data->rc_data.rc_key_v & KEY_PRESSED_OFFSET_F)
//					 chassis_behaviour_mode = CHASSIS_FLY; 
//				else
//				{
//					if(flag == 1)
//						chassis_behaviour_mode = CHASSIS_TOP_FOLLOW_GIMBAL_YAW;
//					else if(flag == 0)
//						chassis_behaviour_mode = CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW;
//					
//					if(Key_ScanValue.Key_Value.E )//&& !Key_ScanValue.Key_Value_Last.E)
//					{
//						if(chassis_behaviour_mode == CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW)
//						{
//							chassis_behaviour_mode = CHASSIS_TOP_FOLLOW_GIMBAL_YAW;
//							flag = 1;
//						}
//						else if(chassis_behaviour_mode == CHASSIS_TOP_FOLLOW_GIMBAL_YAW)
//						{
//							chassis_behaviour_mode = CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW;
//							flag = 0;
//						}
//					}
//				}
//	 }
//		//底盘无力
//    else if(chassis_move_mode->get_gimbal_data->rc_data.rc_sl==3)
//    {
//					chassis_behaviour_mode = CHASSIS_ZERO_FORCE;
//    }
//		//底盘小陀螺，不跟云台
//	else if(chassis_move_mode->get_gimbal_data->rc_data.rc_sl==2)
//    {
//        chassis_behaviour_mode = CHASSIS_TOP_FOLLOW_GIMBAL_YAW;
//    }
 
	    if(chassis_move_mode->chassis_RC->rc.s[0]==3)
          {
              chassis_behaviour_mode = CHASSIS_ZERO_FORCE;
          }
		else if(chassis_move_mode->chassis_RC->rc.s[0]==1)
          {
              chassis_behaviour_mode = CHASSIS_TOP_FOLLOW_GIMBAL_YAW;
          }
        else if(chassis_move_mode->chassis_RC->rc.s[0]==2)
          {
              chassis_behaviour_mode = CHASSIS_FLY;
          }
          else if(chassis_move_mode->chassis_RC->rc.s[0]==0)
          {
              chassis_behaviour_mode = CHASSIS_ALONE;
          }
          if(chassis_move_mode->chassis_RC->rc.s[1]==1)
          {
              chassis_behaviour_mode = CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW;
          }
		//底盘无力
    if (chassis_behaviour_mode == CHASSIS_ZERO_FORCE)
    {
        chassis_move_mode->chassis_mode = CHASSIS_VECTOR_ZERO_FORCE; 
    }
		//小陀螺不跟随云台
		else if(chassis_behaviour_mode == CHASSIS_TOP_FOLLOW_GIMBAL_YAW)
		{
			  chassis_move_mode->chassis_mode = CHASSIS_VECTOR_TOP_FOLLOW_GIMBAL_YAW;
		}
	//飞坡
    else if (chassis_behaviour_mode == CHASSIS_FLY)
    {
        chassis_move_mode->chassis_mode = CHASSIS_VECTOR_FLY; 
    }
		//跟随云台
		else if(chassis_behaviour_mode == CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW)
		{
			chassis_move_mode->chassis_mode = CHASSIS_VECTOR_DIRECTION_FOLLOW_GIMBAL_YAW; 
		}
		else if(chassis_behaviour_mode == CHASSIS_ALONE)
		{
			chassis_move_mode->chassis_mode = CHASSIS_VECTOR_ALONE; 
		}
		
}

/**
  * @brief          根据遥控器通道值，计算纵向和横移速度               
  * @param[out]     vx_set: 纵向速度指针
  * @param[out]     vy_set: 横向速度指针
  * @param[out]     chassis_move_rc_to_vector: "chassis_move" 变量指针
  * @retval         none
  */
void chassis_rc_to_control_vector(float *vx_set, float *vy_set, float *wz_set, chassis_move_t *chassis_move_rc_to_vector)
{
	int16_t vx_channel=0, vy_channel=0, wz_channel=0;
    float rc_vx=0, rc_vy=0,rc_wz=0;
	float key_vx=0,key_vy=0;
	float final_vx=0,final_vy=0,final_wz=0;
	
  //死区限制，因为遥控器可能存在差异 摇杆在中间，其值不为0
  rc_deadband_limit(chassis_move_rc_to_vector->chassis_RC->rc.ch[CHASSIS_X_CHANNEL], vx_channel, CHASSIS_RC_DEADLINE);
  rc_deadband_limit(chassis_move_rc_to_vector->chassis_RC->rc.ch[CHASSIS_Y_CHANNEL], vy_channel, CHASSIS_RC_DEADLINE);
  rc_deadband_limit(chassis_move_rc_to_vector->chassis_RC->rc.ch[CHASSIS_W_CHANNEL], wz_channel, CHASSIS_RC_DEADLINE);
//  rc_deadband_limit(chassis_move_rc_to_vector->get_gimbal_data->rc_data.vx_set, vx_channel, CHASSIS_RC_DEADLINE);
//  rc_deadband_limit(chassis_move_rc_to_vector->get_gimbal_data->rc_data.vy_set, vy_channel, CHASSIS_RC_DEADLINE);
//  rc_deadband_limit(chassis_move_rc_to_vector->get_gimbal_data->rc_data.wz_set, wz_channel, CHASSIS_RC_DEADLINE);

	  rc_vx = vx_channel * CHASSIS_VX_RC_SEN;
      rc_vy = -vy_channel * CHASSIS_VY_RC_SEN;
	  rc_wz = wz_channel * CHASSIS_WZ_RC_SEN;

    //键盘控制
//    if (chassis_move_rc_to_vector->get_gimbal_data->rc_data.rc_key_v & KEY_PRESSED_OFFSET_D)
//    {
//        key_vx = -MAX_SPEED;
//    }
//    else if (chassis_move_rc_to_vector->get_gimbal_data->rc_data.rc_key_v  & KEY_PRESSED_OFFSET_A)
//    {
//        key_vx = MAX_SPEED;
//    }

//    if (chassis_move_rc_to_vector->get_gimbal_data->rc_data.rc_key_v  & KEY_PRESSED_OFFSET_S)
//    {
//        key_vy = -MAX_SPEED;
//    }
//    else if (chassis_move_rc_to_vector->get_gimbal_data->rc_data.rc_key_v  & KEY_PRESSED_OFFSET_W)
//    {
//        key_vy =MAX_SPEED;
//    }
	
	final_vx = key_vx+rc_vx;
	final_vy = key_vy+rc_vy;
	final_wz = rc_wz;		
		
	final_wz = fp32_constrain(final_wz, chassis_move_rc_to_vector->wz_min_speed, chassis_move_rc_to_vector->wz_max_speed);
	final_vx = fp32_constrain(final_vx, chassis_move_rc_to_vector->vx_min_speed, chassis_move_rc_to_vector->vx_max_speed);	
	final_vy = fp32_constrain(final_vy, chassis_move_rc_to_vector->vy_min_speed, chassis_move_rc_to_vector->vy_max_speed);	
		
	//一阶低通滤波代替斜波作为底盘速度输入
  first_order_filter_cali(&chassis_move_rc_to_vector->chassis_cmd_slow_set_vx, final_vx);
  first_order_filter_cali(&chassis_move_rc_to_vector->chassis_cmd_slow_set_vy, final_vy);
  first_order_filter_cali(&chassis_move_rc_to_vector->chassis_cmd_slow_set_wz, final_wz);
	
  if (final_vx < CHASSIS_RC_DEADLINE * CHASSIS_VX_RC_SEN && final_vx > -CHASSIS_RC_DEADLINE * CHASSIS_VX_RC_SEN)
  {
      chassis_move_rc_to_vector->chassis_cmd_slow_set_vx.out = 0.0f;
  }

  if (final_vy < CHASSIS_RC_DEADLINE * CHASSIS_VY_RC_SEN && final_vy > -CHASSIS_RC_DEADLINE * CHASSIS_VY_RC_SEN)
  {
      chassis_move_rc_to_vector->chassis_cmd_slow_set_vy.out = 0.0f;
  }
  if (final_wz < CHASSIS_RC_DEADLINE * CHASSIS_WZ_RC_SEN && final_wz > -CHASSIS_RC_DEADLINE * CHASSIS_WZ_RC_SEN)
  {
      chassis_move_rc_to_vector->chassis_cmd_slow_set_wz.out = 0.0f;
  }    
	
	*vx_set = chassis_move_rc_to_vector->chassis_cmd_slow_set_vx.out;
    *vy_set = chassis_move_rc_to_vector->chassis_cmd_slow_set_vy.out;
	*wz_set = chassis_move_rc_to_vector->chassis_cmd_slow_set_wz.out;

}


/**
  * @brief          设置控制量.根据不同底盘控制模式，三个参数会控制不同运动.在这个函数里面，会调用不同的控制函数.
  * @param[out]     vx_set, 通常控制纵向移动.
  * @param[out]     vy_set, 通常控制横向移动.
  * @param[out]     wz_set, 通常控制旋转运动.
  * @param[in]      chassis_move_rc_to_vector,  包括底盘所有信息.
  * @retval         none
  */

void chassis_behaviour_control_set(float *vx_set, float *vy_set, float *wz_set, chassis_move_t *chassis_move_rc_to_vector)
{
    if (vx_set == NULL || vy_set == NULL || wz_set == NULL || chassis_move_rc_to_vector == NULL)
    {
        return;
    }
      chassis_rc_to_control_vector(vx_set, vy_set, wz_set, chassis_move_rc_to_vector);
}




