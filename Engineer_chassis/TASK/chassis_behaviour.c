#include "chassis_task.h"
#include "chassis_behaviour.h"
#include "remote_control.h"
extern chassis_move_t chassis_move;
chassis_behaviour_e chassis_behaviour_mode = CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW;
extern int16_t VX_R,VY_R,WZ_R,MoDe_R;
/**
  * @brief          通过逻辑判断，赋值"chassis_behaviour_mode"成哪种模式
  * @param[in]      chassis_move_mode: 底盘数据
  * @retval         none
  */
void chassis_behaviour_mode_set(chassis_move_t *chassis_move_mode)
{
    if (chassis_move_mode == NULL)
    {
        return;
    }
	chassis_move_mode->last_chassis_mode = chassis_move_mode->chassis_mode;
		
    if(MoDe_R==1)
    {
       chassis_behaviour_mode = CHASSIS_ZERO_FORCE;
    }
    else if(MoDe_R==2)//左下，以云台方向为正向行进
    {
       chassis_behaviour_mode = CHASSIS_TOP_FOLLOW_GIMBAL_YAW;
    }
    if (chassis_behaviour_mode == CHASSIS_ZERO_FORCE)
    {
        chassis_move_mode->chassis_mode = CHASSIS_VECTOR_ZERO_FORCE;
    }
		//跟随云台
	else if(chassis_behaviour_mode == CHASSIS_DIRECTION_FOLLOW_GIMBAL_YAW)
    {
	    chassis_move_mode->chassis_mode = CHASSIS_VECTOR_DIRECTION_FOLLOW_GIMBAL_YAW; 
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
  rc_deadband_limit(VX_R, vx_channel, CHASSIS_RC_DEADLINE);
  rc_deadband_limit(VY_R, vy_channel, CHASSIS_RC_DEADLINE);
  rc_deadband_limit(WZ_R, wz_channel, CHASSIS_RC_DEADLINE);

	  rc_vx = vx_channel * CHASSIS_VX_RC_SEN;
      rc_vy = -vy_channel * CHASSIS_VY_RC_SEN;
	  rc_wz = wz_channel * CHASSIS_WZ_RC_SEN;
	
	final_vx = key_vx+rc_vx;
	final_vy = key_vy+rc_vy;
	final_wz = rc_wz;		
		
	final_wz = fp32_constrain(final_wz, chassis_move_rc_to_vector->wz_min_speed, chassis_move_rc_to_vector->wz_max_speed);
	final_vx = fp32_constrain(final_vx, chassis_move_rc_to_vector->vx_min_speed, chassis_move_rc_to_vector->vx_max_speed);	
	final_vy = fp32_constrain(final_vy, chassis_move_rc_to_vector->vy_min_speed, chassis_move_rc_to_vector->vy_max_speed);	
		
	//S型加减速滤波代替一阶低通：限制加速度与加加速度，实现缓加缓减
	//摇杆回中(target=0)时由滤波器内部平顺刹停并精确归零，无需再硬置零
  s_curve_filter_calc(&chassis_move_rc_to_vector->chassis_cmd_slow_set_vx, final_vx);
  s_curve_filter_calc(&chassis_move_rc_to_vector->chassis_cmd_slow_set_vy, final_vy);
  s_curve_filter_calc(&chassis_move_rc_to_vector->chassis_cmd_slow_set_wz, final_wz);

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




