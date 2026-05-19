#include "DecideTask.h"

decide_move_t decide_move;
uint8_t arm_flag=1;
uint8_t arm_mg_flag=1,flag=1;
extern uint8_t action_flag;
extern int16_t Mode;
//函数声明区
void DecideTask_init(void);
static void decide_update(decide_move_t *decide_move_update);
static void decide_mode_set(decide_move_t *decide_move_mode_set);

void DecideTask_F(void const * argument)
{
    DecideTask_init();
    while(1)
    {
        decide_update(&decide_move);
        decide_mode_set(&decide_move);
        osDelay(1);
    }
}

void DecideTask_init(void)
{
    decide_move.RC_Data = get_remote_control_point();   //关联遥控器
    decide_move.Arm_Data = get_Robot_Arm_Datas_Point(); //关联电机数据结构体
    decide_move.decide_mode = DECIDE_INIT;
    //decide_move.action_mode = INIT_ACTION;
    decide_move.action_mode = NORMAL_ACTION;
}

//键盘消抖？好像是这个作用来着
static void decide_update(decide_move_t *decide_move_update)
{
	if (decide_move_update->RC_Data->mouse.press_l == 0)
	{
		decide_move_update->key_flag_pack.mouse_lpress_flag = 0;
	}
	if (decide_move_update->RC_Data->mouse.press_r == 0)
	{
		decide_move_update->key_flag_pack.mouse_rpress_flag = 0;
	}
	if (decide_move_update->RC_Data->key.v != decide_move_update->key_flag_pack.key_borad_press_flag) // 位运算键盘抬起识别
	{
		decide_move_update->key_flag_pack.key_borad_press_flag &= decide_move_update->RC_Data->key.v;
	}
}


//遥控器控制行为
static void decide_mode_set(decide_move_t *decide_move_mode_set)
{
    if(toe_is_error(DBUSTOE))
    {
        decide_move_mode_set->decide_mode = DECIDE_DISIBLE; // 遥控器掉线，进入放松模式
    }
    else
    {
        if(decide_move_mode_set->action_mode != INIT_ACTION)
        {
            if(switch_is_up(decide_move_mode_set->RC_Data->rc.s[SWITCH_LEFT]))//左上
            {
                flag=1;
                if(switch_is_up(decide_move_mode_set->RC_Data->rc.s[SWITCH_RIGHT]))//右上
                {
                    decide_move_mode_set->decide_mode = DECIDE_RELAX;    // 放松模式
                    //decide_move_mode_set->decide_mode = DECIDE_RC;   //正常遥控器控制
                    //arm_flag=1;//大臂
                    Mode=0;
                }
                else if(switch_is_mid(decide_move_mode_set->RC_Data->rc.s[SWITCH_RIGHT]))//右中
                {
                    //decide_move_mode_set->decide_mode = DECIDE_RC;   //正常遥控器控制
                    //arm_flag=2;//小臂
                    decide_move_mode_set->decide_mode = DECIDE_RELAX;//放松模式
                    
                    Mode=1;
                }
                else if(switch_is_down(decide_move_mode_set->RC_Data->rc.s[SWITCH_RIGHT]))//右下
                {
//                    decide_move_mode_set->decide_mode = DECIDE_KEY; // 键盘控制
                    //decide_move_mode_set->decide_mode = DECIDE_RC;  //正常遥控器控制
                    //arm_flag=2;//小臂
                    decide_move_mode_set->decide_mode = DECIDE_RELAX;//放松模式
                    
                    Mode=2;
                }
            }
            else if(switch_is_mid(decide_move_mode_set->RC_Data->rc.s[SWITCH_LEFT]))//左中
            {
                flag=1;
                if(switch_is_up(decide_move_mode_set->RC_Data->rc.s[SWITCH_RIGHT]))//右上
                {
                    decide_move_mode_set->decide_mode = DECIDE_RELAX;    // 放松模式
                    Mode=0;
                }
                else if(switch_is_mid(decide_move_mode_set->RC_Data->rc.s[SWITCH_RIGHT]))//右中
                {
//                    decide_move_mode_set->decide_mode = DECIDE_ACTION;    // 动作组
                    decide_move_mode_set->decide_mode = DECIDE_RELAX;    // 放松模式
                    Mode=1;
                }
                else if(switch_is_down(decide_move_mode_set->RC_Data->rc.s[SWITCH_RIGHT]))//右下
                {
                    decide_move_mode_set->decide_mode = DECIDE_RELAX;    // 放松模式
                   
                    Mode=2;
                }
            }
            else if(switch_is_down(decide_move_mode_set->RC_Data->rc.s[SWITCH_LEFT]))//左下
            {
                if(switch_is_up(decide_move_mode_set->RC_Data->rc.s[SWITCH_RIGHT]))//右上
                {
//                    decide_move_mode_set->decide_mode = DECIDE_RC;   //正常遥控器控制
                    decide_move_mode_set->decide_mode = DECIDE_RELAX;  // 放松模式
//                    arm_flag=2;//小臂
                    Mode=0;
                    flag=1;
                }
                else if(switch_is_mid(decide_move_mode_set->RC_Data->rc.s[SWITCH_RIGHT]))//右中
                {
//                    decide_move_mode_set->decide_mode = DECIDE_RC;   // 正常遥控器控制
                    decide_move_mode_set->decide_mode = DECIDE_CUSTOMER;//自定义
//                    arm_flag=1;//大臂
                    Mode=1;
                    flag=1;
                }
                else if(switch_is_down(decide_move_mode_set->RC_Data->rc.s[SWITCH_RIGHT]))//右下
                {
                    if(flag)
                    {
                        arm_mg_flag=(arm_mg_flag+1)%3;
                        action_flag=0;
                        flag=0;
                    }
                }
            }
        }
    }
}



static void decide_control_set(decide_move_t *decide_move_mode_set)
{
    switch(decide_move_mode_set->decide_mode)
    {
        case DECIDE_RELAX:
            //进入放松模式
            break;
        case DECIDE_RC:
            //遥控器控制
            break;
        
        default:
            break;
    }
}

//遥控器控制机械臂
void Decide_RC_Control(decide_move_t *decide_move_rc_control)
{
    
}
