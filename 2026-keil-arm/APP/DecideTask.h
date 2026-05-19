#ifndef _DECIDETASK_H_
#define _DECIDETASK_H_

#include "FreeRTOS.h"
#include "main.h"
#include "cmsis_os.h"
#include "uart_bsp.h"
#include "ArmBehavior.h"
#include "detect_task.h"
//#include "CustomControler.h"

typedef enum
{
    DECIDE_INIT = 1,
    DECIDE_RELAX,
    DECIDE_RC,
    DECIDE_DISIBLE,
    DECIDE_CUSTOMER,
    DECIDE_ACTION
} decide_mode_e; // 决策模式

typedef enum
{
    INIT_ACTION = 1,
    NORMAL_ACTION,	 //正常操作
} action_mode_e; //大类任务行为

typedef struct
{
	uint8_t mouse_lpress_flag;
	uint8_t mouse_rpress_flag;
	uint16_t key_borad_press_flag;
} key_flag_pack_t;

typedef struct
{
    const RC_ctrl_t *RC_Data;
    Motor_Parameters *Arm_Data;
    decide_mode_e decide_mode;
    decide_mode_e decide_mode_last;

    action_mode_e action_mode;
    action_mode_e action_mode_last;

    key_flag_pack_t key_flag_pack;
} decide_move_t;






#endif
