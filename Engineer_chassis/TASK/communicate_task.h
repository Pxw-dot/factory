#ifndef COMMUNICATE_TASK_H
#define COMMUNICATE_TASK_H

#include "struct_typedef.h"

typedef struct
{
	fp32 vx_set;
	fp32 vy_set;
	fp32 wz_set;
	uint8_t rc_sl;
	uint8_t rc_sr;
	uint16_t rc_key_v;
	uint16_t rc_key_v_last;
}rc_data_t;



typedef enum
{
	Rc,
	ImageTransfer
}ControlMode_e;


typedef enum
{
	BLUE = 0,
	RED	 = 1
}EnemyColor_e;

typedef struct
{
	int16_t gimbal_mode;
	rc_data_t rc_data;
	uint8_t rc_err;
	uint8_t FireFlag;
	uint8_t FricState;
	uint8_t GimbalInit;
	ControlMode_e ControlMode;
	uint8_t Toe_is_errRc;
	uint8_t Toe_is_errImageTransfer;
	EnemyColor_e EnemyColor;
	uint16_t ImghandleKey ;
	uint8_t IS_AIMBOT;
}gimbal_data_t;
const gimbal_data_t * get_gimbal_data_point(void);
const rc_data_t * get_gimbal_rc_data_point(void);

#endif
