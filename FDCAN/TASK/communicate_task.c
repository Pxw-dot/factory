#include "communicate_task.h"
#include "FDCAN_user.h"
#include "cmsis_os.h"
#include "BMI088driver.h"
#include "ins_task.h"

gimbal_data_t gimbal_data;
uint8_t RotateGrade;
extern uint8_t Init_Flag;
extern FDCAN_TxFrame_TypeDef DMBordTxFrame;
extern bmi088_real_data_t bmi088_real_data;


const gimbal_data_t * get_gimbal_data_point(void)
{
	return &gimbal_data;
}


const rc_data_t * get_gimbal_rc_data_point(void)
{
	return &gimbal_data.rc_data;
}

void communicate_task(void const * argument)
{
    double wz;
    int16_t Wz;
    osDelay(100);
    fdcan3_filter_init();
    
    while(1)
    {
        if(Init_Flag)
        {
            TwoBoard_communicate(&DMBordTxFrame,CAN_TWO_BOARD_COMMUNICATE,0,0,Init_Flag,0,0,0,0,0);
            osDelay(100);
        }
        else
        {
            wz=bmi088_real_data.gyro[INS_GYRO_X_ADDRESS_OFFSET]*100.00f;
            Wz=(int16_t)wz;
            TwoBoard_communicate(&DMBordTxFrame,CAN_TWO_BOARD_COMMUNICATE,Wz>>8,Wz,Init_Flag,0,0,0,0,0);//数据类型可能有问题，还没试
            osDelay(1);
        }
    }
}


