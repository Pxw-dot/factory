#include "communicate_task.h"
#include "FDCAN_user.h"
#include "cmsis_os.h"
#include "BMI088driver.h"
#include "ins_task.h"

gimbal_data_t gimbal_data;
uint8_t RotateGrade;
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
    
    
    
    while(1)
    {
        osDelay(1);
    }
}


