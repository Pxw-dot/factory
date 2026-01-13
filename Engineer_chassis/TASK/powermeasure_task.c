#include "iic_power.h"
#include "struct_typedef.h"
#include "cmsis_os.h"
#include "powermeasure_task.h"


void PowerMeasure_Task(void const * argument)
{
    osDelay(50);
    power_read_init();
    while(1)
    {
        power_read();//¶Á¹¦ÂÊ
        osDelay(1);
    }
}
