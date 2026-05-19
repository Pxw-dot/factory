#include "action_task.h"
#include "action_group.h"
#include "DecideTask.h"

extern decide_move_t decide_move;


void ActionTask_F(void const * argument)
{
    while(1)
    {
        if(decide_move.decide_mode == DECIDE_ACTION)
        {
           action_fun();
        }
        osDelay(1);
    }
}


