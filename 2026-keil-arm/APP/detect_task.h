#ifndef _DETECT_TASK_H_
#define _DETECT_TASK_H_

#include "main.h"
#include "struct_typedef.h"

#define DETECT_TASK_INIT_TIME    50
#define DETECT_CONTROL_TIME      2

//错误码以及对应设备顺序
enum errorList
{
    DBUSTOE = 0,

    JointMotorYawTOE,
    JointMotorPitch1TOE,
    JointMotorPitch2TOE,
    JointMotorRoll1TOE,
    JointMotorPitch3TOE,
    JointMotorRoll2TOE,
    JointMotorGripTOE,

    REFEREE_TOE, // 裁判系统（常规链路）
    MAPPINGTOE, // 图传链路

    errorListLength
};


typedef struct __attribute__((packed))
{
    uint32_t newTime;                   //最新记录时间
    uint32_t lastTime;                  //上次记录时间
    uint32_t Losttime;                  //掉线时间
    uint32_t worktime;                  //上线时间
    uint16_t setOfflineTime;            //设置离线时间阈值
    uint16_t setOnlineTime;             //设置上线时间阈值
    uint8_t enable : 1;                 //设备监测使能按钮
    uint8_t Priority : 4;               //设备优先级
    uint8_t isLost : 1;                 //设备掉线状态
    fp32 frequency;                     //设备更新频率
	
} error_t;


extern void   DetectTask_F(void *pvParameters);      //离线任务函数
extern bool_t toe_is_error(uint8_t err);           //返回对应的设备是否在线
extern void   DetectHook(uint8_t toe);             //离线钩子函数


#endif
