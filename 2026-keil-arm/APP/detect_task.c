/**
  ****************************(C) COPYRIGHT 2019 IronSprit***********************
  * @file       detect_task.c/h
  * @brief      设备离线判断任务
  * @history
  *  Version    Date            Author          linyu.wang
  *  V1.0.0     4-28-2019       status          完成
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 IronSprit************************
*/

#include "detect_task.h"

#include "bsp_fdcan.h"
#include "uart_bsp.h"

#include "FreeRTOSConfig.h"
#include "FreeRTOS.h"
#include "task.h"

/*------------------------------------------------------*/
/*                     定义监控设备结构体               */
/*------------------------------------------------------*/
 error_t errorList[errorListLength + 1];

/*------------------------------------------------------*/
/*                        静态函数声明                  */
/*------------------------------------------------------*/

static void DetectInit(uint32_t time); // 初始化错误列表

/*------------------------------------------------------*/
/*                        掉线判断任务                  */
/*------------------------------------------------------*/

void DetectTask_F(void *pvParameters)
{
	static uint32_t systemTime;
	systemTime = xTaskGetTickCount();

	// 初始化
	DetectInit(systemTime);

	// 空闲一段时间
	vTaskDelay(DETECT_TASK_INIT_TIME);

	while (1)
	{
		systemTime = xTaskGetTickCount();

		for (int i = 0; i < errorListLength; i++)
		{
			// 未使能，跳过设备监测
			if (errorList[i].enable == 0)
			{
				continue;
			}

			// 刚上线排除
			else if (systemTime - errorList[i].worktime < errorList[i].setOnlineTime)
			{
				errorList[i].isLost = 0;
			}

			// 超时掉线
			else if (systemTime - errorList[i].newTime > errorList[i].setOfflineTime)
			{
				if (errorList[i].isLost == 0)
				{
					// 记录错误以及掉线时间
					errorList[i].isLost = 1;
					errorList[i].Losttime = systemTime;
				}
			}
			// 正常工作
			else
			{
				errorList[i].isLost = 0;
				// 计算频率
				if (errorList[i].newTime > errorList[i].lastTime)
				{
					errorList[i].frequency = configTICK_RATE_HZ / (fp32)(errorList[i].newTime - errorList[i].lastTime);
				}
			}
		}

		// 任务延时
		vTaskDelay(DETECT_CONTROL_TIME);
	}
}

/// @brief 设备接收数据钩子函数
/// @param toe
void DetectHook(uint8_t toe)
{
	errorList[toe].lastTime = errorList[toe].newTime;
	errorList[toe].newTime = xTaskGetTickCount();

	// 更新丢失情况
	if (errorList[toe].isLost)
	{
		errorList[toe].isLost = 0;
		errorList[toe].worktime = errorList[toe].newTime;
	}
}

/// @brief 返回对应的设备是否丢失
/// @param err
/// @return
bool_t toe_is_error(uint8_t err)
{
	return (errorList[err].isLost == 1);
}

/// @brief 离线检测初始化
/// @param time
static void DetectInit(uint32_t time)
{
	// 离线时间阈值 ，上线时间阈值，优先级，使能状态
	uint16_t setItem[errorListLength][4] =
		{
			{30, 40, 15, 1},	// DBUS
			{10, 10, 14, 1},	// Yaw
			{10, 10, 13, 1},	// Pitch1
            {10, 10, 12, 1},	// Pitch2
            {10, 10, 11, 1},	// Roll1
            {10, 10, 4, 1},	// Pitch3
            {10, 10, 6, 1},		// Roll2
			{10, 10, 12, 1},	// grip

			{30, 40, 15, 1},		// REFEREE_TOE
			{30, 40, 15, 1},		// MAPPINGTOE
		};

	for (uint8_t i = 0; i < errorListLength; i++)
	{
		errorList[i].setOfflineTime = setItem[i][0];
		errorList[i].setOnlineTime = setItem[i][1];
		errorList[i].Priority = setItem[i][2];
		errorList[i].enable = setItem[i][3];

		errorList[i].isLost = 1;
		errorList[i].frequency = 0.0f;
		errorList[i].newTime = time;
		errorList[i].lastTime = time;
		errorList[i].Losttime = time;
		errorList[i].worktime = time;
	}
}
