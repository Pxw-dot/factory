/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId DecideTaskHandle;
osThreadId ArmTaskHandle;
osThreadId DetectTaskHandle;
osThreadId CustomControlerHandle;
osThreadId CommunicateTaskHandle;
osThreadId ActionTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void DecideTask_F(void const * argument);
void ArmTask_F(void const * argument);
void DetectTask_F(void const * argument);
void CustomControlerTask_F(void const * argument);
void CommunicateTask_F(void const * argument);
void ActionTask_F(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of DecideTask */
  osThreadDef(DecideTask, DecideTask_F, osPriorityAboveNormal, 0, 128);
  DecideTaskHandle = osThreadCreate(osThread(DecideTask), NULL);

  /* definition and creation of ArmTask */
  osThreadDef(ArmTask, ArmTask_F, osPriorityNormal, 0, 512);
  ArmTaskHandle = osThreadCreate(osThread(ArmTask), NULL);

  /* definition and creation of DetectTask */
  osThreadDef(DetectTask, DetectTask_F, osPriorityNormal, 0, 128);
  DetectTaskHandle = osThreadCreate(osThread(DetectTask), NULL);

  /* definition and creation of CustomControler */
  osThreadDef(CustomControler, CustomControlerTask_F, osPriorityNormal, 0, 128);
  CustomControlerHandle = osThreadCreate(osThread(CustomControler), NULL);

  /* definition and creation of CommunicateTask */
  osThreadDef(CommunicateTask, CommunicateTask_F, osPriorityHigh, 0, 128);
  CommunicateTaskHandle = osThreadCreate(osThread(CommunicateTask), NULL);

  /* definition and creation of ActionTask */
  osThreadDef(ActionTask, ActionTask_F, osPriorityNormal, 0, 128);
  ActionTaskHandle = osThreadCreate(osThread(ActionTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */

	/* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_DecideTask_F */
/**
  * @brief  Function implementing the DecideTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_DecideTask_F */
__weak void DecideTask_F(void const * argument)
{
  /* USER CODE BEGIN DecideTask_F */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END DecideTask_F */
}

/* USER CODE BEGIN Header_ArmTask_F */
/**
* @brief Function implementing the ArmTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ArmTask_F */
__weak void ArmTask_F(void const * argument)
{
  /* USER CODE BEGIN ArmTask_F */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END ArmTask_F */
}

/* USER CODE BEGIN Header_DetectTask_F */
/**
* @brief Function implementing the DetectTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_DetectTask_F */
__weak void DetectTask_F(void const * argument)
{
  /* USER CODE BEGIN DetectTask_F */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END DetectTask_F */
}

/* USER CODE BEGIN Header_CustomControlerTask_F */
/**
* @brief Function implementing the CustomControler thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_CustomControlerTask_F */
__weak void CustomControlerTask_F(void const * argument)
{
  /* USER CODE BEGIN CustomControlerTask_F */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END CustomControlerTask_F */
}

/* USER CODE BEGIN Header_CommunicateTask_F */
/**
* @brief Function implementing the CommunicateTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_CommunicateTask_F */
__weak void CommunicateTask_F(void const * argument)
{
  /* USER CODE BEGIN CommunicateTask_F */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END CommunicateTask_F */
}

/* USER CODE BEGIN Header_ActionTask_F */
/**
* @brief Function implementing the ActionTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ActionTask_F */
__weak void ActionTask_F(void const * argument)
{
  /* USER CODE BEGIN ActionTask_F */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END ActionTask_F */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
