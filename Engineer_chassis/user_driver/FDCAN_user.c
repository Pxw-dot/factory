#include "fdcan.h"
#include "FDCAN_user.h"
#include "main.h"
#include "bsp_fdcan.h"
#include "detect_task.h"
#include "user_lib.h"

extern motor_t motor[num];
//FDCAN_RxHeaderTypeDef pRxHeader;
//uint8_t rx_data[8];

motor_measure_t motor_drive[4],motor_course[4],motor_yaw;//4个驱动电机，4个航向电机
int16_t VX_R=0,VY_R=0,WZ_R=0,MoDe_R=0;
MedianFilter filter_6020[4],filter_8009;

FDCAN_RxFrame_TypeDef FDCAN1_RxFrame;
FDCAN_RxFrame_TypeDef FDCAN2_RxFrame;
FDCAN_RxFrame_TypeDef FDCAN3_RxFrame;

FDCAN_TxFrame_TypeDef WheelTxFrame = {
  .hcan = &hfdcan1,
  .Header.IdType = FDCAN_STANDARD_ID,
  .Header.TxFrameType = FDCAN_DATA_FRAME,
  .Header.DataLength = 8,
  .Header.ErrorStateIndicator =  FDCAN_ESI_ACTIVE,
  .Header.BitRateSwitch = FDCAN_BRS_OFF,
  .Header.FDFormat =  FDCAN_CLASSIC_CAN,           
  .Header.TxEventFifoControl =  FDCAN_NO_TX_EVENTS,  
  .Header.MessageMarker = 0,
};
FDCAN_TxFrame_TypeDef DirectionTxFrame = {
  .hcan = &hfdcan2,
  .Header.IdType = FDCAN_STANDARD_ID,
  .Header.TxFrameType = FDCAN_DATA_FRAME,
  .Header.DataLength = 8,
  .Header.ErrorStateIndicator =  FDCAN_ESI_ACTIVE,
  .Header.BitRateSwitch = FDCAN_BRS_OFF,
  .Header.FDFormat =  FDCAN_CLASSIC_CAN,           
  .Header.TxEventFifoControl =  FDCAN_NO_TX_EVENTS,
  .Header.MessageMarker = 0,
};
FDCAN_TxFrame_TypeDef DMBordTxFrame = {
  .hcan = &hfdcan3,
  .Header.IdType = FDCAN_STANDARD_ID, 
  .Header.TxFrameType = FDCAN_DATA_FRAME,
  .Header.DataLength = 8,
  .Header.ErrorStateIndicator =  FDCAN_ESI_ACTIVE,
  .Header.BitRateSwitch = FDCAN_BRS_OFF,
  .Header.FDFormat =  FDCAN_CLASSIC_CAN,           
  .Header.TxEventFifoControl =  FDCAN_NO_TX_EVENTS,  
  .Header.MessageMarker = 0,
};

//motor.data read
#define get_motor_measure(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_speed_rpm = (ptr)->speed_rpm;                       \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
    }
void fdcan1_filter_init()
{
    FDCAN_FilterTypeDef FDCAN1_FilterConfig;

    FDCAN1_FilterConfig.IdType = FDCAN_STANDARD_ID; //过滤标准ID，经典CAN只有标准ID
    FDCAN1_FilterConfig.FilterIndex = 0; //过滤器编号，用几路CAN就依次类推0、1、2...
    FDCAN1_FilterConfig.FilterType = FDCAN_FILTER_MASK; //过滤器Mask模式 关乎到下面ID1、ID2的配置
    FDCAN1_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; //选择哪个FIFO区接收，根据你CubeMX的配置来，FIFO1就改成FDCAN_FILTER_TO_RXFIFO1
    FDCAN1_FilterConfig.FilterID1 = 0x000; //这个都行，只要ID2配置0x00000000就不会过滤掉任何ID
    FDCAN1_FilterConfig.FilterID2 = 0x000; //理由如上

    HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN1_FilterConfig); //将上述配置到CAN1
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE); //开启CAN1的全局过滤，就是开启过滤器
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0); //打开FIFO00区的新数据接收中断
    HAL_FDCAN_Start(&hfdcan1); //使能CAN1
}
void fdcan2_filter_init()
{
    FDCAN_FilterTypeDef FDCAN2_FilterConfig;

    FDCAN2_FilterConfig.IdType = FDCAN_STANDARD_ID; //过滤标准ID，经典CAN只有标准ID
    FDCAN2_FilterConfig.FilterIndex = 0; //过滤器编号，用几路CAN就依次类推0、1、2...
    FDCAN2_FilterConfig.FilterType = FDCAN_FILTER_MASK; //过滤器Mask模式 关乎到下面ID1、ID2的配置
    FDCAN2_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; //选择哪个FIFO区接收，根据你CubeMX的配置来，FIFO1就改成FDCAN_FILTER_TO_RXFIFO1
    FDCAN2_FilterConfig.FilterID1 = 0x000; //这个都行，只要ID2配置0x00000000就不会过滤掉任何ID
    FDCAN2_FilterConfig.FilterID2 = 0x000; //理由如上

    HAL_FDCAN_ConfigFilter(&hfdcan2, &FDCAN2_FilterConfig); //将上述配置到CAN2
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE); //开启CAN2的全局过滤，就是开启过滤器
    HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0); //打开FIFO0区的新数据接收中断
    HAL_FDCAN_Start(&hfdcan2); //使能CAN2
}
void fdcan3_filter_init()//在进行CAN双板通信时，两个板子要用一个电源供电，hfdcanx.Init.AutoRetransmission = ENABLE;
{
    FDCAN_FilterTypeDef FDCAN3_FilterConfig;

    FDCAN3_FilterConfig.IdType = FDCAN_STANDARD_ID; //过滤标准ID，经典CAN只有标准ID
    FDCAN3_FilterConfig.FilterIndex = 0; //过滤器编号，用几路CAN就依次类推0、1、2...
    FDCAN3_FilterConfig.FilterType = FDCAN_FILTER_MASK; //过滤器Mask模式 关乎到下面ID1、ID2的配置
    FDCAN3_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; //选择哪个FIFO区接收，根据你CubeMX的配置来，FIFO1就改成FDCAN_FILTER_TO_RXFIFO1
    FDCAN3_FilterConfig.FilterID1 = 0x000; //这个都行，只要ID2配置0x00000000就不会过滤掉任何ID
    FDCAN3_FilterConfig.FilterID2 = 0x000; //理由如上

    HAL_FDCAN_ConfigFilter(&hfdcan3, &FDCAN3_FilterConfig); //将上述配置到CAN3
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE); //开启CAN3的全局过滤，就是开启过滤器
    HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0); //打开FIFO00区的新数据接收中断
    HAL_FDCAN_Start(&hfdcan3); //使能CAN3
}

void DJ_Motor_Enable(FDCAN_TxFrame_TypeDef *TxFrame,uint32_t TxStdId,int16_t current1,int16_t current2,int16_t current3,int16_t current4)
{
	 TxFrame->Header.Identifier = TxStdId;//要自己赋值
  	 
	 TxFrame->Data[0] = current1>>8;
     TxFrame->Data[1] = current1;
 	 TxFrame->Data[2] = current2>>8;
	 TxFrame->Data[3] = current2;
	 TxFrame->Data[4] = current3>>8;
	 TxFrame->Data[5] = current3;
	 TxFrame->Data[6] = current4>>8;
	 TxFrame->Data[7] = current4;

  HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan,&TxFrame->Header,TxFrame->Data);
}

//一拖四模式，默认使能
void dm_current_set(FDCAN_TxFrame_TypeDef *TxFrame,uint32_t TxStdId, int16_t current1,int16_t current2,int16_t current3,int16_t current4)
{
	TxFrame->Header.Identifier = TxStdId;//要自己赋值
	
	TxFrame->Data[0] = current1;
	TxFrame->Data[1] = current1>>8;
	
	TxFrame->Data[2] = current2;
	TxFrame->Data[3] = current2>>8;
	
	TxFrame->Data[4] = current3;
	TxFrame->Data[5] = current3>>8;
	
	TxFrame->Data[6] = current4;
	TxFrame->Data[7] = current4>>8;
	
	HAL_FDCAN_AddMessageToTxFifoQ(TxFrame->hcan,&TxFrame->Header,TxFrame->Data);
}

void FDCAN1_RxFifo0RxHandler(uint32_t *StdId,uint8_t Data[8])
{
  
	switch (*StdId)
    {
        case CAN_3508_M1_ID://0x201
        {
            get_motor_measure(&motor_drive[0], Data);
            detect_hook(DRIVE_MOTOR1_TOE);
            break;
        }
        case CAN_3508_M2_ID://0x202
        {
            get_motor_measure(&motor_drive[1], Data);
            detect_hook(DRIVE_MOTOR2_TOE);
            break;
        }
        case CAN_3508_M3_ID://0x203
        {
            get_motor_measure(&motor_drive[2], Data);
            detect_hook(DRIVE_MOTOR3_TOE);
            break;
        }
        case CAN_3508_M4_ID://0x204
		{
            get_motor_measure(&motor_drive[3], Data);
            detect_hook(DRIVE_MOTOR4_TOE);
            break;
		}
        default:
        {
            break;
        }
    }
 }
void FDCAN2_RxFifo0RxHandler(uint32_t *StdId,uint8_t Data[8])
{
    switch (*StdId)
    {
        case CAN_6020_M1_ID://0x205
        {
            filter_6020[0].N++;
            if(filter_6020[0].N>=5)
            {filter_6020[0].N=5;}
            get_motor_measure(&motor_course[0], Data);
            motor_course[0].ecd=median_filter(&filter_6020[0],motor_course[0].ecd);
            detect_hook(COURSE_MOTOR1_TOE);
            break;
		}
        case CAN_6020_M2_ID://0x206
       	{
            filter_6020[1].N++;
            if(filter_6020[1].N>=5)
            {filter_6020[1].N=5;}
            get_motor_measure(&motor_course[1], Data);
            motor_course[1].ecd=median_filter(&filter_6020[1],motor_course[1].ecd);
            detect_hook(COURSE_MOTOR2_TOE);
            break;
		}
        case CAN_6020_M3_ID://0x207
       	{
            filter_6020[2].N++;
            if(filter_6020[2].N>=5)
            {filter_6020[2].N=5;}
            get_motor_measure(&motor_course[2], Data);
            motor_course[2].ecd=median_filter(&filter_6020[2],motor_course[2].ecd);
            detect_hook(COURSE_MOTOR3_TOE);
            break;
		}
        case CAN_6020_M4_ID://0x208
       	{
            filter_6020[3].N++;
            if(filter_6020[3].N>=5)
            {filter_6020[3].N=5;}
            get_motor_measure(&motor_course[3], Data);
            motor_course[3].ecd=median_filter(&filter_6020[3],motor_course[3].ecd);
            detect_hook(COURSE_MOTOR4_TOE);
            break;
		}
        case CAN_8009_ID://0x301
		{
            filter_8009.N++;
            if(filter_8009.N>=5)
            {filter_8009.N=5;}
            dm_motor_1_to_4_fbdata(&motor_yaw, Data);
            motor_yaw.ecd=median_filter(&filter_8009,motor_yaw.ecd);
			break;
		}
        default:
        {
            break;
        }
    }
//    for(uint8_t i=0;i<4;i++)
//    {   
//        float a=0.9f,b=0.9f;
//        motor_course[i].speed_rpm=a*motor_course[i].speed_rpm+(1-a)*motor_course[i].last_speed_rpm;
//        motor_course[i].ecd=b*motor_course[i].ecd+(1-b)*motor_course[i].last_ecd;
//    }
}
void FDCAN3_RxFifo0RxHandler(uint32_t *StdId,uint8_t Data[8])
{
    switch (*StdId)
    {
        case 0x666:
		{
            VX_R=(int16_t)(Data[0]<<8|Data[1]);
            VY_R=(int16_t)(Data[2]<<8|Data[3]);
            WZ_R=(int16_t)(Data[4]<<8|Data[5]);
            MoDe_R=Data[6];
			break;
		}
        default:
        {
            break;
        }
    }
}


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{ 
  if(hfdcan==&hfdcan1)
  {
	HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN1_RxFrame.Header, FDCAN1_RxFrame.Data);
	
  FDCAN1_RxFifo0RxHandler(&FDCAN1_RxFrame.Header.Identifier,FDCAN1_RxFrame.Data);
  }
  if(hfdcan==&hfdcan2)
  {
//      if(HAL_FDCAN_GetRxMessage(&hfdcan2,FDCAN_RX_FIFO0, &pRxHeader, rx_data)==HAL_OK)
//		 {
//			switch (pRxHeader.Identifier)
//			   {
//					case 0x11:
//					{
//						dm_motor_fbdata(&motor[MotorYaw], rx_data);
//						break;
//					}
//					case 0x22:
//					{
//						dm_motor_fbdata(&motor[MotorJ0], rx_data);
//						break;
//					}
//					case 0x33:
//					{
//						dm_motor_fbdata(&motor[MotorJ1], rx_data);
//						break;
//					}
//					case 0x44:
//					{
//						dm_motor_fbdata(&motor[MotorJ2], rx_data);
//						break;
//					}
//					default:
//					{
//						break;
//					}			
//		      }
//          }
    HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN2_RxFrame.Header, FDCAN2_RxFrame.Data);
	FDCAN2_RxFifo0RxHandler(&FDCAN2_RxFrame.Header.Identifier,FDCAN2_RxFrame.Data);
  }
  if(hfdcan==&hfdcan3)
  {
    HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN3_RxFrame.Header, FDCAN3_RxFrame.Data);
	FDCAN3_RxFifo0RxHandler(&FDCAN3_RxFrame.Header.Identifier,FDCAN3_RxFrame.Data);
  }
}
/**
  * @brief          返回驱动电机数据指针
  * @param[in]      i: 电机编号,范围[0,3]
  * @retval         电机数据指针
  */
const motor_measure_t *get_chassis_drive_motor_measure_point(uint8_t i)
{
	return &motor_drive[i];
}

/**
  * @brief          返回航向电机数据指针
* @param[in]     	  i: 电机编号，范围[0,3]
  * @retval         电机数据指针
  */
const motor_measure_t *get_chassis_course_motor_measure_point(uint8_t i)
{
    return &motor_course[i];
}

