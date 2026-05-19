#include "bsp_fdcan.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "main.h"
#include "fdcan.h"

static FDCAN_TxHeaderTypeDef  Chassis_Header;
static Revice_Motro Revice_ChassisData[2];

void can_filter_init1(void);
void can_filter_init2(void);
void can_filter_init3(void);

/**
************************************************************************
* @brief:      	bsp_can_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN 使能
************************************************************************
**/
void bsp_can_init(void)
{
	can_filter_init1();
	can_filter_init2();
	can_filter_init3();
}
/**
************************************************************************
* @brief:      	can_filter_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN滤波器初始化
************************************************************************
**/
void can_filter_init1(void)
{
	FDCAN_FilterTypeDef fdcan_filter;
	
	fdcan_filter.IdType = FDCAN_STANDARD_ID;                       //标准ID
	fdcan_filter.FilterIndex = 0;                                  //滤波器索引                   
	fdcan_filter.FilterType = FDCAN_FILTER_MASK;                   //滤波器类型:
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;           //过滤器0关联到FIFO0  
	fdcan_filter.FilterID1 = 0x00;                               
	fdcan_filter.FilterID2 = 0x00;

	HAL_FDCAN_ConfigFilter(&hfdcan1,&fdcan_filter); 		 				  //将上述配置到CAN1
		HAL_FDCAN_Start(&hfdcan1);     //开启FDCAN
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);	
	//拒绝接收匹配不成功的标准ID和扩展ID,不接受远程帧
	HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,FDCAN_REJECT,FDCAN_REJECT,FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE);
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan1, FDCAN_CFG_RX_FIFO0, 1);
}
void can_filter_init2(void)
{
	FDCAN_FilterTypeDef fdcan_filter;
	
	fdcan_filter.IdType = FDCAN_STANDARD_ID;                       //标准ID
	fdcan_filter.FilterIndex = 42;                                  //滤波器索引                   
	fdcan_filter.FilterType = FDCAN_FILTER_MASK;                   //滤波器类型:
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;           //过滤器0关联到FIFO0  
	fdcan_filter.FilterID1 = 0x00;                               
	fdcan_filter.FilterID2 = 0x00;

	HAL_FDCAN_ConfigFilter(&hfdcan2,&fdcan_filter); 		 				  //将上述配置到CAN2
	HAL_FDCAN_Start(&hfdcan2);
	HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	HAL_FDCAN_ConfigGlobalFilter(&hfdcan2,FDCAN_REJECT,FDCAN_REJECT,FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE);
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan2, FDCAN_CFG_RX_FIFO0, 1);
}

void can_filter_init3(void)
{
	FDCAN_FilterTypeDef fdcan_filter;
	
	fdcan_filter.IdType = FDCAN_STANDARD_ID;                       //标准ID
	fdcan_filter.FilterIndex = 85;                                  //滤波器索引                   
	fdcan_filter.FilterType = FDCAN_FILTER_MASK;                   //滤波器类型:
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;           //过滤器0关联到FIFO0  
	fdcan_filter.FilterID1 = 0x00;                               
	fdcan_filter.FilterID2 = 0x00;

	HAL_FDCAN_ConfigFilter(&hfdcan3,&fdcan_filter); 		 				  //将上述配置到CAN3
	HAL_FDCAN_Start(&hfdcan3);
	HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
	HAL_FDCAN_ConfigGlobalFilter(&hfdcan3,FDCAN_REJECT,FDCAN_REJECT,FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE);
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan3, FDCAN_CFG_RX_FIFO0, 1);
}

//DJI接收底盘电调数据并解码
void DJI_Get_Motor_Data(uint8_t i,uint8_t data[],Revice_Motro* Revice_Data)
{
	Revice_Data[i].last_ecd = Revice_ChassisData[i].ecd;
	Revice_Data[i].ecd = (data[0]<<8)|data[1];
    Revice_Data[i].rpm = (data[2]<<8)|data[3];
	Revice_Data[i].given_current = (data[4]<<8)|data[5];
	Revice_Data[i].temperate = data[6];
}


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
	FDCAN_RxHeaderTypeDef pRxHeader;
	uint8_t rx_data[8];

    if(hfdcan == &hfdcan1)
	{
		if(HAL_FDCAN_GetRxMessage(&hfdcan1,FDCAN_RX_FIFO0, &pRxHeader, rx_data)==HAL_OK)
		{
			switch(pRxHeader.Identifier)
			{
				case 0X11:
					DetectHook(JointMotorYawTOE);
					dm_motor_fbdata(&motor[MotorYaw], rx_data);
					receive_motor_data(&motor[MotorYaw], rx_data);
				break;
				case 0X22:
					DetectHook(JointMotorPitch1TOE);
					dm_motor_fbdata(&motor[MotorPitch1], rx_data);
					receive_motor_data(&motor[MotorPitch1], rx_data);
				break;
				case 0X33:
					DetectHook(JointMotorPitch2TOE);
					dm_motor_fbdata(&motor[MotorPitch2], rx_data);
					receive_motor_data(&motor[MotorPitch2], rx_data);
				break;
				
			}
		}
	}

    else if(hfdcan == &hfdcan2)
	{
		if(HAL_FDCAN_GetRxMessage(&hfdcan2,FDCAN_RX_FIFO0, &pRxHeader, rx_data)==HAL_OK)
		{
			switch(pRxHeader.Identifier)
			{
                case 0X44:
					DetectHook(JointMotorRoll1TOE);
					dm_motor_fbdata(&motor[MotorRoll1], rx_data);
					receive_motor_data(&motor[MotorRoll1], rx_data);
				break;
				case 0X202:
					DetectHook(JointMotorRoll2TOE);
					DJI_Get_Motor_Data(1,rx_data,Revice_ChassisData);//2006
				break;
				case 0X77:
					DetectHook(JointMotorGripTOE);
					dm_motor_fbdata(&motor[MotorGrip], rx_data);
					receive_motor_data(&motor[MotorGrip], rx_data);
				break;
				case 0X201:
					DetectHook(JointMotorPitch3TOE);
					DJI_Get_Motor_Data(0,rx_data,Revice_ChassisData);//3508
				break;			
			}
		}
	}

}


/*	
	3508控制底盘电机转动
*/
void CAN_cmd_chassis(int16_t M1,int16_t M2)
{
	uint8_t  chassis_can_send_data[4];

	Chassis_Header.Identifier = 0x200; 						// 设置 ID
	Chassis_Header.IdType = FDCAN_STANDARD_ID; 							// 标准 ID
	Chassis_Header.TxFrameType = FDCAN_DATA_FRAME; 					// 数据帧
	Chassis_Header.DataLength = 0x08; 											//8字节
	
	Chassis_Header.ErrorStateIndicator=FDCAN_ESI_ACTIVE;		// 错误状态指示为活动
	Chassis_Header.BitRateSwitch=FDCAN_BRS_ON;							// 启用波特率切换
	Chassis_Header.FDFormat=FDCAN_FD_CAN;										// 使用 CAN-FD 格式
	Chassis_Header.TxEventFifoControl=FDCAN_NO_TX_EVENTS;		// 禁用发送事件 FIFO
	Chassis_Header.MessageMarker=0;													// 消息标记为 0
	
	chassis_can_send_data[0]=M1>>8;
	chassis_can_send_data[1]=M1;
    chassis_can_send_data[2]=M2>>8;
	chassis_can_send_data[3]=M2;
	
	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2,&Chassis_Header,chassis_can_send_data);
}

/**
************************************************************************
* @brief:      	fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
* @param:       hfdcan：FDCAN句柄
* @param:       id：CAN设备ID
* @param:       data：发送的数据
* @param:       len：发送的数据长度
* @retval:     	void
* @details:    	发送数据
************************************************************************
**/
void fdcanx_send_data(hcan_t *hfdcan, uint16_t id, uint8_t *data, uint32_t len) 
{
	FDCAN_TxHeaderTypeDef pTxHeader;
	pTxHeader.Identifier  = id;
	pTxHeader.IdType	  = FDCAN_STANDARD_ID;
	pTxHeader.TxFrameType = FDCAN_DATA_FRAME;

	// if (len <= 8) {
	// 	pTxHeader.DataLength = len << 16;
	// } else if (len == 12) {
	// 	pTxHeader.DataLength = FDCAN_DLC_BYTES_12;
	// } else if (len == 16) {
	// 	pTxHeader.DataLength = FDCAN_DLC_BYTES_16;
	// } else if (len == 20) {
	// 	pTxHeader.DataLength = FDCAN_DLC_BYTES_20;
	// } else if (len == 24) {
	// 	pTxHeader.DataLength = FDCAN_DLC_BYTES_24;
	// } else if (len == 32) {
	// 	pTxHeader.DataLength = FDCAN_DLC_BYTES_32;
	// } else if (len == 48) {
	// 	pTxHeader.DataLength = FDCAN_DLC_BYTES_48;
	// } else if (len == 64) {
	// 	pTxHeader.DataLength = FDCAN_DLC_BYTES_64;
	// }
	pTxHeader.DataLength = 0x08; 	

	pTxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	pTxHeader.BitRateSwitch		  = FDCAN_BRS_ON;
	pTxHeader.FDFormat			  = FDCAN_FD_CAN;
	pTxHeader.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
	pTxHeader.MessageMarker		  = 0;

	// if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &pTxHeader, data) != HAL_OK) {
	// 	return 1; // 发送
	// }
	// return 0;
	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &pTxHeader, data);
}

 Revice_Motro *get_Chassis_Motor_Measure_Point(uint8_t i)
{
	return &Revice_ChassisData[i];
}
