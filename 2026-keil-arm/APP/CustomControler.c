#include "CustomControler.h"
#include "ArmBehavior.h"

int CustomerFlag = 0;

referee_mappingdata_t referee_mapping_data;//图传链路结构体
CustomControler_t RxBufferData[3];
float temp_angle[6]={0.0f,0.0f,0.0f,0.0f,0.0f,0.0f},A=0.96f,A0=0.96f,y1k=0.0f,temp_pitch1=0.0f;
ramp_function_source_t Theta_Pitch1;//斜波函数结构体

extern DMA_HandleTypeDef hdma_usart10_rx;
extern Motor_Parameters Robot_Arm_Datas;

void DataCombine(void);

void USART_Init()
{
    HAL_UARTEx_ReceiveToIdle_DMA(&huart10,(uint8_t *)&RxBufferData,RS485_DataLength);
	__HAL_DMA_ENABLE(&hdma_usart10_rx);
}

void USART10_Init(UART_HandleTypeDef *huart, uint32_t *DstAddress, uint32_t *SecondMemAddress, uint16_t DataLength)
{
	huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;

	huart->RxEventType = HAL_UART_RXEVENT_IDLE;

	huart->RxXferSize    = DataLength;

	SET_BIT(huart->Instance->CR3,USART_CR3_DMAR);

	__HAL_UART_ENABLE_IT(huart, UART_IT_IDLE); 

	do{
		__HAL_DMA_DISABLE(huart->hdmarx);
	}while(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN);

	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->PAR = (uint32_t)&huart->Instance->RDR;

	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M0AR = (uint32_t)DstAddress;

	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M1AR = (uint32_t)SecondMemAddress;

	((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->NDTR = DataLength;

	SET_BIT(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR, DMA_SxCR_DBM);

	__HAL_DMA_ENABLE(huart->hdmarx);	
}

void CustomControlerTask_F(void const * argument)
{
    USART10_Init(&huart10,(uint32_t *)&RxBufferData[0],(uint32_t *)&RxBufferData[1], 2*RS485_DataLength);

    while (1)
    {


        osDelay(1);
    }
    
}
//y1(k) = α1 * x(k) + (1-α1) * y1(k-1)（第一级）
//y(k) = α2 * y1(k) + (1-α2) * y(k-1)（第二级，最终输出）
void DataCombine()
{
//    ramp_init(&Theta_Pitch1,1.0f/30.0f,RxBufferData[2].Pitch1,Robot_Arm_Datas.Arm_Location_Now.Struct.Pitch1);
//    ramp_calc(&Theta_Pitch1);
//    // 数据处理 有线串口
//    
//    
//    Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw       = (1.0f-A)*RxBufferData[2].Yaw+A*temp_angle[0];
////    y1k  = (1.0f-A0)*RxBufferData[2].Pitch1+A0*temp_angle[1];
////    Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1    = (1.0f-A0)*y1k+A0*temp_pitch1;
//       y1k  = (1.0f-A0)*Theta_Pitch1.out+A0*temp_angle[1];
//       Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1    = (1.0f-A0)*y1k+A0*temp_pitch1;
//    Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2    = (1.0f-A)*RxBufferData[2].Pitch2+A*temp_angle[2];
//    Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1     = (1.0f-A)*RxBufferData[2].Roll1+A*temp_angle[3];
//    Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3    = (1.0f-A)*RxBufferData[2].Pitch3+A*temp_angle[4];
//    Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2     = (1.0f-A)*RxBufferData[2].Roll2+A*temp_angle[5];
//    
//    temp_angle[0]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw;
////    temp_angle[1]=y1k;
////    temp_pitch1=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1;
//       temp_angle[1]=y1k;
//       temp_pitch1=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1;
//    temp_angle[2]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2;
//    temp_angle[3]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1;
//    temp_angle[4]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3;
//    temp_angle[5]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2;
    
    //图传链路
    ramp_init(&Theta_Pitch1,1.0f/30.0f,referee_mapping_data.ext_customcontroler_data.Pitch1,Robot_Arm_Datas.Arm_Location_Now.Struct.Pitch1);
    ramp_calc(&Theta_Pitch1);
    
    Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw       = (1.0f-A)*referee_mapping_data.ext_customcontroler_data.Yaw+A*temp_angle[0];
    y1k  = (1.0f-A0)*Theta_Pitch1.out+A0*temp_angle[1];
    Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1    = (1.0f-A0)*y1k+A0*temp_pitch1;
    Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2    = (1.0f-A)*referee_mapping_data.ext_customcontroler_data.Pitch2+A*temp_angle[2];
    Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1     = (1.0f-A)*referee_mapping_data.ext_customcontroler_data.Roll1+A*temp_angle[3];
    Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3    = (1.0f-A)*referee_mapping_data.ext_customcontroler_data.Pitch3+A*temp_angle[4];
    Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2     = (1.0f-A)*referee_mapping_data.ext_customcontroler_data.Roll2+A*temp_angle[5];
    
    temp_angle[0]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Yaw;
    temp_angle[1]=y1k;
    temp_pitch1=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch1;
    temp_angle[2]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch2;
    temp_angle[3]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll1;
    temp_angle[4]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Pitch3;
    temp_angle[5]=Robot_Arm_Datas.Arm_Location_Aim.Struct.Roll2;
}

uint16_t this_time_rx_len = 0;
void USER_USART10_RxHandler(UART_HandleTypeDef *huart)
{
	if ((((DMA_Stream_TypeDef *)huart10.hdmarx->Instance)->CR & DMA_SxCR_CT) == RESET)
	{
		__HAL_DMA_DISABLE(huart10.hdmarx);
		this_time_rx_len = 2 * RS485_DataLength - __HAL_DMA_GET_COUNTER(huart10.hdmarx);
		__HAL_DMA_SET_COUNTER(huart10.hdmarx, 2 * RS485_DataLength);
		((DMA_Stream_TypeDef *)huart10.hdmarx->Instance)->CR |= DMA_SxCR_CT;
		__HAL_DMA_ENABLE(huart10.hdmarx);
		if(this_time_rx_len == RS485_DataLength)
		{
			RxBufferData[2] = RxBufferData[0];
		}
	}
	else
	{
		__HAL_DMA_DISABLE(huart10.hdmarx);
		this_time_rx_len = 2 * RS485_DataLength - __HAL_DMA_GET_COUNTER(huart10.hdmarx);
		__HAL_DMA_SET_COUNTER(huart10.hdmarx, 2 * RS485_DataLength);
		((DMA_Stream_TypeDef *)huart10.hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
		__HAL_DMA_ENABLE(huart10.hdmarx);
		if(this_time_rx_len == 2 * RS485_DataLength)
		{
			RxBufferData[2] = RxBufferData[1];
		}
	}
	HAL_UART_IRQHandler(&huart10);
}
