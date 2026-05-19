/**
  ****************************(C) COPYRIGHT 2024 IronSprit***********************
  * @file       referee.c/h
  * @brief      完成裁判系统交互任务。
  * @note
  * @history
  *  Version    Date            Author           status		
  *  V1.0.0     6-11-2022       IronSprit        完成
  *  V2.0.0     6-15-2023       keep          	 修改完成
  *  V2.1.0		5-10-2024		CaFeZn			 添加图传链路解算
  *  V2.2.0						LiY				 修改成适配H7代码
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2025 IronSprit************************
*/
#include "referee.h"


extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart1_tx;
extern UART_HandleTypeDef huart1;



void referee_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num, uint8_t *tx_buf, uint16_t tx_buf_num)
{
    //使能DMA串口接收
	SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);
		//使能DMA串口发送
	SET_BIT(huart1.Instance->CR3, USART_CR3_DMAT);

    //使能空闲中断
	__HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE);

    //失效DMA
	__HAL_DMA_DISABLE(&hdma_usart1_rx);

//	huart1.ReceptionType =  HAL_UART_RECEPTION_TOIDLE;
//	huart1.RxEventType = HAL_UART_RXEVENT_IDLE;
//	huart1.RxXferSize    = dma_buf_num;

	SET_BIT(huart1.Instance->CR3, USART_CR3_DMAR);

	__HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE); 

	while(((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->CR & DMA_SxCR_EN)
	{
		__HAL_DMA_DISABLE(&hdma_usart1_rx);
	}
	
	__HAL_DMA_CLEAR_FLAG(&hdma_usart1_rx, DMA_LISR_TCIF1);

	((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->PAR = (uint32_t) & (USART1->RDR);
	//内存缓冲区1
	((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->M0AR = (uint32_t)(rx1_buf);
    //内存缓冲区2
	((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->M1AR = (uint32_t)(rx2_buf);
    //数据长度
	((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->NDTR = dma_buf_num;
	
    //使能双缓冲区
	SET_BIT(((DMA_Stream_TypeDef *)hdma_usart1_rx.Instance)->CR, DMA_SxCR_DBM);
    //使能DMA
	__HAL_DMA_ENABLE(&hdma_usart1_rx);
	
	__HAL_DMA_DISABLE(&hdma_usart1_tx);
		
	while(((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->CR & DMA_SxCR_EN)
	{
		__HAL_DMA_DISABLE(&hdma_usart1_tx);
	}

	((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->PAR = (uint32_t) & (USART6->RDR);
	
	((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->M0AR = (uint32_t)(tx_buf);
	
	((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->NDTR = tx_buf_num;
	
	__HAL_DMA_ENABLE(&hdma_usart1_tx);
}


void USART_DMAEx_MultiBuffer_Init(UART_HandleTypeDef *huart, uint8_t *DstAddress, uint8_t *SecondMemAddress, uint16_t DataLength, uint8_t *tx_buf, uint16_t tx_buf_num)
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


//	__HAL_DMA_DISABLE(huart->hdmatx);
//		
//	while(((DMA_Stream_TypeDef  *)huart->hdmatx->Instance)->CR & DMA_SxCR_EN)
//	{
//		__HAL_DMA_DISABLE(huart->hdmatx);
//	}

//	((DMA_Stream_TypeDef  *)huart->hdmatx->Instance)->PAR = (uint32_t)&huart->Instance->RDR;
//	
//	((DMA_Stream_TypeDef  *)huart->hdmatx->Instance)->M0AR = (uint32_t)tx_buf;
//	
//	((DMA_Stream_TypeDef  *)huart->hdmatx->Instance)->NDTR = tx_buf_num;
//	
//	__HAL_DMA_ENABLE(huart->hdmatx);
}



//DMA发送一次数据
void Referee_DMA_TX( uint8_t * data,uint16_t tx_buf_num)
{
	__HAL_DMA_DISABLE(&hdma_usart1_tx);
	
	while( ((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->CR & DMA_SxCR_EN)
	{
		__HAL_DMA_DISABLE(&hdma_usart1_tx);
	}
	
	__HAL_DMA_CLEAR_FLAG(&hdma_usart1_tx, DMA_HISR_TCIF6);
	
	
	((DMA_Stream_TypeDef *)hdma_usart1_tx.Instance)->M0AR = (uint32_t)(data);
	__HAL_DMA_SET_COUNTER(&hdma_usart1_tx, tx_buf_num);
		
	__HAL_DMA_ENABLE(&hdma_usart1_tx);
}



