#include "uart_bsp.h"
#include <stdint.h>


extern DMA_HandleTypeDef hdma_uart5_rx;
extern DMA_HandleTypeDef hdma_usart10_rx;
extern CustomControler_t RxBufferData;

uint8_t rx_buff[SBUS_RX_BUF_NUM];


static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl);


//遥控器控制变量
RC_ctrl_t rc_ctrl;

void remote_control_init(void)
{
		HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, 36);
    
	__HAL_DMA_ENABLE(&hdma_uart5_rx);
}

static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl)
{
    if (sbus_buf == NULL || rc_ctrl == NULL)
    {
        return;
    }

    rc_ctrl->rc.ch[0] = (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff;        //!< Channel 0
    rc_ctrl->rc.ch[1] = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff; //!< Channel 1
    rc_ctrl->rc.ch[2] = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) |          //!< Channel 2
                         (sbus_buf[4] << 10)) &0x07ff;
    rc_ctrl->rc.ch[3] = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff; //!< Channel 3
    
    rc_ctrl->rc.s[0] = ((sbus_buf[5] >> 4) & 0x0003);                  //!< Switch left
    rc_ctrl->rc.s[1] = ((sbus_buf[5] >> 4) & 0x000C) >> 2;             //!< Switch right
    
    rc_ctrl->mouse.x = sbus_buf[6] | (sbus_buf[7] << 8);                    //!< Mouse X axis
    rc_ctrl->mouse.y = sbus_buf[8] | (sbus_buf[9] << 8);                    //!< Mouse Y axis
    rc_ctrl->mouse.z = sbus_buf[10] | (sbus_buf[11] << 8);                  //!< Mouse Z axis
    rc_ctrl->mouse.press_l = sbus_buf[12];                                  //!< Mouse Left Is Press ?
    rc_ctrl->mouse.press_r = sbus_buf[13];                                  //!< Mouse Right Is Press ?
    rc_ctrl->key.v = sbus_buf[14] | (sbus_buf[15] << 8);                    //!< KeyBoard value
    rc_ctrl->rc.ch[4] = sbus_buf[16] | (sbus_buf[17] << 8);                 //NULL

    rc_ctrl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[2] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[4] -= RC_CH_VALUE_OFFSET;

}

int dmaFlag_1=0,dmaFlag_2=0;
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef * huart, uint16_t Size)
{
    if (huart->Instance == UART7)
	 {
	 	USER_USART7_RxHandler(&huart7);//接收图传链路数据
	 }
	else if(huart->Instance == UART5)
	{
		if (Size <= SBUS_RX_BUF_NUM)
		{
			__HAL_DMA_DISABLE(&hdma_uart5_rx);
			sbus_to_rc( rx_buff,&rc_ctrl);
			HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, 36); // 接收完毕后重启

          __HAL_DMA_ENABLE(&hdma_uart5_rx);
		  DetectHook(DBUSTOE);
		}
		else  // 接收数据长度大于BUFF_SIZE，错误处理
		{
		  memset(rx_buff, 0, SBUS_RX_BUF_NUM);
		  HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, 36); // 接收完毕后重启
		}
	}

  else if(huart->Instance == USART10)
  {
	  
	  USER_USART10_RxHandler(&huart10);
	  
//		if (Size <= RS485_DataLength)
//		{
//			HAL_UARTEx_ReceiveToIdle_DMA(&huart10, (uint8_t *)&RxBufferData, RS485_DataLength); // 接收完毕后重启

//		}
//		else  // 接收数据长度大于BUFF_SIZE，错误处理
//		{	
//			memset(&RxBufferData, 0, RS485_DataLength);
//			HAL_UARTEx_ReceiveToIdle_DMA(&huart10, (uint8_t *)&RxBufferData, RS485_DataLength); // 接收完毕后重启
//		}
  }
     else if (huart->Instance == USART1)
	 {
	 	USER_USART1_RxHandler(&huart1);//接收主控数据
	 }
	
//	 else if (huart->Instance == UART7)
//	 {
//	 	USER_USART7_RxHandler(&huart7);//接收图传链路数据
//	 }
	
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef * huart)
{
	if(huart->Instance == UART5)
	{
		HAL_UARTEx_ReceiveToIdle_DMA(&huart5, rx_buff, 36); // 接收发生错误后重启

    memset(rx_buff, 0, SBUS_RX_BUF_NUM);							   // 清除接收缓存	
	}
	else if(huart->Instance == USART10)
	{
		HAL_UARTEx_ReceiveToIdle_DMA(&huart10,(uint8_t *)&RxBufferData,sizeof(RxBufferData)+4);
	}

}

///@brief 优化后的按键检测，只返回零01的按键检测,而且似乎方便写组合键？
///@param KeyValue 键值
///@param Key_Pressed_Offset 偏置
///@return 1按下，0抬起
bool_t IfKeyDown(uint16_t KeyValue, uint16_t Key_Pressed_Offset)
{
	if(KeyValue & Key_Pressed_Offset)
	{
		return 1;
	}
	else
	{
		return 0;
	}
}

//返回遥控器指针
const RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}

