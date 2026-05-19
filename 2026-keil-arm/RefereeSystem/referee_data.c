/**
  ****************************(C) COPYRIGHT 2024 IronSprit***********************
  * @file       referee_data.c/h
  * @brief      ��ɲ���ϵͳ��������
  * @note
  * @history
  *  Version    Date            Author           status		
  *  V1.0.0     6-11-2022       IronSprit        ���
  *  V2.0.0     6-15-2023       keep          	 �޸����
  *  V2.1.0		5-10-2024		CaFeZn			 ����ͼ����·����
  *  V2.2.0						LiY				 �޸ĳ�����H7����
 @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 IronSprit************************
*/
#include "referee_data.h"
#include "string.h"
#include "crc.h"
#include "usart.h"
#include "Detect_Task.h"
#include "referee.h"
#include "CustomControler.h"


static void Referee_Data_Process(uint8_t *data);
static void Referee_Data_Receive(uint8_t *data);
static void Referee_0x0301Data_Receive(uint8_t *data);
void Referee_0x0301Data_Receive(uint8_t *data);
void Referee_Mapping_Data_Receive(uint8_t *data);
void Referee_Mapping_Data_Process(uint8_t *data);

/*------------------------------------------------------*/
/*                       ����ϵͳ�ṹ�����             */
/*------------------------------------------------------*/
Referee_System_t  Referee_System;
extern referee_mappingdata_t referee_mapping_data;//ͼ����·�ṹ��

/*------------------------------------------------------*/
/*                       ����ϵͳ���ճ�ʼ��             */
/*------------------------------------------------------*/
void Referee_Sys_Init(void)
{
	USART_DMAEx_MultiBuffer_Init(&huart1,Referee_System.RS_rx_buf[0],Referee_System.RS_rx_buf[1],RS_RX_BUF_NUM,Referee_System.RS_tx_buf,RS_TX_BUF_NUM);
	USART_DMAEx_MultiBuffer_Init(&huart7,referee_mapping_data.RS_rx_buf[0],referee_mapping_data.RS_rx_buf[1],RS_RX_BUF_NUM,0,0);
}



/*------------------------------------------------------*/	
/*                       ��ȡ����ϵͳ���ݽṹ           */	
/*------------------------------------------------------*/	

Referee_System_t *get_referee_data_point(void)
{
    return &Referee_System;
}



/*------------------------------------------------------*/	
/*                         ����ϵͳ�����ж�             */	
/*------------------------------------------------------*/	

/*************************����-->���ư�**************************/
void USER_USART1_RxHandler(UART_HandleTypeDef *huart)
{ 

	if ((((DMA_Stream_TypeDef *)huart1.hdmarx->Instance)->CR & DMA_SxCR_CT) == RESET)
	{
		__HAL_DMA_DISABLE(huart1.hdmarx);
		Referee_System.this_time_rx_len = RS_RX_BUF_NUM - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
		__HAL_DMA_SET_COUNTER(huart1.hdmarx, RS_RX_BUF_NUM);
		((DMA_Stream_TypeDef *)huart1.hdmarx->Instance)->CR |= DMA_SxCR_CT;
		__HAL_DMA_ENABLE(huart1.hdmarx);
		
		Referee_Data_Process(Referee_System.RS_rx_buf[0]);
		DetectHook(REFEREE_TOE);
	}
	else
	{
		__HAL_DMA_DISABLE(huart1.hdmarx);
		Referee_System.this_time_rx_len = RS_RX_BUF_NUM - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
		__HAL_DMA_SET_COUNTER(huart1.hdmarx, RS_RX_BUF_NUM);
		((DMA_Stream_TypeDef *)huart1.hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
		__HAL_DMA_ENABLE(huart1.hdmarx);
		
		Referee_Data_Process(Referee_System.RS_rx_buf[1]);
		DetectHook(REFEREE_TOE);
	}
}


/*************************ͼ��-->���ư�**************************/
void USER_USART7_RxHandler(UART_HandleTypeDef *huart)
{ 
	if ((((DMA_Stream_TypeDef *)huart7.hdmarx->Instance)->CR & DMA_SxCR_CT) == RESET)
	{
		__HAL_DMA_DISABLE(huart7.hdmarx);
		referee_mapping_data.this_time_rx_len = RS_RX_BUF_NUM - __HAL_DMA_GET_COUNTER(huart7.hdmarx);
		__HAL_DMA_SET_COUNTER(huart7.hdmarx, RS_RX_BUF_NUM);
		((DMA_Stream_TypeDef *)huart7.hdmarx->Instance)->CR |= DMA_SxCR_CT;
		__HAL_DMA_ENABLE(huart7.hdmarx);
		
		Referee_Mapping_Data_Process(referee_mapping_data.RS_rx_buf[0]);
		DetectHook(MAPPINGTOE);
	}
	else
	{
		__HAL_DMA_DISABLE(huart7.hdmarx);
		referee_mapping_data.this_time_rx_len = RS_RX_BUF_NUM - __HAL_DMA_GET_COUNTER(huart7.hdmarx);
		__HAL_DMA_SET_COUNTER(huart7.hdmarx, RS_RX_BUF_NUM);
		((DMA_Stream_TypeDef *)huart7.hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
		__HAL_DMA_ENABLE(huart7.hdmarx);
		
		Referee_Mapping_Data_Process(referee_mapping_data.RS_rx_buf[1]);
		DetectHook(MAPPINGTOE);
	}
}


/*------------------------------------------------------*/	
/*                   ����ϵͳ֡���ݴ�������             */	
/*------------------------------------------------------*/	

/*************************����-->���ư�**************************/
void Referee_Data_Process(uint8_t *data)
{
	//ϵͳ֡ͷָ��ָ���һ���ֽ�
	Referee_System.RS_frame_point = (RS_frame_point_t*)data;
	
	while( Referee_System.this_time_rx_len > 0 )
	{
			if(Referee_System.RS_frame_point->frame_header.SOF ==0xA5)
			{
				if(Verify_CRC8_Check_Sum(&(Referee_System.RS_frame_point->frame_header.SOF),5) == 1)
				{
									 //���ݸ�ֵ����
						 Referee_Data_Receive(Referee_System.RS_frame_point->data_0);
						 
							 //��ȡʣ��֡����
						 Referee_System.this_time_rx_len -= (Referee_System.RS_frame_point->frame_header.data_length + 9);
				
						 //�л�֡ͷָ��
						 Referee_System.RS_frame_point = (RS_frame_point_t*)((uint8_t*)Referee_System.RS_frame_point +
					(Referee_System.RS_frame_point->frame_header.data_length + 9));
				}
				else
				{
					 break;
				}
			}
			else
			{
				 break;
			}
	}
}

/*************************图传->妙板**************************/
void Referee_Mapping_Data_Process(uint8_t *data)
{
	uint8_t *current_data = data;
	uint16_t remaining_len = referee_mapping_data.this_time_rx_len;
	
	// 遍历数据，寻找帧头
	while (remaining_len > 0)
	{
		// 寻找 0xA9 0x53 帧头
		if (remaining_len >= 21 && *current_data == 0xA9 && *(current_data + 1) == 0x53)
		{
			memmove(&referee_mapping_data.new_remote_data, current_data, 21);
			current_data += 21;
			remaining_len -= 21;
		}
		// 寻找 0xA5 帧头

		else if (remaining_len >= 9)
		{
			RS_frame_point_t *frame_point = (RS_frame_point_t*)current_data;
			
			if (frame_point->frame_header.SOF == 0xA5)
			{
				if (Verify_CRC8_Check_Sum(&(frame_point->frame_header.SOF), 5) == 1)
				{
					// 检查数据长度是否足够
					if (remaining_len >= (frame_point->frame_header.data_length + 9))
					{
						// 设置 RS_frame_point
						referee_mapping_data.RS_frame_point = frame_point;
						
						// 数据提取处理
						Referee_Mapping_Data_Receive(frame_point->data_0);
						
						// 更新指针和剩余长度
						current_data += (frame_point->frame_header.data_length + 9);
						remaining_len -= (frame_point->frame_header.data_length + 9);
					}
					else
					{
						// 数据长度不足，退出循环
						break;
					}
				}
				else
				{
					// CRC 校验失败，移动到下一个字节
					current_data++;
					remaining_len--;
				}
			}
			else
			{
				// 不是 0xA5 帧头，移动到下一个字节
				current_data++;
				remaining_len--;
			}
		}
		else
		{
			// 剩余数据不足，退出循环
			break;
		}
	}
}

/*------------------------------------------------------*/	
/*                       ���ݸ�ֵ����                   */	
/*------------------------------------------------------*/

/*************************����-->���ư�**************************/
void Referee_Data_Receive(uint8_t *data)
{
	switch(Referee_System.RS_frame_point->cmd_id)
	{
		case 0x0001:
		  memmove(&Referee_System.ext_game_status ,data, 11);
		  break;
		  		
		case 0x0003:
		  memmove(&Referee_System.ext_game_robot_HP, data, 32);	
		  break;


		case 0x0201:
		  memmove(&Referee_System.ext_game_robot_state ,data,13);
		  break;
			
		case 0x0202:
		  memmove(&Referee_System.ext_power_heat_data ,data,16);
		  break;
	
		case 0x0206:
		  memmove(&Referee_System.ext_robot_hurt ,data,1);
		  break;
		
		case 0x0207:
		  memmove(&Referee_System.ext_shoot_data ,data,7);
		  break;

		case 0x0209:
		  memmove(&Referee_System.ext_rfid_status ,data,4);
		  break;


//		case 0x0309:
//					  memmove(&Referee_System.robot_custom_data ,data,4);

		default: break;
		  
	} 
}

/*************************ͼ��-->���ư�**************************/
void Referee_Mapping_Data_Receive(uint8_t *data)
{
	switch (referee_mapping_data.RS_frame_point->cmd_id)
	{
	 case 0x0302:	// 图传链路--自定义控制器
//	 	referee_mapping_data.ext_customcontroler_data.Yaw=(float)(data[0]<<16|data[1]<<8|data[2])/100.0f;
//        referee_mapping_data.ext_customcontroler_data.Pitch1=(float)(data[3]<<16|data[4]<<8|data[5])/100.0f;
//        referee_mapping_data.ext_customcontroler_data.Pitch2=(float)(data[6]<<16|data[7]<<8|data[8])/100.0f;
//        referee_mapping_data.ext_customcontroler_data.Roll1=(float)(data[9]<<16|data[10]<<8|data[11])/100.0f;
//        referee_mapping_data.ext_customcontroler_data.Pitch3=(float)(data[12]<<16|data[13]<<8|data[14])/100.0f;
//        referee_mapping_data.ext_customcontroler_data.Roll2=(float)(data[15]<<16|data[16]<<8|data[17])/100.0f;
     
//        referee_mapping_data.ext_customcontroler_data.Yaw=(float)(data[0]<<24|data[1]<<16|data[2]<<8|data[3])/100.0f;
//        referee_mapping_data.ext_customcontroler_data.Pitch1=(float)(data[4]<<24|data[5]<<16|data[6]<<8|data[7])/100.0f;
//        referee_mapping_data.ext_customcontroler_data.Pitch2=(float)(data[8]<<24|data[9]<<16|data[10]<<8|data[11])/100.0f;
//        referee_mapping_data.ext_customcontroler_data.Roll1=(float)(data[12]<<24|data[13]<<16|data[14]<<8|data[15])/100.0f;
//        referee_mapping_data.ext_customcontroler_data.Pitch3=(float)(data[16]<<24|data[17]<<16|data[18]<<8|data[19])/100.0f;
//        referee_mapping_data.ext_customcontroler_data.Roll2=(float)(data[20]<<24|data[21]<<16|data[22]<<8|data[23])/100.0f;
//        referee_mapping_data.ext_customcontroler_data.Key_State=data[24];
     memmove(&referee_mapping_data.ext_customcontroler_data, data, 30);
	 	break;

//	case 0x0304: // 图传链路--键鼠
//		memmove(&referee_mapping_data.remote_control_data, data, 10);
//		break;

	default:
		break;
	}
}

/*------------------------------------------------------*/	
/*             ���ݸ�ֵ����(0x0301����)                  */	
/*------------------------------------------------------*/

void Referee_0x0301Data_Receive(uint8_t *data)
{
	//���ݶ�֡ͷָ�����ݶε�һ���ֽ�
   	Referee_System.Data_frame_point = (Data_frame_point_t*)data;
	
	//�жϽ�����ID�Ƿ��Լ�
	if( (Referee_System.Data_frame_point->receiver_ID == Hero_R) || (Referee_System.Data_frame_point->receiver_ID == Hero_B))
	{   
	    switch(Referee_System.Data_frame_point->data_cmd_id)
		{
			
			default: break;
		}
	}
}





//��û�����id
uint8_t get_robot_id(void)
{
    return Referee_System.ext_game_robot_state.robot_id;
}

