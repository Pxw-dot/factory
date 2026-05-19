#ifndef _CUSTOMCONTROLER_H_
#define _CUSTOMCONTROLER_H_

#include "main.h"
#include "uart_bsp.h"
#include "usart.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "referee_data.h"
typedef struct 
{
	float Yaw;       //4310
	float Pitch1;    //8009
	float Pitch2;    //6248
	float Roll1;     //4310
	float Pitch3;    //3508
	float Roll2;     //6220
    float Key_State; 
} CustomControler_t;

typedef __packed struct 
{
    int16_t mouse_x;    
    int16_t mouse_y;    
    int16_t mouse_z;    
    int8_t left_button_down;    
    int8_t right_button_down;   
    uint16_t keyboard_value;    
}remote_control_t;

typedef struct 
{
    uint8_t RS_rx_buf[2][RS_RX_BUF_NUM]; 
	uint8_t RS_tx_buf[RS_TX_BUF_NUM];	 

	uint16_t this_time_rx_len; 

	RS_frame_point_t *RS_frame_point;	  
	Data_frame_point_t *Data_frame_point; 

    CustomControler_t ext_customcontroler_data;
    remote_control_t remote_control_data;

    uint8_t Key_Press_Flag; 


    new_remote_data_t *new_remote_data_point;
	  new_remote_data_t new_remote_data;

} referee_mappingdata_t;


#define RS485_DataLength sizeof(CustomControler_t)
extern int CustomerFlag;
void DataCombine(void);
void USER_USART10_RxHandler(UART_HandleTypeDef *huart);

#endif
