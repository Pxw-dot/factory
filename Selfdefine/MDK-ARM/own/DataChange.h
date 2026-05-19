#ifndef _DATACHANGE_H_
#define _DATACHANGE_H_

#include "main.h"
#include "user_lib.h"
#include "usart.h"
#include "MotorTask.h"

#pragma pack(push,1)

typedef __packed struct
{
	__packed struct
	{
		uint8_t SOF;
		uint16_t data_length;
		uint8_t seq;
		uint8_t CRC_8;
	}frame_header;
	
	uint16_t cmd_id;
	
	uint8_t data_0[30];
	
	uint16_t CRC_16;
}Referee_System_t;

typedef struct 
{
    int32_t yaw;
    int32_t pitch1;
    int32_t pitch2;
    int32_t roll1;
    int32_t pitch3;
    int32_t roll2;
    uint8_t grip;
} CustomControler_t;
typedef struct 
{
    float yaw;
    float pitch1;
    float pitch2;
    float roll1;
    float pitch3;
    float roll2;
    float Key_state;
    
} joint;

#pragma pack(pop)

void SendControlData(joint *SendDATA ,uint16_t Size);

#endif
