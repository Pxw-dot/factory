#include "DataChange.h"
#include "crc.h"
#include "usart.h"
#include "string.h"

Referee_System_t Send_pack;
void SendControlData(joint *SendDATA ,uint16_t Size)
{
	static uint8_t SendSEQ = 0;//°üÐòºÅ
	
	SendSEQ++;
	Send_pack.frame_header.SOF = 0XA5;
	Send_pack.frame_header.data_length = Size;
	Send_pack.frame_header.seq = SendSEQ;
	Send_pack.frame_header.CRC_8 = Get_CRC8_Check_Sum(&(Send_pack.frame_header.SOF),4,0XFF);
	Send_pack.cmd_id = 0X302;
	memcpy(Send_pack.data_0,SendDATA,28);
	Send_pack.CRC_16 = Get_CRC16_Check_Sum(&(Send_pack.frame_header.SOF),37,0XFFFF);
}
