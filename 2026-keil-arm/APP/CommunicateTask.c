#include "CommunicateTask.h"
//双板通信
int16_t vx=0,vy=0,wz=0,Mode=0;
extern Motor_Parameters Robot_Arm_Datas;
FDCAN_TxFrame_TypeDef  TwoBoard_Header= {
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
extern Motor_Parameters Robot_Arm_Datas;

void ChassisKeyControl(Motor_Parameters *RC_datas)
{
//    if(IfKeyDown(RC_datas->RC_Data->key.v, KEY_PRESSED_OFFSET_W))
//    {vx+=2;}
//    else if(IfKeyDown(RC_datas->RC_Data->key.v, KEY_PRESSED_OFFSET_S))
//    {vx-=2;}
//    else
//    {
//        if(vx>0)
//        {vx-=2;
//         vx=vx<0?0:vx;}
//        else if(vx<0)
//        {vx+=2;
//         vx=vx>0?0:vx;}
//    }
//    if(IfKeyDown(RC_datas->RC_Data->key.v, KEY_PRESSED_OFFSET_A))
//    {vy+=2;}
//    else if(IfKeyDown(RC_datas->RC_Data->key.v, KEY_PRESSED_OFFSET_D))
//    {vy-=2;}
//    else
//    {
//        if(vy>0)
//        {vy-=2;
//         vy=vy<0?0:vy;}
//        else if(vy<0)
//        {vy+=2;
//         vy=vy>0?0:vy;}
//    }
//    if(IfKeyDown(RC_datas->RC_Data->key.v, KEY_PRESSED_OFFSET_Q))
//    {wz=380;}
//    else if(IfKeyDown(RC_datas->RC_Data->key.v, KEY_PRESSED_OFFSET_E))
//    {wz=-380;}
//    else
//    {wz=0;}
//    vx=vx>600?600:(vx<-600?-600:vx);
//    vy=vy>600?600:(vy<-600?-600:vy);
      vx=Robot_Arm_Datas.RC_Data->rc.ch[3];
      vy=Robot_Arm_Datas.RC_Data->rc.ch[2];
      wz=Robot_Arm_Datas.RC_Data->rc.ch[0];
}

void CAN_cmd_TwoBoard(int16_t vx,int16_t vy,int16_t wz,int16_t Mode)
{
    TwoBoard_Header.Header.Identifier = 0x666;//要自己赋值
  	 
	 TwoBoard_Header.Data[0] = vx>>8;
     TwoBoard_Header.Data[1] = vx;
 	 TwoBoard_Header.Data[2] = vy>>8;
	 TwoBoard_Header.Data[3] = vy;
	 TwoBoard_Header.Data[4] = wz>>8;
	 TwoBoard_Header.Data[5] = wz;
	 TwoBoard_Header.Data[6] = Mode;
	 TwoBoard_Header.Data[7] = 0;

  HAL_FDCAN_AddMessageToTxFifoQ(TwoBoard_Header.hcan,&TwoBoard_Header.Header,TwoBoard_Header.Data);
}

void CommunicateTask_F(void const * argument)
{
    while(1)
    {
        ChassisKeyControl(&Robot_Arm_Datas);
        CAN_cmd_TwoBoard(vx,vy,wz,Mode);
        osDelay(1);
    }
}

