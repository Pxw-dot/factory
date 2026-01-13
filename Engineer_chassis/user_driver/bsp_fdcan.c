//达妙电机can通信文件
#include "bsp_fdcan.h"
#include "FDCAN_user.h"
#include "fdcan.h"
#include "string.h"
#include "stdbool.h"
motor_t motor[num];
int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    /* Converts a float to an unsigned int, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /* converts unsigned int to float, given range and number of bits */
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}



void bsp_fdcan_set_baud(FDCAN_HandleTypeDef *hfdcan, uint8_t mode, uint8_t baud)
{
    uint32_t nom_brp=0, nom_seg1=0, nom_seg2=0, nom_sjw=0;
    uint32_t dat_brp=0, dat_seg1=0, dat_seg2=0, dat_sjw=0;
    
    /*      nominal_baud = 80M/brp/(1+seg1+seg2)
            sample point = (1+seg1)/(1+seg1+sjw)  */
    if(mode == CAN_CLASS)
    {
        switch (baud)
        {
            case CAN_BR_125K:         nom_brp=4 ; nom_seg1=139; nom_seg2=20; nom_sjw=20; break; // sample point 87.5%
            case CAN_BR_200K:         nom_brp=2 ; nom_seg1=174; nom_seg2=25; nom_sjw=25; break; // sample point 87.5%
            case CAN_BR_250K:         nom_brp=2 ; nom_seg1=139; nom_seg2=20; nom_sjw=20; break; // sample point 87.5%
            case CAN_BR_500K:         nom_brp=1 ; nom_seg1=139; nom_seg2=20; nom_sjw=20; break; // sample point 87.5%
            case CAN_BR_1M:           nom_brp=3 ; nom_seg1=29 ; nom_seg2=10; nom_sjw=10; break; // sample point 75%
        }
        dat_brp=3 ; dat_seg1=29; dat_seg2=10; dat_sjw=10;        // 数据域默认1M
        hfdcan->Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    }
    /*      data_baud         = 80M/brp/(1+seg1+seg2)
            sample point = (1+seg1)/(1+seg1+sjw)  */
    if(mode == CAN_FD_BRS)
    {
        switch (baud)
        {
            case CAN_BR_2M:         dat_brp=1 ; dat_seg1=29; dat_seg2=10; dat_sjw=10; break;        // sample point 75%
            case CAN_BR_2M5:        dat_brp=1 ; dat_seg1=25; dat_seg2=6 ; dat_sjw=6 ; break;        // sample point 81.25%
            case CAN_BR_3M2:        dat_brp=1 ; dat_seg1=19; dat_seg2=5 ; dat_sjw=5 ; break;        // sample point 80%
            case CAN_BR_4M:         dat_brp=1 ; dat_seg1=14; dat_seg2=5 ; dat_sjw=5 ; break;        // sample point 75%
            case CAN_BR_5M:         dat_brp=1 ; dat_seg1=13; dat_seg2=2 ; dat_sjw=2 ; break;        // sample point 87.5%
        }
        nom_brp=1 ; nom_seg1=59 ; nom_seg2=20; nom_sjw=20; // 仲裁域默认1M
        hfdcan->Init.FrameFormat = FDCAN_FRAME_FD_BRS;
    }
    
    HAL_FDCAN_DeInit(hfdcan);
    
    hfdcan->Init.NominalPrescaler = nom_brp;
    hfdcan->Init.NominalTimeSeg1  = nom_seg1;
    hfdcan->Init.NominalTimeSeg2  = nom_seg2;
    hfdcan->Init.NominalSyncJumpWidth = nom_sjw;
    
    hfdcan->Init.DataPrescaler = dat_brp;
    hfdcan->Init.DataTimeSeg1  = dat_seg1;
    hfdcan->Init.DataTimeSeg2  = dat_seg2;
    hfdcan->Init.DataSyncJumpWidth = dat_sjw;
    
    HAL_FDCAN_Init(hfdcan);
}



uint8_t fdcan2_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
{        
    FDCAN_TxHeaderTypeDef pTxHeader;
    pTxHeader.Identifier=id;                // 设置CAN ID
    pTxHeader.IdType=FDCAN_STANDARD_ID;     // 设置为标准ID 
    pTxHeader.TxFrameType=FDCAN_DATA_FRAME; // 设置为数据帧
    // 设置发送的数据长度    
    if(len<=8)
        pTxHeader.DataLength = len;
    else if(len==12)
        pTxHeader.DataLength = FDCAN_DLC_BYTES_12;
    else if(len==16)
        pTxHeader.DataLength = FDCAN_DLC_BYTES_16;
    else if(len==20)
        pTxHeader.DataLength = FDCAN_DLC_BYTES_20;
    else if(len==24)
        pTxHeader.DataLength = FDCAN_DLC_BYTES_24;
    else if(len==32)
        pTxHeader.DataLength = FDCAN_DLC_BYTES_32;
    else if(len==48)
        pTxHeader.DataLength = FDCAN_DLC_BYTES_48;
    else if(len==64)
        pTxHeader.DataLength = FDCAN_DLC_BYTES_64;
        
    pTxHeader.ErrorStateIndicator=FDCAN_ESI_ACTIVE;    // 传输节点 error active
    pTxHeader.BitRateSwitch=FDCAN_BRS_ON;              // FDCAN 帧发送/接收带波特率可变
    pTxHeader.FDFormat=FDCAN_FD_CAN;                   // 设置为FDCAN帧格式，兼容CAN
    pTxHeader.TxEventFifoControl=FDCAN_NO_TX_EVENTS;   // 不存储 Tx events 事件
    pTxHeader.MessageMarker=0;                         
 
    if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &pTxHeader, data)!=HAL_OK) 
        return 1;//发送
    return 0;        
}

uint8_t fdcan2_receive(FDCAN_HandleTypeDef *hfdcan, uint16_t *rec_id, uint8_t *buf)
{
        FDCAN_RxHeaderTypeDef pRxHeader;
        uint8_t len;
        
        if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &pRxHeader, buf)==HAL_OK)
        {
                *rec_id = pRxHeader.Identifier;
                if(pRxHeader.DataLength<=FDCAN_DLC_BYTES_8)
                        len = pRxHeader.DataLength;
                else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_12)
                        len = 12;
                else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_16)
                        len = 16;
                else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_20)
                        len = 20;
                else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_24)
                        len = 24;
                else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_32)
                        len = 32;
                else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_48)
                        len = 48;
                else if(pRxHeader.DataLength==FDCAN_DLC_BYTES_64)
                        len = 64;
                
                return len;//接收数据的长度
        }
        return 0;        
}

void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data)
{
    motor->para.id = (rx_data[0])&0x0F;
    motor->para.state = (rx_data[0])>>4;
    motor->para.p_int=(rx_data[1]<<8)|rx_data[2];
    motor->para.v_int=(rx_data[3]<<4)|(rx_data[4]>>4);
    motor->para.t_int=((rx_data[4]&0xF)<<8)|rx_data[5];
    motor->para.pos = uint_to_float(motor->para.p_int, -motor->tmp.PMAX, motor->tmp.PMAX, 16); // (-12.5,12.5)
    motor->para.vel = uint_to_float(motor->para.v_int, -motor->tmp.VMAX, motor->tmp.VMAX, 12); // (-45.0,45.0)
    motor->para.tor = uint_to_float(motor->para.t_int, -motor->tmp.TMAX, motor->tmp.TMAX, 12); // (-18.0,18.0)
    motor->para.Tmos = (float)(rx_data[6]);
    motor->para.Tcoil = (float)(rx_data[7]);
}

void dm_motor_1_to_4_fbdata(motor_measure_t*motor,uint8_t Data[8])
{
    motor->last_ecd = motor->ecd;
    motor->ecd = (uint16_t)(Data[0] << 8 | Data[1]);
    motor->speed_rpm = (uint16_t)(Data[2] << 8 | Data[3]);
    motor->speed_rpm = (float)motor->speed_rpm/100.0f;
    motor->given_current = (uint16_t)(Data[4] << 8 | Data[5]);  
    motor->temperate = Data[6]; 
}

void enable_motor_mode(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id)
{
	uint8_t data[8];
	uint16_t id = motor_id + mode_id;
	
	data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFC;
	
	fdcan2_send_data(hcan, id, data, 8);
}
void disable_motor_mode(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8];
    uint16_t id = motor_id + mode_id;
    
    data[0] = 0xFF;
    data[1] = 0xFF;
    data[2] = 0xFF;
    data[3] = 0xFF;
    data[4] = 0xFF;
    data[5] = 0xFF;
    data[6] = 0xFF;
    data[7] = 0xFD;
    
    fdcan2_send_data(hcan, id, data, 8);
}
void save_pos_zero(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id)
{
        uint8_t data[8];
        uint16_t id = motor_id + mode_id;
        
        data[0] = 0xFF;
        data[1] = 0xFF;
        data[2] = 0xFF;
        data[3] = 0xFF;
        data[4] = 0xFF;
        data[5] = 0xFF;
        data[6] = 0xFF;
        data[7] = 0xFE;
        
        fdcan2_send_data(hcan, id, data, 8);
}

void dm_motor_enable(FDCAN_HandleTypeDef* hcan, motor_t *motor)
{
	switch(motor->ctrl.mode)
	{
		case mit_mode:
			enable_motor_mode(hcan, motor->id, MIT_MODE);
			break;
		case pos_mode:
			enable_motor_mode(hcan, motor->id, POS_MODE);
			break;
		case spd_mode:
			enable_motor_mode(hcan, motor->id, SPD_MODE);
			break;
		case psi_mode:
			enable_motor_mode(hcan, motor->id, PSI_MODE);
			break;
	}	
}

void dm_motor_init(void) {
	// 初始化MotorYaw和MotorPitch的电机结构
	memset(&motor[MotorYaw], 0, sizeof(motor[MotorYaw]));
	memset(&motor[MotorJ0], 0, sizeof(motor[MotorJ0]));
	memset(&motor[MotorJ1], 0, sizeof(motor[MotorJ1]));
	memset(&motor[MotorJ2], 0, sizeof(motor[MotorJ2]));
	memset(&motor[MotorJ3], 0, sizeof(motor[MotorJ3]));
	// 设置MotorYaw的电机信息
	motor[MotorYaw].id			  = 0x01;
	motor[MotorYaw].mst_id		  = 0x11; 
	motor[MotorYaw].tmp.read_flag = 1;
	motor[MotorYaw].ctrl.mode     = mit_mode;
	motor[MotorYaw].ctrl.vel_set  = 0.0f;
	motor[MotorYaw].ctrl.pos_set  = 0.0f;
	motor[MotorYaw].ctrl.tor_set  = 0.0f;
	motor[MotorYaw].ctrl.cur_set  = 0.0f;
	motor[MotorYaw].ctrl.kp_set	  = 0.0f;
	motor[MotorYaw].ctrl.kd_set	  = 0.0f;
	motor[MotorYaw].tmp.PMAX	  = 12.56637f;
	motor[MotorYaw].tmp.VMAX	  = 45.0f;
	motor[MotorYaw].tmp.TMAX	  = 54.0f;

	// 设置MotorJ0的电机信息
	motor[MotorJ0].id			= 0x02;
	motor[MotorJ0].mst_id		= 0x22; 
	motor[MotorJ0].tmp.read_flag = 1;
	motor[MotorJ0].ctrl.mode	= mit_mode;
	motor[MotorJ0].ctrl.vel_set	= 0.0f;
	motor[MotorJ0].ctrl.pos_set	= 0.0f;
	motor[MotorJ0].ctrl.tor_set	= 0.0f;
	motor[MotorJ0].ctrl.cur_set	= 0.0f;
	motor[MotorJ0].ctrl.kp_set	= 0.0f;
	motor[MotorJ0].ctrl.kd_set	= 0.0f;
	motor[MotorJ0].tmp.PMAX		= 12.56637f;
	motor[MotorJ0].tmp.VMAX		= 45.0f;
	motor[MotorJ0].tmp.TMAX		= 54.0f;
	// 设置MotorJ1的电机信息	
	motor[MotorJ1].id			= 0x03;
	motor[MotorJ1].mst_id		= 0x33; 
	motor[MotorJ1].tmp.read_flag = 1;
	motor[MotorJ1].ctrl.mode	= mit_mode;
	motor[MotorJ1].ctrl.vel_set	= 0.0f;
	motor[MotorJ1].ctrl.pos_set	= 0.0f;
	motor[MotorJ1].ctrl.tor_set	= 0.0f;
	motor[MotorJ1].ctrl.cur_set	= 0.0f;
	motor[MotorJ1].ctrl.kp_set	= 0.0f;
	motor[MotorJ1].ctrl.kd_set	= 0.0f;
	motor[MotorJ1].tmp.PMAX		= 12.56637f;
	motor[MotorJ1].tmp.VMAX		= 45.0f;
	motor[MotorJ1].tmp.TMAX		= 54.0f;
		// 设置MotorJ2的电机信息
	motor[MotorJ2].id			= 0x04;
	motor[MotorJ2].mst_id		= 0x44; 
	motor[MotorJ2].tmp.read_flag = 1;
	motor[MotorJ2].ctrl.mode	= mit_mode;
	motor[MotorJ2].ctrl.vel_set	= 0.0f;
	motor[MotorJ2].ctrl.pos_set	= 0.0f;
	motor[MotorJ2].ctrl.tor_set	= 0.0f;
	motor[MotorJ2].ctrl.cur_set	= 0.0f;
	motor[MotorJ2].ctrl.kp_set	= 0.0f;
	motor[MotorJ2].ctrl.kd_set	= 0.0f;
	motor[MotorJ2].tmp.PMAX		= 12.56637f;
	motor[MotorJ2].tmp.VMAX		= 45.0f;
	motor[MotorJ2].tmp.TMAX		= 54.0f;
		// 设置MotorJ3的电机信息
	motor[MotorJ3].id			= 0x05;
	motor[MotorJ3].mst_id		= 0x55; 
	motor[MotorJ3].tmp.read_flag = 1;
	motor[MotorJ3].ctrl.mode	= mit_mode;
	motor[MotorJ3].ctrl.vel_set	= 0.0f;
	motor[MotorJ3].ctrl.pos_set	= 0.0f;
	motor[MotorJ3].ctrl.tor_set	= 0.0f;
	motor[MotorJ3].ctrl.cur_set	= 0.0f;
	motor[MotorJ3].ctrl.kp_set	= 0.0f;
	motor[MotorJ3].ctrl.kd_set	= 0.0f;
	motor[MotorJ3].tmp.PMAX		= 12.56637f;
	motor[MotorJ3].tmp.VMAX		= 45.0f;
	motor[MotorJ3].tmp.TMAX		= 54.0f;
}
void write_motor_data(uint16_t id, uint8_t rid, uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3)
{
	uint8_t can_id_l = id & 0xFF;       // 低 8 位
    uint8_t can_id_h = (id >> 8) & 0x07; // 高 3 位
	
	uint8_t data[8] = {can_id_l, can_id_h, 0x55, rid, d0, d1, d2, d3};
	fdcan2_send_data(&hfdcan1, 0x7FF, data, 8);
}
void save_motor_data(uint16_t id, uint8_t rid) 
{
	uint8_t can_id_l = id & 0xFF;       // 低 8 位
    uint8_t can_id_h = (id >> 8) & 0x07; // 高 3 位
	
	uint8_t data[4] = {can_id_l, can_id_h, 0xAA, 0x01};
	fdcan2_send_data(&hfdcan1, 0x7FF, data, 4);
}

void MotorEnableSend(void) {
	dm_motor_enable(&hfdcan2, &motor[MotorYaw]);
	dm_motor_enable(&hfdcan2, &motor[MotorJ0]);
	dm_motor_enable(&hfdcan2, &motor[MotorJ1]);
	dm_motor_enable(&hfdcan2, &motor[MotorJ2]);
	dm_motor_enable(&hfdcan2, &motor[MotorJ3]);
}
/**
************************************************************************
* @brief:      	mit_ctrl: MIT模式下的电机控制函数
* @param[in]:   hcan:			指向CAN_HandleTypeDef结构的指针，用于指定CAN总线
* @param[in]:   motor_id:	电机ID，指定目标电机
* @param[in]:   pos:			位置给定值
* @param[in]:   vel:			速度给定值
* @param[in]:   kp:				位置比例系数
* @param[in]:   kd:				位置微分系数
* @param[in]:   torq:			转矩给定值
* @retval:     	void
* @details:    	通过CAN总线向电机发送MIT模式下的控制帧。
************************************************************************
**/
void mit_ctrl(FDCAN_HandleTypeDef* hcan, motor_t *motor, uint16_t motor_id, float pos, float vel,float kp, float kd, float tor)
{
	uint8_t data[8];
	uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
	uint16_t id = motor_id + MIT_MODE;

	pos_tmp = float_to_uint(pos, -motor->tmp.PMAX, motor->tmp.PMAX, 16);
	vel_tmp = float_to_uint(vel, -motor->tmp.VMAX, motor->tmp.VMAX, 12);
	tor_tmp = float_to_uint(tor, -motor->tmp.TMAX, motor->tmp.TMAX, 12);
	kp_tmp  = float_to_uint(kp,  KP_MIN, KP_MAX, 12);
	kd_tmp  = float_to_uint(kd,  KD_MIN, KD_MAX, 12);

	data[0] = (pos_tmp >> 8);
	data[1] = pos_tmp;
	data[2] = (vel_tmp >> 4);
	data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	data[4] = kp_tmp;
	data[5] = (kd_tmp >> 4);
	data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	data[7] = tor_tmp;
	
	fdcan2_send_data(hcan, id, data, 8);
}
/**
************************************************************************
* @brief:      	pos_speed_ctrl: 位置速度控制函数
* @param[in]:   hcan:			指向CAN_HandleTypeDef结构的指针，用于指定CAN总线
* @param[in]:   motor_id:	电机ID，指定目标电机
* @param[in]:   vel:			速度给定值
* @retval:     	void
* @details:    	通过CAN总线向电机发送位置速度控制命令
************************************************************************
**/
void pos_ctrl(FDCAN_HandleTypeDef* hcan,uint16_t motor_id, float pos, float vel)
{
	uint16_t id;
	uint8_t *pbuf, *vbuf;
	uint8_t data[8];
	
	id = motor_id + POS_MODE;
	pbuf=(uint8_t*)&pos;
	vbuf=(uint8_t*)&vel;
	
	data[0] = *pbuf;
	data[1] = *(pbuf+1);
	data[2] = *(pbuf+2);
	data[3] = *(pbuf+3);

	data[4] = *vbuf;
	data[5] = *(vbuf+1);
	data[6] = *(vbuf+2);
	data[7] = *(vbuf+3);
	
	fdcan2_send_data(hcan, id, data, 8);
}
/**
************************************************************************
* @brief:      	speed_ctrl: 速度控制函数
* @param[in]:   hcan: 		指向CAN_HandleTypeDef结构的指针，用于指定CAN总线
* @param[in]:   motor_id: 电机ID，指定目标电机
* @param[in]:   vel: 			速度给定值
* @retval:     	void
* @details:    	通过CAN总线向电机发送速度控制命令
************************************************************************
**/
void spd_ctrl(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, float vel)
{
	uint16_t id;
	uint8_t *vbuf;
	uint8_t data[4];
	
	id = motor_id + SPD_MODE;
	vbuf=(uint8_t*)&vel;
	
	data[0] = *vbuf;
	data[1] = *(vbuf+1);
	data[2] = *(vbuf+2);
	data[3] = *(vbuf+3);
	
	fdcan2_send_data(hcan, id, data, 4);
}

/**
************************************************************************
* @brief:      	pos_speed_ctrl: 混控模式
* @param[in]:   hcan:			指向CAN_HandleTypeDef结构的指针，用于指定CAN总线
* @param[in]:   motor_id:	电机ID，指定目标电机
* @param[in]:   pos:			位置给定值
* @param[in]:   vel:			速度给定值
* @param[in]:   i:				电流给定值
* @retval:     	void
* @details:    	通过CAN总线向电机发送位置速度控制命令
************************************************************************
**/
void psi_ctrl(FDCAN_HandleTypeDef* hcan, uint16_t motor_id, float pos, float vel, float cur)
{
	uint16_t id;
	uint8_t *pbuf, *vbuf, *ibuf;
	uint8_t data[8];
	
	uint16_t u16_vel = vel*100;
	uint16_t u16_cur  = cur*10000;
	
	id = motor_id + PSI_MODE;
	pbuf=(uint8_t*)&pos;
	vbuf=(uint8_t*)&u16_vel;
	ibuf=(uint8_t*)&u16_cur;
	
	data[0] = *pbuf;
	data[1] = *(pbuf+1);
	data[2] = *(pbuf+2);
	data[3] = *(pbuf+3);

	data[4] = *vbuf;
	data[5] = *(vbuf+1);
	
	data[6] = *ibuf;
	data[7] = *(ibuf+1);
	
	fdcan2_send_data(hcan, id, data, 8);
}
void dm_motor_ctrl_send(FDCAN_HandleTypeDef* hcan, motor_t *motor)
{
	switch(motor->ctrl.mode)
	{
		case mit_mode:
			mit_ctrl(hcan, motor, motor->id, motor->ctrl.pos_set, motor->ctrl.vel_set, motor->ctrl.kp_set, motor->ctrl.kd_set, motor->ctrl.tor_set);
			break;
		case pos_mode:
			pos_ctrl(hcan, motor->id, motor->ctrl.pos_set, motor->ctrl.vel_set);
			break;
		case spd_mode:
			spd_ctrl(hcan, motor->id, motor->ctrl.vel_set);
			break;
		case psi_mode:
			psi_ctrl(hcan, motor->id,motor->ctrl.pos_set, motor->ctrl.vel_set, motor->ctrl.cur_set);
			break;
	}	
}

