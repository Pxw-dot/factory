#ifndef _MOTORTASK_H_
#define _MOTORTASK_H_

#include "FreeRTOS.h"
#include "main.h"
#include "cmsis_os.h"
#include "CAN_receive.h"
#include "bsp_can.h"
#include "bsp_rc.h"
#include "remote_control.h"
#include "pid.h"

#define PI 3.14159265358979f

//yaw---3508
#define J1_Speed_Kp 0
#define J1_Speed_Ki 0
#define J1_Speed_Kd 0
#define J1_Speed_Max_Iout 0
#define J1_Speed_Max_Out 16384

#define J1_Location_Kp 0
#define J1_Location_Ki 0
#define J1_Location_Kd 0
#define J1_Location_Max_Iout 0
#define J1_Location_Max_Out 16384

//pitch1---6020
#define J2_Speed_Kp 0
#define J2_Speed_Ki 0
#define J2_Speed_Kd 0
#define J2_Speed_Max_Iout 0
#define J2_Speed_Max_Out 16384

#define J2_Location_Kp 0
#define J2_Location_Ki 0
#define J2_Location_Kd 0
#define J2_Location_Max_Iout 0
#define J2_Location_Max_Out 16384

//pitch2---6020
#define J3_Speed_Kp 2
#define J3_Speed_Ki 0
#define J3_Speed_Kd 0
#define J3_Speed_Max_Iout 0
#define J3_Speed_Max_Out 16384

#define J3_Location_Kp 0
#define J3_Location_Ki 0
#define J3_Location_Kd 0
#define J3_Location_Max_Iout 0
#define J3_Location_Max_Out 16384

//roll1---3508
#define J4_Speed_Kp 4
#define J4_Speed_Ki 0
#define J4_Speed_Kd 0
#define J4_Speed_Max_Iout 0
#define J4_Speed_Max_Out 16384

#define J4_Location_Kp 0
#define J4_Location_Ki 0
#define J4_Location_Kd 0
#define J4_Location_Max_Iout 0
#define J4_Location_Max_Out 16384

//pitch3---3508
#define J5_Speed_Kp 4
#define J5_Speed_Ki 0
#define J5_Speed_Kd 0
#define J5_Speed_Max_Iout 0
#define J5_Speed_Max_Out 16384

#define J5_Location_Kp 0
#define J5_Location_Ki 0
#define J5_Location_Kd 0
#define J5_Location_Max_Iout 0
#define J5_Location_Max_Out 16384

//roll2---3508
#define J6_Speed_Kp 5
#define J6_Speed_Ki 0
#define J6_Speed_Kd 0
#define J6_Speed_Max_Iout 0
#define J6_Speed_Max_Out 16384

#define J6_Location_Kp 0
#define J6_Location_Ki 0
#define J6_Location_Kd 0
#define J6_Location_Max_Iout 0
#define J6_Location_Max_Out 16384



#endif 

