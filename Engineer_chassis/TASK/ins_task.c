#include "ins_task.h"
#include "cmsis_os.h"
#include "BMI088driver.h"
#include "MahonyAHRS.h"
#include "FDCAN_user.h"
#include "chassis_task.h"
#include "arm_math.h"
#include "KF.h"

bmi088_real_data_t bmi088_real_data;
float INS_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
float INS_angle[3] = {0.0f, 0.0f, 0.0f};      //euler angle, unit rad.欧拉角 单位 rad
float gyro_offset[3];
float chassis_wz = 0.0f;//底盘角速度

/* 三状态卡尔曼滤波: x = [yaw角(rad), 角速度w(rad/s), 陀螺仪yaw零偏b(rad/s)] */
#define CHASSIS_YAW_KF_DT 0.001f   /* 与INS_task的1ms周期一致 */

static kF_t chassis_yaw_kf;
float chassis_yaw_kf_w = 0.0f;      /* 融合后的底盘角速度 rad/s */
float chassis_yaw_kf_bias = 0.0f;   /* 融合后的陀螺仪yaw零偏 rad/s */

extern motor_measure_t motor_drive[4];
extern chassis_move_t chassis_move;

void imu_offset_accquier(float cali_offset[3]);
void imu_offset_remove(float gyro[3],float cali_offset[3]);
void get_angle(float q[4], float *yaw, float *pitch, float *roll);
static void imu_acc_calibrate(float acc[3]);
static float chassis_wz_caculate(chassis_move_t*chassis,motor_measure_t*drive_motor);//轮速估计角速度
static void chassis_yaw_kf_init(void);
static void chassis_yaw_kf_update(float gyro_z, float wheel_wz);


void INS_task(void const * argument)
{
    while(BMI088_init())
    {
        osDelay(10);
    }
    BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
    imu_offset_accquier(gyro_offset);//计算陀螺仪零漂
    chassis_yaw_kf_init();//初始化yaw角卡尔曼滤波
    
    while(1) {
    chassis_wz = chassis_wz_caculate(&chassis_move,motor_drive);
    BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
    imu_offset_remove(bmi088_real_data.gyro,gyro_offset);
    imu_acc_calibrate(bmi088_real_data.accel);
    MahonyAHRSupdateIMU(INS_quat,bmi088_real_data.gyro[0],bmi088_real_data.gyro[1],bmi088_real_data.gyro[2],bmi088_real_data.accel[0],bmi088_real_data.accel[1],bmi088_real_data.accel[2]);
	get_angle(INS_quat, bmi088_real_data.INS_angle + INS_YAW_ADDRESS_OFFSET, bmi088_real_data.INS_angle + INS_PITCH_ADDRESS_OFFSET, bmi088_real_data.INS_angle + INS_ROLL_ADDRESS_OFFSET);
		
      //转换成度
		for(uint8_t i=0;i<3;i++)
		{
			bmi088_real_data.INS_angle[i]*=57.2957795f;
		}		

		bmi088_real_data.INS_angle[1] *= -1.0f;

		/* 陀螺仪与轮速融合，用KF解算出的yaw覆盖Mahony的yaw（pitch/roll仍用Mahony） */
		chassis_yaw_kf_update(bmi088_real_data.gyro[2], chassis_wz);
        osDelay(1);
    }
}



void get_angle(float q[4], float *yaw, float *pitch, float *roll)
{
    *yaw = atan2f(2.0f*(q[0]*q[3]+q[1]*q[2]), 2.0f*(q[0]*q[0]+q[1]*q[1])-1.0f);
    *pitch = asinf(-2.0f*(q[1]*q[3]-q[0]*q[2]));
    *roll = atan2f(2.0f*(q[0]*q[1]+q[2]*q[3]),2.0f*(q[0]*q[0]+q[3]*q[3])-1.0f);
}



void imu_offset_accquier(float cali_offset[3])
{
	uint16_t sap_num = 3000;//25000

	cali_offset[0]=0;
	cali_offset[1]=0;
	cali_offset[2]=0;

	for(uint16_t i = 0;i < sap_num; i++)
	{
		BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
		cali_offset[0] += bmi088_real_data.gyro[0];
		cali_offset[1] += bmi088_real_data.gyro[1];
		cali_offset[2] += bmi088_real_data.gyro[2];
        osDelay(1);
	}
	cali_offset[0] /= sap_num;
	cali_offset[1] /= sap_num;
	cali_offset[2] /= sap_num;
}

void imu_offset_remove(float gyro[3],float cali_offset[3])
{
	gyro[0] -= cali_offset[0];
	gyro[1] -= cali_offset[1];
	gyro[2] -= cali_offset[2];
}

static void imu_acc_calibrate(float acc[3])
{
    acc[0] = (acc[0] - OX) / FRX * 9.81;
    acc[1] = (acc[1] - OY) / FRY * 9.81;
    acc[2] = (acc[2] - OZ) / FRZ * 9.81;
}
static void chassis_yaw_kf_init(void)
{
    KF_Init(&chassis_yaw_kf, 3, 0, 2);      /* 3个状态, 无控制量, 2个量测 */
    chassis_yaw_kf.UseAutoAdjustment = 0;   /* 固定H/R，不做量测自动重构 */

    /* 状态 x = [yaw, w, b]
       F = [1 dt  0; 
            0  1  0;
            0  0  1] */
    chassis_yaw_kf.F_data[0] = 1.0f;
    chassis_yaw_kf.F_data[1] = CHASSIS_YAW_KF_DT;
    chassis_yaw_kf.F_data[2] = 0.0f;
    chassis_yaw_kf.F_data[3] = 0.0f;
    chassis_yaw_kf.F_data[4] = 1.0f;
    chassis_yaw_kf.F_data[5] = 0.0f;
    chassis_yaw_kf.F_data[6] = 0.0f;
    chassis_yaw_kf.F_data[7] = 0.0f;
    chassis_yaw_kf.F_data[8] = 1.0f;

    /* 量测: z1 = 陀螺仪 = w + b ; z2 = 轮速 = w
       H = [0 1 1; 0 1 0] */
    chassis_yaw_kf.H_data[0] = 0.0f;
    chassis_yaw_kf.H_data[1] = 1.0f;
    chassis_yaw_kf.H_data[2] = 1.0f;
    chassis_yaw_kf.H_data[3] = 0.0f;
    chassis_yaw_kf.H_data[4] = 1.0f;
    chassis_yaw_kf.H_data[5] = 0.0f;

    /* Q = diag(角度, 角速度, 零偏) */
    chassis_yaw_kf.Q_data[0] = 1e-12f;
    chassis_yaw_kf.Q_data[4] = 1e-5f;
    chassis_yaw_kf.Q_data[8] = 1e-8f;

    /* R = diag(陀螺仪, 轮速) */
    chassis_yaw_kf.R_data[0] = 1e-4f;
    chassis_yaw_kf.R_data[3] = 1e-2f;

    /* 初始协方差 P0 = diag(1, 0.01, 0.01) */
    chassis_yaw_kf.P_data[0] = 1.0f;
    chassis_yaw_kf.P_data[4] = 1e-2f;
    chassis_yaw_kf.P_data[8] = 1e-2f;
}

static void chassis_yaw_kf_update(float gyro_z, float wheel_wz)
{
    float yaw = 0.0f;

    chassis_yaw_kf.MeasuredVector[0] = gyro_z;      /* 陀螺仪 = w + b */
    chassis_yaw_kf.MeasuredVector[1] = wheel_wz;    /* 轮速   = w */

    Kalman_Filter_Update(&chassis_yaw_kf);

    /* yaw限制在±PI，保证滤波状态有界 */
    yaw = chassis_yaw_kf.FilteredValue[0];
    while (yaw > PI)
    {
        yaw -= 2.0f * PI;
    }
    while (yaw < -PI)
    {
        yaw += 2.0f * PI;
    }
    chassis_yaw_kf.FilteredValue[0] = yaw;
    chassis_yaw_kf.xhat_data[0] = yaw;

    chassis_yaw_kf_w = chassis_yaw_kf.FilteredValue[1];
    chassis_yaw_kf_bias = chassis_yaw_kf.FilteredValue[2];

    /* 覆盖Mahony的yaw角，单位换算成度 */
    bmi088_real_data.INS_angle[INS_YAW_ADDRESS_OFFSET] = yaw * 57.2957795f;
}

static float chassis_wz_caculate(chassis_move_t*chassis,motor_measure_t*drive_motor)
{
    float Wz = 0.0f,V_wheel[4],Theta[4],wz[4];//轮速m/s,角度rad
    Theta[0] = Angle_Limit(chassis->course_angle[0]-135.0f,360)*(PI/180.0f);
    Theta[1] = Angle_Limit(chassis->course_angle[1]+135.0f,360)*(PI/180.0f);
    Theta[2] = Angle_Limit(chassis->course_angle[2]+45.0f,360)*(PI/180.0f);
    Theta[3] = Angle_Limit(chassis->course_angle[3]-45.0f,360)*(PI/180.0f);
    for(uint8_t i = 0; i < 4; i++) {
        V_wheel[i] = ((float)drive_motor[i].speed_rpm/14.0f)*0.1047f*WHEEL_HALF_SIZE;
        wz[i] = V_wheel[i]*arm_sin_f32(Theta[i])/0.37f;
        Wz += wz[i];
    }
    return Wz/4.0f;
}

float* get_INS_angle(uint8_t offset)
{
	return &bmi088_real_data.INS_angle[(offset & 0x03)];
}

const  bmi088_real_data_t* get_INS_data_point(void)
{
	return &bmi088_real_data;
}
