#ifndef __INS_TASK_H
#define __INS_TASK_H
#include "BMI088driver.h"
#define INS_YAW_ADDRESS_OFFSET    0
#define INS_PITCH_ADDRESS_OFFSET  1
#define INS_ROLL_ADDRESS_OFFSET   2


#define INS_GYRO_X_ADDRESS_OFFSET 0
#define INS_GYRO_Y_ADDRESS_OFFSET 1
#define INS_GYRO_Z_ADDRESS_OFFSET 2


#define INS_ACCEL_X_ADDRESS_OFFSET 0
#define INS_ACCEL_Y_ADDRESS_OFFSET 1
#define INS_ACCEL_Z_ADDRESS_OFFSET 2

#define INS_MAG_X_ADDRESS_OFFSET 0
#define INS_MAG_Y_ADDRESS_OFFSET 1
#define INS_MAG_Z_ADDRESS_OFFSET 2

#define OX -0.022015f
#define OY -0.021648f
#define OZ 0.035896f

#define FRX 9.688571f
#define FRY 9.744317f
#define FRZ 9.782931f

float* get_INS_angle(uint8_t offset);
const bmi088_real_data_t* get_INS_data_point(void);
void imu_offset_accquier(float cali_offset[3]);
void imu_offset_remove(float gyro[3],float cali_offset[3]);
void get_angle(float q[4], float *yaw, float *pitch, float *roll);
static void imu_acc_calibrate(float acc[3]);
#endif
