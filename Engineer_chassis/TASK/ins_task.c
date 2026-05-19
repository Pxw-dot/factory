#include "ins_task.h"
#include "cmsis_os.h"
#include "BMI088driver.h"
#include "MahonyAHRS.h"

bmi088_real_data_t bmi088_real_data;
float INS_quat[4] = {1.0f, 0.0f, 0.0f, 0.0f};
float INS_angle[3] = {0.0f, 0.0f, 0.0f};      //euler angle, unit rad.欧拉角 单位 rad
float gyro_offset[3];
void imu_offset_accquier(float cali_offset[3]);
void imu_offset_remove(float gyro[3],float cali_offset[3]);
void get_angle(float q[4], float *yaw, float *pitch, float *roll);
static void imu_acc_calibrate(float acc[3]);


void INS_task(void const * argument)
{
    while(BMI088_init())
    {
        osDelay(10);
    }
    BMI088_read(bmi088_real_data.gyro, bmi088_real_data.accel, &bmi088_real_data.temp);
    imu_offset_accquier(gyro_offset);//计算陀螺仪零漂
    
    while (1)
  {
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

float* get_INS_angle(uint8_t offset)
{
	return &bmi088_real_data.INS_angle[(offset & 0x03)];
}

const  bmi088_real_data_t* get_INS_data_point(void)
{
	return &bmi088_real_data;
}
