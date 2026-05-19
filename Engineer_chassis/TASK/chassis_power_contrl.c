#include "chassis_power_contrl.h"
#include "arm_math.h"
#include "chassis_task.h"


void chassis_power_control_fun(chassis_move_t *chassis_power_control)
{
	float chassis_max_power = 115.0f;
	float initial_give_3508_power[4]; // initial power from PID calculation
    float initial_give_6020_power[4];
	float initial_total_power = 0.0f;
	float scaled_give_power[4];
    
//3508
	float toque_coefficient = 2.55644633507e-6f; // (20/16384)*(0.3)*(1/15)/9.55
	float a = 1.23e-07;						 // k1
	float k2 = 1.453e-07;					 // k2
	float constant = 4.081f;
//6020
    float Ct=1.42074505071e-5f;
    float A=1.318e-07;
    float K2=1.722e-07;
    float Constant=1.12915f;

	for (uint8_t i = 0; i < 4; i++) // first get all the initial motor power and total motor power
	{
		initial_give_3508_power[i] = chassis_power_control->chassis_drive_speed_pid[i].out * toque_coefficient * chassis_power_control->motor_chassis[i].chassis_motor_measure->speed_rpm +
								k2 * chassis_power_control->motor_chassis[i].chassis_motor_measure->speed_rpm * chassis_power_control->motor_chassis[i].chassis_motor_measure->speed_rpm +
								a * chassis_power_control->chassis_drive_speed_pid[i].out * chassis_power_control->chassis_drive_speed_pid[i].out + constant;

		if (initial_give_3508_power[i] < 0) // negative power not included (transitory)
			continue;
		initial_total_power += initial_give_3508_power[i];
	}
    for(uint8_t i=0;i<4;i++)
    {
        initial_give_6020_power[i] = chassis_power_control->chassis_course_speed_pid[i].out * Ct * chassis_power_control->motor_chassis[i+4].chassis_motor_measure->speed_rpm +
								K2 * chassis_power_control->motor_chassis[i+4].chassis_motor_measure->speed_rpm * chassis_power_control->motor_chassis[i+4].chassis_motor_measure->speed_rpm +
								A * chassis_power_control->chassis_course_speed_pid[i].out * chassis_power_control->chassis_course_speed_pid[i].out + Constant;

		if (initial_give_6020_power[i] < 0) // negative power not included (transitory)
			continue;
		initial_total_power += initial_give_6020_power[i];
    }

	if (initial_total_power > chassis_max_power) // determine if larger than max power
	{
		float power_scale = chassis_max_power/initial_total_power;//ºã´óÓÚ0
		for (uint8_t i = 0; i < 4; i++)
		{
			scaled_give_power[i] = initial_give_3508_power[i] * power_scale; // get scaled power
			if (scaled_give_power[i] < 0)
			{
				continue;
			}

			float b = toque_coefficient * chassis_power_control->motor_chassis[i].chassis_motor_measure->speed_rpm;
			float c = k2 * chassis_power_control->motor_chassis[i].chassis_motor_measure->speed_rpm * chassis_power_control->motor_chassis[i].chassis_motor_measure->speed_rpm - scaled_give_power[i] + constant;
			float inside = b * b - 4 * a * c;

			if (inside < 0)
			{
				continue;
			}
			else if (chassis_power_control->chassis_drive_speed_pid[i].out > 0) // Selection of the calculation formula according to the direction of the original moment
			{
				float temp = (-b + sqrt(inside)) / (2 * a);
				if (temp > 16000)
				{
					chassis_power_control->chassis_drive_speed_pid[i].out = 16000;
				}
				else
					chassis_power_control->chassis_drive_speed_pid[i].out = temp;
			}
			else
			{
				float temp = (-b - sqrt(inside)) / (2 * a);
				if (temp < -16000)
				{
					chassis_power_control->chassis_drive_speed_pid[i].out = -16000;
				}
				else
					chassis_power_control->chassis_drive_speed_pid[i].out = temp;
			}
		}
        for(uint8_t i=0;i<4;i++)
        {
            scaled_give_power[i] = initial_give_6020_power[i] * power_scale; // get scaled power
			if (scaled_give_power[i] < 0)
			{
				continue;
			}

			float B = Ct * chassis_power_control->motor_chassis[i+4].chassis_motor_measure->speed_rpm;
			float C = K2 * chassis_power_control->motor_chassis[i+4].chassis_motor_measure->speed_rpm * chassis_power_control->motor_chassis[i+4].chassis_motor_measure->speed_rpm - scaled_give_power[i] + Constant;
			float delta = B * B - 4 * A * C;

			if (delta < 0)
			{
				continue;
			}
			else if (chassis_power_control->chassis_course_speed_pid[i].out > 0) // Selection of the calculation formula according to the direction of the original moment
			{
				float Temp = (-B + sqrt(delta)) / (2 * A);
				if (Temp > 16000)
				{
					chassis_power_control->chassis_course_speed_pid[i].out = 16000;
				}
				else
					chassis_power_control->chassis_course_speed_pid[i].out = Temp;
			}
			else
			{
				float Temp = (-B - sqrt(delta)) / (2 * A);
				if (Temp < -16000)
				{
					chassis_power_control->chassis_course_speed_pid[i].out = -16000;
				}
				else
					chassis_power_control->chassis_course_speed_pid[i].out = Temp;
			}
        }
	}
}

