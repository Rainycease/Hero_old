#include "chassis_power_control.h"
extern data_motor_t data_motor;
extern data_referee_t data_referee;
extern pid_type_def chassis_pid_buffer;

float initial_power[4]; 
float initial_power_total = 0;
float scaled_power[4];

void chassis_power_control(int16_t motor_I[])
{
    int battery_power_limit = 40;
    // battery_power_limit = data_referee.GameRobotState.chassis_power_limit;
    int energy_buffer = data_referee.PowerHeatData.buffer_energy; // 缓冲区剩余能量

    float power_max = 0; // 底盘最大功率
    float battery_power = 0; // 计划取用的电池功率
    initia230l_power[4]; 
    initial_power_total = 0;
    scaled_power[4];

    float toque_coefficient = 1.99688994e-6f; // (20/16384)*0.3*(187/3591)/9.55
    float a = 1.23e-07; // k1
    float k2 = 1.453e-07; // k2
    float constant = 4.081f;

    float power_adjust_value = PID_Calc(&chassis_pid_buffer , energy_buffer , 30 , 0);

    battery_power = battery_power_limit - power_adjust_value;
    
    power_max = battery_power;

    for (uint8_t i = 0; i < 4; i++) // first get all the initial motor power and total motor power
	{
		initial_power[i] = motor_I[i] * toque_coefficient * data_motor.Chassis_motor_measure[i].speed_rpm +
								k2 * data_motor.Chassis_motor_measure[i].speed_rpm * data_motor.Chassis_motor_measure[i].speed_rpm +
								a * motor_I[i] * motor_I[i] + constant;

		if (initial_power[i] < 0) // negative power not included (transitory)
			continue;
		initial_power_total += initial_power[i];
	}
    
    if (initial_power_total > power_max) // determine if larger than max power
	{
		float power_scale = power_max / initial_power_total;
		for (uint8_t i = 0; i < 4; i++)
		{
			scaled_power[i] = initial_power[i] * power_scale; // get scaled power
			if (scaled_power[i] < 0)
			{
				continue;
			}

			float b = toque_coefficient * data_motor.Chassis_motor_measure[i].speed_rpm;
			float c = k2 * data_motor.Chassis_motor_measure[i].speed_rpm * data_motor.Chassis_motor_measure[i].speed_rpm - scaled_power[i] + constant;
			float inside = b * b - 4 * a * c;

			if (inside < 0)
			{
				continue;
			}
			else if (motor_I[i] > 0) // Selection of the calculation formula according to the direction of the original moment
			{
				float temp = (-b + sqrt(inside)) / (2 * a);
				if (temp > 16000)
				{
					motor_I[i] = 16000;
				}
				else
					motor_I[i] = temp;
			}
			else
			{
				float temp = (-b - sqrt(inside)) / (2 * a);
				if (temp < -16000)
				{
					motor_I[i] = -16000;
				}
				else
					motor_I[i] = temp;
			}
		}
	}
}