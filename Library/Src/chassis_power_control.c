#include "chassis_power_control.h"
extern data_referee_t data_referee;
extern pid_type_def chassis_pid_buffer;

void chassis_power_control()
{
    int battery_power_limit = 40;
    // battery_power_limit = data_referee.GameRobotState.chassis_power_limit;
    int energy_buffer = data_referee.PowerHeatData.buffer_energy; // 缓冲区剩余能量

    float power_max = 0; // 底盘最大功率
    float battery_power = 0; // 计划取用的电池功率
    float initial_power[4]; 
    float scaled_power[4];

    float toque_coefficient = 1.99688994e-6f; // (20/16384)*0.3*(187/3591)/9.55
    float a = 1.23e-07; // k1
    float k2 = 1.453e-07; // k2
    float constant = 4.081f;

    float power_adjust_value = PID_Calc(&chassis_pid_buffer , energy_buffer , 30 , 0);

    battery_power = battery_power_limit - power_adjust_value;
}