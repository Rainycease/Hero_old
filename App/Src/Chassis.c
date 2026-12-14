#include "Chassis.h"

extern data_rc_t data_rc;
extern data_motor_t data_motor;
extern data_ins_t data_ins;
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern data_referee_t data_referee;

extern float initial_power[4]; 
extern float initial_power_total;
extern float scaled_power[4];

pid_type_def chassis_pid_vel[4];
pid_type_def chassis_pid_follow;
pid_type_def chassis_pid_buffer;

void Chassis_Task()
{
    Init();

    while(1)
    {
        switch (data_rc.status_chassis)
        {
        case 0://断电状态
        {
            DJ_124_ctrl(&hcan1,Chassis_CtrlID,0,0,0,0);
            break;
        }
        case 1://跟随状态
        {
            break;
        }
        case 2://小陀螺状态
        {
            break;
        }
        default:
        {
            DJ_124_ctrl(&hcan1,Chassis_CtrlID,0,0,0,0);
            break;
        }
        }
        osDelay(5);
    }
}

static void Init(void)
{
    PID_init(&chassis_pid_vel[0] , PID_Vel_KP , PID_Vel_KI , PID_Vel_KD , PID_Vel_I_MAX , PID_Vel_OUT_MAX);
    PID_init(&chassis_pid_vel[1] , PID_Vel_KP , PID_Vel_KI , PID_Vel_KD , PID_Vel_I_MAX , PID_Vel_OUT_MAX);
    PID_init(&chassis_pid_vel[2] , PID_Vel_KP , PID_Vel_KI , PID_Vel_KD , PID_Vel_I_MAX , PID_Vel_OUT_MAX);
    PID_init(&chassis_pid_vel[3] , PID_Vel_KP , PID_Vel_KI , PID_Vel_KD , PID_Vel_I_MAX , PID_Vel_OUT_MAX);
    PID_init(&chassis_pid_follow , PID_Follow_KP , PID_Follow_KI , PID_Follow_KD , PID_Follow_I_MAX , PID_Follow_OUT_MAX);//error edc → yaw_rpm
    PID_init(&chassis_pid_buffer , PID_Buffer_KP , PID_Buffer_KI , PID_Buffer_KD , PID_Buffer_I_MAX , PID_Buffer_OUT_MAX);//error buffer → chassis_power
}