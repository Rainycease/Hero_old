#include "Gimbal.h"

extern data_rc_t data_rc;
extern data_motor_t data_motor;
extern data_ins_t data_ins;
extern data_g2c_gimbal_t data_g2c_gimbal;
extern data_g2c_chassis_t data_g2c_chassis;
extern data_c2g_gimbal_t data_c2g_gimbal;
extern data_referee_t data_referee;

pid_type_def yaw_pid_vel[4];
pid_type_def yaw_pid_pos[4];

void Gimbal_Task()
{
    PID_init(&yaw_pid_vel[0],PID_Vel_KP,PID_Vel_KI,PID_Vel_KD,PID_Vel_I_MAX,PID_Vel_OUT_MAX);
    PID_init(&yaw_pid_pos[0],PID_Pos_KP,PID_Pos_KI,PID_Pos_KD,PID_Pos_I_MAX,PID_Pos_OUT_MAX);

    while(1)
    {   
        switch (data_rc.status_gimbal)
        {
        case 0://断电状态
        {
            DJ_124_ctrl(&hcan1,Gimbal_CtrlID,0,0,0,0);
            break;
        }
        case 1://跟随状态
        {
            float yaw_vel_target = PID_Calc(&yaw_pid_pos[0],data_ins.yaw, data_rc.angle_yaw, 360);

            // float yaw_vel_target = (data_rc.speed_yaw)*300/1500;

            int16_t yaw_voltage = (int16_t)PID_Calc(&yaw_pid_vel[0],data_motor.Yaw_motor_measure[0].speed_rpm,yaw_vel_target, 0);

            DJ_124_ctrl(&hcan1, Gimbal_CtrlID, yaw_voltage, 0, 0, 0);
            break;
        }
        case 2://小陀螺状态
        {
            float yaw_vel_target = PID_Calc(&yaw_pid_pos[0],data_ins.yaw, data_rc.angle_yaw, 360);

            int16_t yaw_voltage = (int16_t)PID_Calc(&yaw_pid_vel[0],data_motor.Yaw_motor_measure[0].speed_rpm,yaw_vel_target, 0);
            
            DJ_124_ctrl(&hcan1, Gimbal_CtrlID, yaw_voltage, 0, 0, 0);
            break;
        }
        default:
        {
            DJ_124_ctrl(&hcan1,Gimbal_CtrlID,0,0,0,0);
            break;
        }
        }
        osDelay(5);
    }
}

