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

static void Rpm_Calc(int16_t speed_x , int16_t speed_y , int16_t speed_yaw , float rpm[4])
{
    float d_ecd = (float)(ecd_zero - data_motor.Yaw_motor_measure[0].ecd);
    if(d_ecd >=  4096.0f) d_ecd -= 8192.0f;
    if(d_ecd <  -4096.0f) d_ecd += 8192.0f;
    float d_rad = d_ecd * (6.2831853f / 8192.0f); 

    float vx_body = (float)speed_x * cosf(d_rad) - (float)speed_y * sinf(d_rad);
    float vy_body = (float)speed_x * sinf(d_rad) + (float)speed_y * cosf(d_rad);

    float vmax = 0.0f;
    float RPM_Free = DJ_RPM_MAX - fabsf(speed_yaw);
    if (RPM_Free < 0.0f) RPM_Free = 0.0f;
    
    rpm[0] = (vx_body + vy_body);//电机2，3反向安装
    rpm[1] = -(vx_body - vy_body);
    rpm[2] = -(vx_body + vy_body);
    rpm[3] = (vx_body - vy_body);
    for (int i=0; i<4; i++){
        float absvel = fabsf(rpm[i]);
        if(absvel > vmax) vmax = absvel;
    }
    float k = (vmax > RPM_Free) ? (RPM_Free/vmax) : 1.0f;
    for (int i=0; i<4; i++){
        rpm[i] *= k;
    }
    rpm[0] += (speed_yaw);
    rpm[1] += -(-speed_yaw);
    rpm[2] += -(-speed_yaw);
    rpm[3] += (speed_yaw);
}

static void Rpm_Calc_Spinner(int16_t speed_x , int16_t speed_y , int16_t speed_yaw , float rpm[4])
{
    int t = abs(speed_x + speed_y);
    if(t>DJ_RPM_MAX){
        float k = DJ_RPM_MAX / t;
        speed_x *= k;
        speed_y *= k;
    }

    float d_ecd = (float)(ecd_zero - data_motor.Yaw_motor_measure[0].ecd);
    if(d_ecd >=  4096.0f) d_ecd -= 8192.0f;
    if(d_ecd <  -4096.0f) d_ecd += 8192.0f;
    float d_rad = d_ecd * (6.2831853f / 8192.0f); 

    float vx_body = (float)speed_x * cosf(d_rad) - (float)speed_y * sinf(d_rad);
    float vy_body = (float)speed_x * sinf(d_rad) + (float)speed_y * cosf(d_rad);

    float RPM_Free = DJ_RPM_MAX - fabsf(speed_yaw);
    if (RPM_Free < 0.0f) RPM_Free = 0.0f;
    
    rpm[0] = (vx_body + vy_body);//电机2，3反向安装
    rpm[1] = -(vx_body - vy_body);
    rpm[2] = -(vx_body + vy_body);
    rpm[3] = (vx_body - vy_body);

    float k = (RPM_Free/DJ_RPM_MAX);
    for (int i=0; i<4; i++){
        rpm[i] *= k;
    }
    rpm[0] += (speed_yaw);
    rpm[1] += -(-speed_yaw);
    rpm[2] += -(-speed_yaw);
    rpm[3] += (speed_yaw);
}
//上面是新版本，x轴正向为云台正向，有机会调车再启用

void Chassis_Task()
{
    float rpm[4]={0,0,0,0};

    int vel_x[2],vel_y[2];

    PID_init(&chassis_pid_vel[0],PID_Vel_KP,PID_Vel_KI,PID_Vel_KD,PID_Vel_I_MAX,PID_Vel_OUT_MAX);
    PID_init(&chassis_pid_vel[1],PID_Vel_KP,PID_Vel_KI,PID_Vel_KD,PID_Vel_I_MAX,PID_Vel_OUT_MAX);
    PID_init(&chassis_pid_vel[2],PID_Vel_KP,PID_Vel_KI,PID_Vel_KD,PID_Vel_I_MAX,PID_Vel_OUT_MAX);
    PID_init(&chassis_pid_vel[3],PID_Vel_KP,PID_Vel_KI,PID_Vel_KD,PID_Vel_I_MAX,PID_Vel_OUT_MAX);
    PID_init(&chassis_pid_follow , 3 , 10 , 0 , 0 , 1500);//控制edc差值to需要的转速,所需输出值为转速
    PID_init(&chassis_pid_buffer , 1 , 0.1 , 0 , 10 , 0);//控制缓冲区能量差值to底盘功率增减,输出值为功率

    vel_x[0] = 0;
    vel_y[0] = 0;

    while(1)
    {
        vel_x[1] = vel_x[0];
        vel_y[1] = vel_y[0];
        vel_x[0] = data_rc.speed_x*50;
        vel_y[0] = data_rc.speed_y*50;

        if(abs(vel_x[0] - vel_x[1])>75){
            if(vel_x[0] > vel_x[1]) vel_x[0] = vel_x[1]+75;
            else vel_x[0] = vel_x[1]-75;
        }

        if(abs(vel_y[0] - vel_y[1])>75){
            if(vel_y[0] > vel_y[1]) vel_y[0] = vel_y[1]+75;
            else vel_y[0] = vel_y[1]-75;
        }


        switch (data_rc.status_chassis)
        {
        case 0://断电状态
        {
            DJ_124_ctrl(&hcan1,Chassis_CtrlID,0,0,0,0);
            break;
        }
        case 1://跟随状态
        {
            int speed_yaw = (data_rc.speed_yaw / 100.0 * follow_feedforward) + (int16_t)PID_Calc(&chassis_pid_follow , data_motor.Yaw_motor_measure[0].ecd , ecd_zero , 8192);
            // if(fabsf(ecd_zero - data_motor.Yaw_motor_measure[0].ecd)<30) speed_yaw = 0;

            // int speed_yaw = 0;

            Rpm_Calc(vel_x[0] , vel_y[0] , speed_yaw , rpm);

            DJ_124_ctrl_vel(&hcan1,Chassis_CtrlID,chassis_pid_vel,data_motor.Chassis_motor_measure,rpm[0],rpm[1],rpm[2],rpm[3]);
            break;
        }
        case 2://小陀螺状态
        {
            int16_t speed_yaw = 2500;

            Rpm_Calc_Spinner(vel_x[0] , vel_y[0] , speed_yaw , rpm);

            DJ_124_ctrl_vel(&hcan1,Chassis_CtrlID,chassis_pid_vel,data_motor.Chassis_motor_measure,rpm[0],rpm[1],rpm[2],rpm[3]);//直接截断成int16_t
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