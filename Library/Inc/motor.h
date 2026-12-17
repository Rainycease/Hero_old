#ifndef MOTOR_H
#define MOTOR_H
#include "main.h"
#include "chassis_power_control.h"
#include "PID.h"
/*电机控制ID*/
#define Chassis_CtrlID 0x200
#define Gimbal_CtrlID 0x1ff
/*电机控制ID*/

/*电机反馈ID*/
#define Chassis_M1_ID       0x201
#define Chassis_M2_ID       0x202
#define Chassis_M3_ID       0x203
#define Chassis_M4_ID       0x204
#define Yaw_ID              0x205
/*电机反馈ID*/

/*电机参数最值*/
#define DM_P_MIN -12.5f
#define DM_P_MAX 12.5f
#define DM_V_MIN -30.0f
#define DM_V_MAX 30.0f
#define DM_KP_MIN 0.0f
#define DM_KP_MAX 500.0f
#define DM_KD_MIN 0.0f
#define DM_KD_MAX 5.0f
#define DM_T_MIN -10.0f
#define DM_T_MAX 10.0f
/*电机参数最值*/

/*电机最大转速*/
#define DJ_RPM_MAX 7500.0f


/**
  * @brief                  适用M3508、M2006、GM6020、DM3519
  * @param  ecd             转子编码器角度
  * @param  speed_rpm       当前转速
  * @param  given_current   实际电流
  * @param  temperate       转子温度
  * @param  last_ecd        上一帧编码器角度
  * @param  last_speed      上一帧转速
  */
typedef struct
{
    uint16_t ecd;
    int16_t speed_rpm;
    int16_t given_current;
    uint8_t temperate;
    int16_t last_ecd;
    int16_t last_speed;
    volatile uint32_t updated_ms; /* 最近一帧有效 CAN 反馈 */
}motor_measure_DJ_t;

/**
  * @brief          适用DM4310、DM4340、DM8009、DM3507、DM3510
  * @param id       电机ID
  * @param err      电机报错类型
  * @param pos      电机角度
  * @param vel      电机速度
  * @param tor      电机扭矩
  * @param T_mos    电机驱动温度
  * @param T_Rotor  电机线圈温度
  */
typedef struct
{
    int id;
    int err;
    float pos;
    float vel;
    float tor;
    float T_mos;
    float T_Rotor;
    int p_int;
    int v_int;
    int t_int;
}motor_measure_DM_t;

/**
  * @brief                          电机报文结构体
  * @param Chassis_motor_measure    Chassis电机报文
  * @param Pitch_motor_measure      Pitch电机报文
  * @param Yaw_motor_measure        Yaw电机报文
  * @param Ammo_motor_measure       Ammo电机报文
  * @param Trigger_motor_measure    Trigger电机报文
  */
 typedef struct
 {
    motor_measure_DJ_t Chassis_motor_measure[4];
    motor_measure_DJ_t Yaw_motor_measure[1];
    motor_measure_DJ_t Pitch_motor_measure[1];
    motor_measure_DJ_t Ammo_motor_measure[2];
    motor_measure_DJ_t Trigger_motor_measure[1];
 }data_motor_t;

int float_to_uint(float x , float x_min , float x_max , int bits);
float uint_to_float(int x_int , float x_min , float x_max , int bits);
void canx_send_data(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint32_t len);
void DJ_motor_fbdata(motor_measure_DJ_t *motor , uint8_t *rx_data);
void DJ_124_ctrl(CAN_HandleTypeDef* hcan , uint16_t motor_id , int16_t motor1 , int16_t motor2 , int16_t motor3 , int16_t motor4);
void DJ_124_ctrl_vel(CAN_HandleTypeDef* hcan , uint16_t motor_id , pid_type_def pid_vel[4] , motor_measure_DJ_t motor_measure[4] , int16_t vel1 , int16_t vel2 , int16_t vel3 , int16_t vel4);
void DJ_124_ctrl_pos(CAN_HandleTypeDef* hcan , uint16_t motor_id , pid_type_def pid_pos[4] , pid_type_def pid_vel[4] , motor_measure_DJ_t motor_measure[4] , int16_t pos1 , int16_t pos2 , int16_t pos3 , int16_t pos4);
void DM_motor_fbdata(motor_measure_DM_t *motor , uint8_t *rx_data);
void DM_motor_enable(CAN_HandleTypeDef* hcan , uint16_t motor_id);
void DM_motor_disable(CAN_HandleTypeDef* hcan , uint16_t motor_id);
void DM_motor_zeroset(CAN_HandleTypeDef* hcan , uint16_t motor_id);
void DM_motor_MIT_ctrl(CAN_HandleTypeDef* hcan, uint16_t motor_id, float pos, float vel, float kp, float kd, float torq);
void DM_motor_posvel_ctrl(CAN_HandleTypeDef* hcan , uint16_t motor_id , float pos , float vel);
void DM_motor_vel_ctrl(CAN_HandleTypeDef* hcan , uint16_t motor_id , float vel);

#endif
