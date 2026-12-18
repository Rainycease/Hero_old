#ifndef CHASSIS_POWER_CONTROL_H
#define CHASSIS_POWER_CONTROL_H

#include <stdint.h>

/* vx, vy, yaw 只描述底盘坐标系下的混控比例。effort 独立指定可用功率份额。 */
typedef struct {
    float vx, vy, yaw;
    float effort;                         /* 0..1 */
} ChassisRequest;

typedef struct {
    float rpm[4];                         /* 0x201..0x204，有符号 */
    float energy_j;
    int buffer_online;
} ChassisFeedback;

typedef struct {
    float kp, ki, kaw;                    /* 关系 PI 与回算增益 */
    float i_rel, i_integral;              /* 四维向量长度，电调指令单位 */
    float limit_w, target_j, max_cut_w;
    float energy_kp, energy_ki;
} ChassisConfig;

typedef struct {
    float relation_error_rpm;
    float integral_norm;
    float budget_w;
    float model_w;                        /* 原有符号功率模型 */
    float energy_j;
    float drive_cmd;                      /* 最终整数指令在 q 上的投影 */
    float correction_scale;
    float power_goal_w;
    float allocation_w;                   /* 对称分配代价，非实测功率 */
} ChassisTelemetry;

typedef struct {
    float z[4], prev_q[4];
    float cut_i;
    ChassisTelemetry telemetry;
} ChassisController;

extern const ChassisConfig chassis_defaults;

/* 每台底盘独立持有一份零初始化的状态。停机或失联时由任务整体清零。 */
void Chassis_Control(ChassisController *state, const ChassisConfig *cfg,
                     ChassisRequest request, const ChassisFeedback *feedback,
                     float dt, int16_t output[4]);

extern ChassisTelemetry chassis_telemetry;
/* 仅供旧的通用速度接口使用，新的底盘任务不再调用。 */
void chassis_power_control(int16_t motor_I[4]);

#endif
