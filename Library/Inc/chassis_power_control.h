#ifndef CHASSIS_POWER_CONTROL_H
#define CHASSIS_POWER_CONTROL_H

#include <stdint.h>

typedef struct {
    float relation_error_rpm;
    float integral_norm;
    float budget_w;
    float model_w;
    float energy_j;
    float drive_cmd;
    float correction_scale;
    float power_goal_w;
} ChassisTelemetry;

extern ChassisTelemetry chassis_telemetry;

void Chassis_PowerReset(void);
void Chassis_RelationReset(void);
void Chassis_PowerStep(float x, float y, float yaw, int zero_ecd, int yaw_ecd,
                       float dt_s, int16_t motor_I[4]);
/* 仅供旧的通用速度接口使用，新的底盘任务不再调用。 */
void chassis_power_control(int16_t motor_I[4]);

#endif
