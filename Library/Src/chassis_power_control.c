#include "chassis_power_control.h"
#include "wheel_relation.h"
#include "motor.h"
#include "referee.h"

extern data_motor_t data_motor;
extern data_referee_t data_referee;

ChassisTelemetry chassis_telemetry;
static WheelPI wheel;
static BufferPI buffer;

/* Untuned examples. Current is in DJ units. */
static const WheelConfig k = {
    .kp = 1.5f, .ki = 2.0f, .decay = 4.0f,
    .i_rel = 4500.0f, .i_integral = 1200.0f,
    .reverse_rpm = 30.0f, .k_brake = 1.5f, .i_brake = 5000.0f
};
static const BufferConfig g = {
    .target_j = 30.0f, .kp = 1.2f, .ki = 0.5f, .max_cut_w = 20.0f
};

void Chassis_RelationReset(void)
{
    wheel = (WheelPI){0};
}

void Chassis_PowerReset(void)
{
    Chassis_RelationReset();
    buffer = (BufferPI){0};
    chassis_telemetry = (ChassisTelemetry){0};
}

void Chassis_PowerStep(float x, float y, float yaw, int zero_ecd, int yaw_ecd,
                       float dt_s, int16_t motor_I[4])
{
    float mix[4], rpm[4], out[4];
    float throttle = wr_mix(x, y, yaw, zero_ecd, yaw_ecd, mix);
    for (int i = 0; i < 4; ++i) {
        rpm[i] = (float)data_motor.Chassis_motor_measure[i].speed_rpm;
        motor_I[i] = 0;
    }
    const float limit_w = 40.0f;
    float joules = (float)data_referee.PowerHeatData.buffer_energy;
    if (!(dt_s > 0.0f && dt_s <= 0.05f)) {
        Chassis_PowerReset();
        return;
    }
    float budget;
    if (referee_buffer_online()) {
        budget = wr_buffer(&buffer, &g, limit_w, joules, dt_s, throttle > 0.0f);
    } else {
        /* 缺少有效的 0x0202 时按保守预算运行，不对陈旧数据积分。 */
        budget = buffer.cap_w = limit_w - g.max_cut_w;
    }
    wr_step(&wheel, &k, mix, rpm, throttle, budget, dt_s, 1, out);
    for (int i = 0; i < 4; ++i) motor_I[i] = (int16_t)out[i];
    chassis_telemetry = (ChassisTelemetry){
        .relation_error_rpm = wheel.error_norm,
        .integral_norm = sqrtf(wr_dot(wheel.iz, wheel.iz)),
        .budget_w = budget,
        .model_w = wr_watts(rpm, out),
        .energy_j = joules,
        .drive_cmd = wheel.drive,
        .correction_scale = wheel.scale,
        .power_goal_w = wheel.goal_w
    };
}

/* 保留通用 DJ_124_ctrl_vel 的限功率兼容入口。仅缩放一次，不更新 PI。 */
void chassis_power_control(int16_t motor_I[4])
{
    float rpm[4], cmd[4], zero[4] = {0};
    for (int i = 0; i < 4; ++i) {
        rpm[i] = data_motor.Chassis_motor_measure[i].speed_rpm;
        cmd[i] = motor_I[i];
    }
    float cap = buffer.cap_w;
    float scale = wr_watts(rpm, zero) <= cap ? wr_fit(zero, cmd, 1.0f, cap, rpm) : 0.0f;
    for (int i = 0; i < 4; ++i) motor_I[i] = (int16_t)wr_cmd(cmd[i] * scale);
}
