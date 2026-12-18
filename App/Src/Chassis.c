#include "Chassis.h"
#include "can.h"
#include "motor.h"
#include "remote_control.h"
#include "chassis_power_control.h"
#include "wheel_relation.h"
#include "referee.h"
#include "FreeRTOS.h"
#include "task.h"

extern data_rc_t data_rc;
extern data_motor_t data_motor;
extern data_referee_t data_referee;

ChassisTelemetry chassis_telemetry;
static ChassisController controller;

static float rc_axis(int16_t value)
{
    float x = wr_clamp((float)value, -100.0f, 100.0f);
    float mag = fmaxf(0.0f, fabsf(x) - CHASSIS_RC_DEAD);
    return copysignf(mag / (100.0f - CHASSIS_RC_DEAD), x);
}

static int fresh(const motor_measure_DJ_t *motor)
{
    uint32_t stamp = motor->updated_ms;
    return stamp != 0U && HAL_GetTick() - stamp <= CHASSIS_MOTOR_TIMEOUT_MS;
}

static int feedback_ready(void)
{
    for (int i = 0; i < 4; ++i)
        if (!fresh(&data_motor.Chassis_motor_measure[i])) return 0;
    return fresh(&data_motor.Yaw_motor_measure[0]);
}

/* 跟随与小陀螺只负责生成输入，控制器看不到档位。 */
static ChassisRequest motion_request(unsigned mode, int ecd, float dt)
{
    static float x, y;
    if (mode == 0) {
        x = y = 0.0f;
        return (ChassisRequest){0};
    }
    const float step = CHASSIS_XY_SLEW * dt;
    x += wr_clamp(rc_axis(data_rc.speed_x) - x, -step, step);
    y += wr_clamp(rc_axis(data_rc.speed_y) - y, -step, step);

    int heading = wr_heading(CHASSIS_ECD_ZERO, ecd);
    float yaw = CHASSIS_SPIN;
    if (mode == 1) {
        float turn = wr_clamp(CHASSIS_FOLLOW_KP * heading,
                              -CHASSIS_FOLLOW_MAX, CHASSIS_FOLLOW_MAX);
        if (fabsf((float)heading) <= CHASSIS_FOLLOW_DEAD_ECD) turn = 0.0f;
        yaw = turn + CHASSIS_FOLLOW_FF * rc_axis(data_rc.speed_yaw);
    }
    return wr_request(x, y, yaw, heading);
}

void Chassis_Task(void const *argument)
{
    (void)argument;
    const TickType_t period = pdMS_TO_TICKS(5);
    TickType_t wake = xTaskGetTickCount();
    TickType_t last = wake - period;

    for (;;) {
        TickType_t now = xTaskGetTickCount();
        float dt = (float)(now - last) / (float)configTICK_RATE_HZ;
        last = now;
        int16_t cmd[4] = {0};
        unsigned mode = data_rc.status_chassis;
        const int ecd = data_motor.Yaw_motor_measure[0].ecd;
        if (dt <= 0.0f || dt > 0.05f) {
            mode = 0;
            wake = now;
        }
        if ((mode != 1 && mode != 2) || !feedback_ready() || ecd >= 8192)
            mode = 0;

        ChassisRequest request = motion_request(mode, ecd, dt);
        if (mode == 0) {
            controller = (ChassisController){0};
        } else {
            ChassisFeedback fb;
            for (int i = 0; i < 4; ++i)
                fb.rpm[i] = data_motor.Chassis_motor_measure[i].speed_rpm;
            fb.energy_j = data_referee.PowerHeatData.buffer_energy;
            fb.buffer_online = referee_buffer_online();
            Chassis_Control(&controller, &chassis_defaults, request, &fb, dt, cmd);
        }
        chassis_telemetry = controller.telemetry;
        /* 包括停机在内，每周期只发一帧 0x200。 */
        DJ_124_ctrl(&hcan1, Chassis_CtrlID, cmd[0], cmd[1], cmd[2], cmd[3]);
        vTaskDelayUntil(&wake, period);
    }
}
