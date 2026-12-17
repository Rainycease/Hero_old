#include "Chassis.h"
#include "can.h"
#include "motor.h"
#include "remote_control.h"
#include "chassis_power_control.h"
#include "wheel_relation.h"
#include "FreeRTOS.h"
#include "task.h"

extern data_rc_t data_rc;
extern data_motor_t data_motor;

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

void Chassis_Task(void const *argument)
{
    (void)argument;
    pid_type_def follow;
    /* 原跟随积分上限为 0。直接将 ECD 偏差映射至无量纲旋转系数。 */
    PID_init(&follow, CHASSIS_FOLLOW_KP, 0, 0, 0, CHASSIS_FOLLOW_MAX);
    float x = 0.0f, y = 0.0f;
    unsigned last_mode = 0;
    const TickType_t period = pdMS_TO_TICKS(5);
    TickType_t wake = xTaskGetTickCount();
    TickType_t last = wake - period;
    Chassis_PowerReset();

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
        if ((mode != 1 && mode != 2) || !feedback_ready() || ecd >= 8192) {
            mode = 0;
            x = y = 0.0f;
            Chassis_PowerReset();
        } else {
            if (mode != last_mode) Chassis_RelationReset();
            const float step = CHASSIS_XY_SLEW * dt;
            x += wr_clamp(rc_axis(data_rc.speed_x) - x, -step, step);
            y += wr_clamp(rc_axis(data_rc.speed_y) - y, -step, step);

            float yaw = CHASSIS_SPIN;
            if (mode == 1) {
                float turn = PID_Calc(&follow, (float)ecd, CHASSIS_ECD_ZERO, 8192);
                if (fabsf(follow.error) <= CHASSIS_FOLLOW_DEAD_ECD) turn = 0.0f;
                yaw = turn + CHASSIS_FOLLOW_FF * rc_axis(data_rc.speed_yaw);
            }
            Chassis_PowerStep(x, y, yaw, CHASSIS_ECD_ZERO, ecd, dt, cmd);
        }
        last_mode = mode;
        /* 包括停机在内，每周期只发一帧 0x200，不再经过四个速度 PID。 */
        DJ_124_ctrl(&hcan1, Chassis_CtrlID, cmd[0], cmd[1], cmd[2], cmd[3]);
        vTaskDelayUntil(&wake, period);
    }
}
