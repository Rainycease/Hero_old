#ifndef CHASSIS_ALLOCATION_H
#define CHASSIS_ALLOCATION_H

#include "wheel_relation.h"

#define WR_CURRENT_MAX 16000.0f  /* 单轮电调指令的绝对值上限 */

static inline float wr_motor(float rpm, float cmd) {
    return 1.99688994e-6f * cmd * rpm + 1.453e-7f * rpm * rpm
         + 1.23e-7f * cmd * cmd + 4.081f;
}

/* 保留原有带符号估计，负功率不抵消其他电机功耗。 */
static inline float wr_watts(const float rpm[4], const int16_t cmd[4]) {
    float p = 0.0f;
    for (int i = 0; i < 4; ++i)
        p += fmaxf(0.0f, wr_motor(rpm[i], cmd[i]));
    return p;
}

/* 分配时按 |I * rpm| 计入预算，制动电流也受功率约束。 */
static inline float wr_cost(const float rpm[4], const int16_t cmd[4]) {
    float p = 0.0f;
    for (int i = 0; i < 4; ++i)
        p += wr_motor(fabsf(rpm[i]), fabsf((float)cmd[i]));
    return p;
}

/* 沿 base + t * dir 搜索。调用前 output 是 t=0 的可行指令。
   每次只保存已经通过预算检查的整数指令，直接交给下一级或 CAN。 */
static inline float wr_fit(const float base[4], const float dir[4], float hi,
                           float goal, const float rpm[4], int16_t output[4]) {
    float lo = 0.0f;
    for (int i = 0; i < 4; ++i) {
        if (dir[i] > 0.0f) hi = fminf(hi, ( WR_CURRENT_MAX - base[i]) / dir[i]);
        if (dir[i] < 0.0f) hi = fminf(hi, (-WR_CURRENT_MAX - base[i]) / dir[i]);
    }
    if (hi <= 0.0f) return 0.0f;
    for (int j = 0; j <= 16; ++j) {
        float t = j == 0 ? hi : 0.5f * (lo + hi);
        int16_t trial[4];
        for (int i = 0; i < 4; ++i) {
            float value = base[i] + t * dir[i];
            trial[i] = (int16_t)wr_clamp(value, -WR_CURRENT_MAX, WR_CURRENT_MAX);
        }
        if (wr_cost(rpm, trial) <= goal) {
            lo = t;
            for (int i = 0; i < 4; ++i) output[i] = trial[i];
            if (j == 0) break;
        } else hi = t;
    }
    return lo;
}

#endif
