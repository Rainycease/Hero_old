#ifndef WHEEL_RELATION_H
#define WHEEL_RELATION_H

#include "chassis_power_control.h"
#include <math.h>

static inline float wr_clamp(float v, float lo, float hi) {
    return fmaxf(lo, fminf(v, hi));
}

static inline float wr_dot(const float a[4], const float b[4]) {
    float v = 0.0f;
    for (int i = 0; i < 4; ++i) v += a[i] * b[i];
    return v;
}

static inline void wr_perp(float v[4], const float q[4]) {
    float s = wr_dot(q, v);
    for (int i = 0; i < 4; ++i) v[i] -= q[i] * s;
}

static inline void wr_cap(float v[4], float bound) {
    float n = sqrtf(wr_dot(v, v));
    if (n > bound)
        for (int i = 0; i < 4; ++i) v[i] *= bound / n;
}

/* 从云台坐标转到底盘坐标。角差与跟随使用同一个回绕规则。 */
static inline int wr_heading(int zero_ecd, int yaw_ecd) {
    int d = zero_ecd - yaw_ecd;
    if (d >= 4096) d -= 8192;
    if (d < -4096) d += 8192;
    return d;
}

static inline ChassisRequest wr_request(float x, float y, float yaw, int heading) {
    float angle = heading * (6.2831853f / 8192.0f);
    float cs = cosf(angle), sn = sinf(angle);
    float move = fminf(1.0f, sqrtf(x*x + y*y));
    float turn = fminf(1.0f, fabsf(yaw));
    return (ChassisRequest){
        .vx = x * cs - y * sn,
        .vy = x * sn + y * cs,
        .yaw = yaw,
        /* 原地转动有基础份额，平移杆量连续用掉其余份额。 */
        .effort = turn + (1.0f - turn) * move
    };
}

/* 先混控，再归一化。零请求没有方向，交给调用者处理滑行。 */
static inline int Calculate_Direction(ChassisRequest r, float q[4]) {
    float a = r.vx + r.vy, b = r.vx - r.vy;
    q[0] =  a + r.yaw;
    q[1] = -b + r.yaw;
    q[2] = -a + r.yaw;
    q[3] =  b + r.yaw;
    float n = sqrtf(wr_dot(q, q));
    if (!isfinite(n) || n < 1e-6f) return 0;
    for (int i = 0; i < 4; ++i) q[i] /= n;
    return 1;
}

static inline void Calculate_Relation_Error(const float q[4], const float rpm[4],
                                            float error[4]) {
    float speed = wr_dot(q, rpm);
    for (int i = 0; i < 4; ++i) error[i] = speed * q[i] - rpm[i];
}

#endif
