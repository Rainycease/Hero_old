#include "chassis_power_control.h"
#include "chassis_allocation.h"

/* 仅作调试初值。时间用秒，电流用 DJ 指令单位，转速用电机轴 rpm。 */
const ChassisConfig chassis_defaults = {
    .kp = 1.5f, .ki = 2.0f, .kaw = 4.0f,
    .i_rel = 4500.0f, .i_integral = 1200.0f,
    .limit_w = 40.0f, .target_j = 30.0f, .max_cut_w = 20.0f,
    .energy_kp = 1.2f, .energy_ki = 0.5f
};

static void Relation_PI(ChassisController *s, const ChassisConfig *k,
                        const float error[4], const float q[4], float correction[4])
{
    /* 旧补偿只保留与新方向相容的部分，转向越大，记忆越弱。 */
    float keep = wr_clamp(wr_dot(s->prev_q, q), 0.0f, 1.0f);
    wr_perp(s->z, q);
    for (int i = 0; i < 4; ++i) {
        s->z[i] *= keep;
        s->prev_q[i] = q[i];
        correction[i] = k->kp * error[i] + s->z[i];
    }
    wr_perp(correction, q);
}

/* 每周期只使用一次最近的裁判数据。掉线时冻结积分，采用保守预算。 */
static float Energy_PI(ChassisController *s, const ChassisConfig *k,
                       const ChassisFeedback *fb, float dt, int driving)
{
    float max_cut = fminf(k->limit_w, k->max_cut_w);
    if (!fb->buffer_online || !isfinite(fb->energy_j) || fb->energy_j < 0.0f)
        return k->limit_w - max_cut;

    float err = k->target_j - fb->energy_j;
    float p = k->energy_kp * err;
    float dz = k->energy_ki * dt * err;
    if (dz > 0.0f && (!driving || p + s->cut_i >= max_cut)) dz = 0.0f;
    s->cut_i = wr_clamp(s->cut_i + dz, 0.0f, max_cut);
    return k->limit_w - wr_clamp(p + s->cut_i, 0.0f, max_cut);
}

static int Allocate_Current(const float q[4], const float correction[4],
                             const float rpm[4], float effort, float budget,
                             float i_rel, int16_t output[4], ChassisTelemetry *t)
{
    const float zero[4] = {0};
    float base[4];
    float idle = wr_cost(rpm, output);  /* 入口已清零 */
    t->power_goal_w = fminf(budget, idle + effort * (budget - idle));
    if (idle >= budget) return 0;

    /* 先保证轮速关系，再用剩余预算沿 q 推进。两步共用同一组约束。 */
    float n = sqrtf(wr_dot(correction, correction));
    if (!isfinite(n)) return 0;
    float hi = n > i_rel ? i_rel / n : 1.0f;
    t->correction_scale = wr_fit(zero, correction, hi, t->power_goal_w, rpm, output);
    for (int i = 0; i < 4; ++i) base[i] = t->correction_scale * correction[i];

    /* q 为单位向量，四轮合成电流长度最多为 sqrt(4) * 单轮上限。 */
    wr_fit(base, q, 2.0f * WR_CURRENT_MAX, t->power_goal_w, rpm, output);
    return 1;
}

static void Update_Integral(ChassisController *s, const ChassisConfig *k,
                            const float error[4], const float correction[4],
                            const int16_t output[4], const float q[4], float dt)
{
    float applied[4], missing[4];
    for (int i = 0; i < 4; ++i) applied[i] = output[i];
    s->telemetry.drive_cmd = wr_dot(applied, q);
    wr_perp(applied, q);  /* 从最终整数指令中扣除推进量 */
    for (int i = 0; i < 4; ++i) {
        missing[i] = correction[i] - applied[i];
        s->z[i] += dt * k->ki * error[i];
    }

    /* 四轮取整误差的长度小于 sqrt(4)。超出它才需要回算。
       只撤回加深饱和的积分，避免 P 单独超限时反向充满积分。 */
    float lost2 = wr_dot(missing, missing);
    if (lost2 > 4.0f) {
        float aligned = wr_dot(s->z, missing) / lost2;
        float gain = wr_clamp(aligned, 0.0f, dt * k->kaw);
        for (int i = 0; i < 4; ++i) s->z[i] -= gain * missing[i];
    }
    wr_perp(s->z, q);
    wr_cap(s->z, k->i_integral);
}

void Chassis_Control(ChassisController *s, const ChassisConfig *k,
                     ChassisRequest request, const ChassisFeedback *fb,
                     float dt, int16_t output[4])
{
    float q[4], error[4], correction[4];
    for (int i = 0; i < 4; ++i) output[i] = 0;
    if (!(dt > 0.0f && dt <= 0.05f) || !isfinite(wr_dot(fb->rpm, fb->rpm)) ||
        !(request.effort >= 0.0f && request.effort <= 1.0f) ||
        !isfinite(k->limit_w) || k->limit_w <= 0.0f) {
        *s = (ChassisController){0};
        return;
    }

    ChassisTelemetry *t = &s->telemetry;
    *t = (ChassisTelemetry){0};
    t->energy_j = isfinite(fb->energy_j) ? fb->energy_j : 0.0f;
    int active = request.effort > 0.0f && Calculate_Direction(request, q);
    if (active) {
        Calculate_Relation_Error(q, fb->rpm, error);
        Relation_PI(s, k, error, q, correction);
        t->relation_error_rpm = sqrtf(wr_dot(error, error));
    }

    t->budget_w = Energy_PI(s, k, fb, dt, active);
    if (active && Allocate_Current(q, correction, fb->rpm, request.effort,
                                   t->budget_w, k->i_rel, output, t)) {
        Update_Integral(s, k, error, correction, output, q, dt);
    } else {
        /* 回中或零电流已耗尽预算。只清关系状态，保留能量环的历史。 */
        for (int i = 0; i < 4; ++i) s->z[i] = s->prev_q[i] = 0.0f;
    }

    t->integral_norm = sqrtf(wr_dot(s->z, s->z));
    t->model_w = wr_watts(fb->rpm, output);
    t->allocation_w = wr_cost(fb->rpm, output);
}
