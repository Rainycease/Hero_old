/* 与固件链接同一个控制器。动力学和裁判刷新节奏仅供回归测试。 */
#include "chassis_allocation.h"
#include <assert.h>
#include <stdio.h>

static const float dt = 0.005f;

static void check_zero(const int16_t out[4]) {
    for (int i = 0; i < 4; ++i) assert(out[i] == 0);
}

static void check_mix(void) {
    float q[4];
    ChassisRequest r = wr_request(1, 0, 0, 0);
    assert(Calculate_Direction(r, q) && r.effort == 1);
    assert(q[0] == 0.5f && q[1] == -0.5f && q[2] == -0.5f && q[3] == 0.5f);
    r = wr_request(0, 1, 0, 0);
    assert(Calculate_Direction(r, q) && r.effort == 1);
    assert(q[0] == 0.5f && q[1] == 0.5f && q[2] == -0.5f && q[3] == -0.5f);
    r = wr_request(0, 0, 0.5f, 0);
    assert(Calculate_Direction(r, q) && r.effort == 0.5f);
    for (int i = 0; i < 4; ++i) assert(q[i] == 0.5f);
    r = wr_request(1, 1, 0, 0);
    assert(Calculate_Direction(r, q) && q[1] == 0 && q[3] == 0 && q[0] == -q[2]);
    assert(wr_heading(60, 8191) == 61 && wr_heading(8191, 60) == -61);
    assert(Calculate_Direction(wr_request(1, 0, 0, wr_heading(0, 6144)), q));
    assert(fabsf(q[0] - 0.5f) < 1e-5f && fabsf(q[1] - 0.5f) < 1e-5f);
    assert(!Calculate_Direction(wr_request(0, 0, 0, 0), q));
}

/* 强度不改变方向，旋转时小幅推杆也能提高预算。 */
static void check_effort(void) {
    ChassisController s = {0};
    ChassisFeedback fb = {.energy_j = 50, .buffer_online = 1};
    ChassisRequest r = wr_request(0, 1, 0, 0);
    int16_t out[4];
    float last = 0.0f;
    for (int i = 1; i <= 100; ++i) {
        r.effort = i / 100.0f;
        Chassis_Control(&s, &chassis_defaults, r, &fb, dt, out);
        float goal = 16.324f + r.effort * (40.0f - 16.324f);
        assert(fabsf(s.telemetry.power_goal_w - goal) < 1e-4f);
        assert(s.telemetry.allocation_w <= goal + 1e-4f);
        assert(s.telemetry.drive_cmd > last && s.prev_q[0] == 0.5f);
        last = s.telemetry.drive_cmd;
        assert(fabsf(wr_request(r.effort, 0, 0.5f, 0).effort -
                     (0.5f + 0.5f * r.effort)) < 1e-5f);
    }
}

/* 投影对整体速度不敏感。相同大小的正反轮速得到相同的推进指令。 */
static void check_reversal(void) {
    ChassisController s = {0};
    ChassisFeedback fb = {.energy_j = 50, .buffer_online = 1};
    ChassisRequest r = wr_request(0, 1, 0, 0);
    int16_t out[4], prev[4] = {0};
    float q[4], e[4], lag[4] = {1000, 1000, -1000, -600};
    assert(Calculate_Direction(r, q));
    Calculate_Relation_Error(q, lag, e);
    assert(e[0] == -100 && e[1] == -100 && e[2] == 100 && e[3] == -300);
    for (int n = 0; n < 2000; ++n) {
        float speed = (n % 4 < 2) ? 700 : 2000;
        if (n % 2) speed = -speed;
        for (int i = 0; i < 4; ++i) fb.rpm[i] = 2 * q[i] * speed;
        Chassis_Control(&s, &chassis_defaults, r, &fb, dt, out);
        assert(s.telemetry.relation_error_rpm == 0 && wr_dot(s.z, s.z) == 0);
        assert(s.telemetry.drive_cmd > 0 && s.telemetry.allocation_w <= 40);
        for (int i = 0; i < 4; ++i) {
            if (n % 2) assert(out[i] == prev[i]);
            prev[i] = out[i];
        }
    }
    r.vy = -1;
    Chassis_Control(&s, &chassis_defaults, r, &fb, dt, out);
    for (int i = 0; i < 4; ++i) assert(out[i] == -prev[i]);
}

/* z 与所有纯平移方向均正交，在原 60 度分界两侧都应保留约一半。 */
static void check_turn(void) {
    for (int j = -1; j <= 1; ++j) {
        ChassisController s = {.z = {100, 100, 100, 100},
                               .prev_q = {0.5f, -0.5f, -0.5f, 0.5f}};
        ChassisFeedback fb = {.energy_j = 50, .buffer_online = 1};
        int16_t out[4];
        float angle = 1.04719755f + 0.001f * j;
        ChassisRequest r = wr_request(cosf(angle), sinf(angle), 0, 0);
        Chassis_Control(&s, &chassis_defaults, r, &fb, dt, out);
        assert(fabsf(s.telemetry.integral_norm - 200 * cosf(angle)) < 0.02f);
    }
}

static void check_saturation(void) {
    ChassisController s = {0};
    ChassisFeedback fb = {.rpm = {5500, -5500, -5500, 0},
                          .energy_j = 50, .buffer_online = 1};
    ChassisRequest r = wr_request(1, 0, 0, 0);
    int16_t out[4];
    for (int i = 0; i < 4000; ++i) {
        Chassis_Control(&s, &chassis_defaults, r, &fb, dt, out);
        assert(s.telemetry.correction_scale < 1 && s.telemetry.allocation_w <= 40);
        assert(s.telemetry.integral_norm < 0.01f && out[3] > 0);
    }
    /* 去掉堵转后，只有推进量受限，纠偏积分必须能够继续工作。 */
    fb.rpm[0] = 1000;
    fb.rpm[1] = fb.rpm[2] = -1000;
    fb.rpm[3] = 900;
    Chassis_Control(&s, &chassis_defaults, r, &fb, dt, out);
    assert(s.telemetry.correction_scale == 1);
    assert(fabsf(s.z[3] - 0.75f) < 0.01f);
    assert(fabsf(wr_dot(s.prev_q, s.z)) < 0.001f);
    /* 极大预算时仍受单轮电流约束。 */
    ChassisConfig k = chassis_defaults;
    k.limit_w = 1000;
    Chassis_Control(&s, &k, r, &fb, dt, out);
    assert(out[3] >= 15999 && out[3] <= 16000);
}

static void check_guards(void) {
    ChassisController s = {0};
    ChassisFeedback fb = {.energy_j = 25, .buffer_online = 1};
    ChassisRequest r = wr_request(1, 0, 0, 0);
    ChassisConfig k = chassis_defaults;
    int16_t out[4];
    Chassis_Control(&s, &k, r, &fb, dt, out);
    float cut = s.cut_i;
    assert(cut > 0 && s.telemetry.budget_w < 34);
    fb.buffer_online = 0;
    fb.energy_j = 0;
    Chassis_Control(&s, &k, r, &fb, dt, out);
    assert(s.cut_i == cut && s.telemetry.budget_w == 20);
    s.z[1] = 100;
    r.effort = 0;
    Chassis_Control(&s, &k, r, &fb, dt, out);
    check_zero(out);
    assert(s.cut_i == cut && wr_dot(s.z, s.z) == 0);
    r.effort = 1;
    fb.buffer_online = 1;
    fb.energy_j = 50;
    k.limit_w = 10;
    Chassis_Control(&s, &k, r, &fb, dt, out);
    check_zero(out);
    assert(s.telemetry.allocation_w > s.telemetry.budget_w);
    k = chassis_defaults;
    Chassis_Control(&s, &k, r, &fb, 0.051f, out);
    check_zero(out);
    assert(s.cut_i == 0);
    r.vx = NAN;
    Chassis_Control(&s, &k, r, &fb, dt, out);
    check_zero(out);
    r.vx = 1;
    fb.rpm[2] = INFINITY;
    Chassis_Control(&s, &k, r, &fb, dt, out);
    check_zero(out);
}

/* 固定种子，复查原混控符号、投影正交性和整数指令限额。 */
static unsigned int seed = 999U;
static float sample(void) {
    seed = 1664525U * seed + 1013904223U;
    return (float)(seed >> 8) * (1.0f / 16777216.0f);
}

static void check_invariants(void) {
    ChassisController s = {0};
    ChassisConfig k = chassis_defaults;
    ChassisFeedback fb = {.energy_j = 50, .buffer_online = 1};
    int16_t out[4], zero[4] = {0};
    for (int n = 0; n < 10000; ++n) {
        float x = 2 * sample() - 1;
        float y = 2 * sample() - 1;
        float z = 2 * sample() - 1;
        int ecd = (int)(8192 * sample());
        ChassisRequest r = wr_request(x, y, z, wr_heading(60, ecd));
        float v = (60 - ecd) * (6.2831853f / 8192.0f);
        float vx = x * cosf(v) - y * sinf(v);
        float vy = x * sinf(v) + y * cosf(v);
        float m[4] = {vx+vy+z, -vx+vy+z, -vx-vy+z, vx-vy+z};
        for (int j = 0; j < 4; ++j) fb.rpm[j] = 10000 * sample() - 5000;
        k.limit_w = 35 + 5 * sample();
        Chassis_Control(&s, &k, r, &fb, dt, out);
        float idle = wr_cost(fb.rpm, zero);
        float goal = idle + r.effort * (k.limit_w - idle);
        assert(wr_watts(fb.rpm, out) <= wr_cost(fb.rpm, out) + 0.0001f);
        assert(wr_cost(fb.rpm, out) <= goal + 0.0001f);
        assert(fabsf(wr_dot(s.z, s.prev_q)) < 0.01f);
        assert(s.telemetry.integral_norm <= k.i_integral + 0.01f);
        assert(fabsf(wr_dot(s.prev_q, s.prev_q) - 1) < 1e-5f);
        float e[4];
        Calculate_Relation_Error(s.prev_q, fb.rpm, e);
        assert(fabsf(wr_dot(s.prev_q, e)) < 0.01f);
        for (int j = 0; j < 4; ++j) {
            assert(fabsf(s.prev_q[j] - m[j] / sqrtf(wr_dot(m, m))) < 2e-5f);
            assert(out[j] >= -16000 && out[j] <= 16000);
        }
    }
}

static void simulate(int mixed, float bias, int end_ms) {
    ChassisController s = {0};
    ChassisConfig k = chassis_defaults;
    ChassisFeedback fb = {.energy_j = 50, .buffer_online = 1};
    int16_t out[4];
    float drag[4] = {1, 1, 1, 1.15f};
    float energy = 50.0f;
    if (mixed) {
        drag[0] = 1.1f; drag[1] = 1.2f; drag[2] = 1.3f; drag[3] = 1.0f;
    }
    for (int t = 0; t < end_ms; t += 5) {
        k.limit_w = (mixed || t < 4000) ? 40.0f : 25.0f;
        float x = t < 8000 ? 0.8f : -0.8f;
        ChassisRequest r = mixed ? wr_request(0.8f, -0.6f, 0.4f, 0)
                                 : wr_request(x, 0, 0, 0);
        if (t % 100 == 0) fb.energy_j = floorf(energy);
        Chassis_Control(&s, &k, r, &fb, dt, out);
        if (!mixed && t == 8000) assert(fb.rpm[0] > 0 && out[0] < 0);
        float watts = wr_watts(fb.rpm, out);
        assert(watts <= s.telemetry.allocation_w + 0.0001f);
        assert(s.telemetry.allocation_w <= s.telemetry.power_goal_w + 0.0001f);
        energy = wr_clamp(energy + dt * (k.limit_w - bias * watts), 0.0f, 60.0f);
        for (int j = 0; j < 4; ++j) {
            assert(out[j] >= -16000 && out[j] <= 16000);
            fb.rpm[j] += dt * (4.0f * out[j] - 2.5f * fb.rpm[j] * drag[j]);
        }
    }
    float err[4];
    Calculate_Relation_Error(s.prev_q, fb.rpm, err);
    float rel = sqrtf(wr_dot(err, err));
    printf("%d ms  %.2f W  %.2f J  %.3f rpm\n", end_ms, s.telemetry.model_w, energy, rel);
    assert(rel < 5.0f && fabsf(s.telemetry.model_w - s.telemetry.power_goal_w) < 0.1f);
    assert(wr_dot(fb.rpm, s.prev_q) > 0.0f);
    if (bias > 1.0f) assert(fabsf(energy - k.target_j) <= 1.2f);
}

int main(void) {
    check_mix();
    check_effort();
    check_reversal();
    check_turn();
    check_saturation();
    check_guards();
    check_invariants();
    simulate(1, 1.0f, 6000);
    simulate(0, 1.0f, 12000);
    simulate(1, 1.12f, 30000);
    return 0;
}
