#ifndef WHEEL_RELATION_H
#define WHEEL_RELATION_H
#include <math.h>

/* Current units must be consistent across feedback signs, gains and model. */
typedef struct {
    float kp, ki, decay, i_rel, i_integral;
    float reverse_rpm, k_brake, i_brake;
} WheelConfig;

typedef struct {
    float iz[4], prev[4];
    float error_norm, drive, scale, goal_w;
} WheelPI;

typedef struct {
    float target_j, kp, ki, max_cut_w;
} BufferConfig;

typedef struct {
    float cut_i, cap_w;
} BufferPI;

static inline float wr_clamp(float v, float lo, float hi) {
    return fmaxf(lo, fminf(v, hi));
}

/* Same encoder wrap and wheel signs as Rpm_Calc. Inputs are normalized
   after deadband. The yaw input already includes the desired yaw weighting.
   No target rpm, translation rescale or rpm ceiling. */
static inline float wr_mix(float x, float y, float yaw,
                           int zero_ecd, int yaw_ecd, float mix[4]) {
    if (!isfinite(x) || !isfinite(y) || !isfinite(yaw) ||
        zero_ecd < 0 || zero_ecd >= 8192 || yaw_ecd < 0 || yaw_ecd >= 8192) {
        for (int i = 0; i < 4; ++i) mix[i] = 0.0f;
        return 0.0f;
    }
    int d = zero_ecd - yaw_ecd;
    if (d >= 4096) d -= 8192;
    if (d < -4096) d += 8192;
    float angle = d * (6.2831853f / 8192.0f);
    float cs = cosf(angle), sn = sinf(angle);
    float vx = x * cs - y * sn;
    float vy = x * sn + y * cs;
    float a = vx + vy, b = vx - vy;
    mix[0] =  a + yaw;
    mix[1] = -b + yaw;
    mix[2] = -a + yaw;
    mix[3] =  b + yaw;
    return fminf(1.0f, fmaxf(sqrtf(x*x + y*y), fabsf(yaw)));
}

/* Pass elapsed seconds once per control interval. With sample-and-hold
   input, do not also integrate this PI in the referee receive callback.
   hard_w is the available power for the four motors after other loads. */
static inline float wr_buffer(BufferPI *b, const BufferConfig *g,
                              float hard_w, float energy_j, float dt, int driving) {
    if (!isfinite(hard_w) || hard_w <= 0.0f || !isfinite(energy_j) ||
        energy_j < 0.0f || !isfinite(dt) || dt <= 0.0f) {
        b->cut_i = b->cap_w = 0.0f;
        return 0.0f;
    }
    float max_cut = fminf(hard_w, g->max_cut_w);
    float err = g->target_j - energy_j;
    float p = g->kp * err;
    float dz = g->ki * dt * err;
    if (dz > 0.0f && (!driving || p + b->cut_i >= max_cut)) dz = 0.0f;
    b->cut_i = g->ki > 0.0f ? wr_clamp(b->cut_i + dz, 0.0f, max_cut) : 0.0f;
    b->cap_w = hard_w - wr_clamp(p + b->cut_i, 0.0f, max_cut);
    return b->cap_w;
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

static inline int wr_off(WheelPI *x, float out[4]) {
    for (int i = 0; i < 4; ++i)
        x->iz[i] = x->prev[i] = out[i] = 0.0f;
    x->error_norm = x->drive = x->scale = x->goal_w = 0.0f;
    return 0;
}

/* Current is a signed DJ command, not amperes. */
static inline float wr_motor(float rpm, float cmd) {
    return 1.99688994e-6f * cmd * rpm + 1.453e-7f * rpm * rpm
         + 1.23e-7f * cmd * cmd + 4.081f;
}

static inline float wr_cmd(float value) {
    return truncf(wr_clamp(value, -16000.0f, 16000.0f));
}

static inline float wr_watts(const float rpm[4], const float cmd[4]) {
    float p = 0.0f;
    for (int i = 0; i < 4; ++i)
        p += fmaxf(0.0f, wr_motor(rpm[i], wr_cmd(cmd[i])));
    return p;
}

/* Test the same quantized currents that the CAN sender will use.
   t=0 must be feasible. Keep a feasible endpoint at each iteration. */
static inline float wr_fit(const float base[4], const float dir[4], float hi,
                           float watts, const float rpm[4]) {
    float lo = 0.0f, trial[4];
    for (int i = 0; i < 4; ++i) {
        if (dir[i] > 0.0f) hi = fminf(hi, (16000.0f - base[i]) / dir[i]);
        if (dir[i] < 0.0f) hi = fminf(hi, (-16000.0f - base[i]) / dir[i]);
    }
    if (hi <= 0.0f) return 0.0f;
    for (int j = 0; j <= 16; ++j) {
        float t = j == 0 ? hi : 0.5f * (lo + hi);
        for (int i = 0; i < 4; ++i) trial[i] = base[i] + t * dir[i];
        if (wr_watts(rpm, trial) <= watts) {
            lo = t;
            if (j == 0) break;
        } else hi = t;
    }
    return lo;
}

/* State must start at zero. mix is the dimensionless wheel command.
   Guard enabled with RC, motor and referee freshness and faults.
   Output is the final limited current request. Return 0=off, 1=drive, 2=brake. */
static inline int wr_step(WheelPI *x, const WheelConfig *k,
                          const float mix[4], const float rpm[4], float throttle,
                          float budget, float dt, int enabled, float out[4]) {
    float q[4], e[4], corr[4], zero[4] = {0};
    float n = sqrtf(wr_dot(mix, mix));
    if (!enabled || !isfinite(n) || n < 1e-6f ||
        !(dt > 0.0f && dt <= 0.05f) || !(throttle > 0.0f && throttle <= 1.0f) ||
        !isfinite(budget) || budget <= 0.0f)
        return wr_off(x, out);

    for (int i = 0; i < 4; ++i) {
        if (!isfinite(rpm[i])) return wr_off(x, out);
        q[i] = mix[i] / n;
    }
    float s = wr_dot(q, rpm);
    int braking = s < -k->reverse_rpm;
    if (braking || wr_dot(q, x->prev) < 0.5f) wr_off(x, out);
    wr_perp(x->iz, q);
    for (int i = 0; i < 4; ++i) {
        x->prev[i] = q[i];
        e[i] = s * q[i] - rpm[i];
        corr[i] = k->kp * e[i] + x->iz[i];
    }
    wr_perp(corr, q);
    float idle = wr_watts(rpm, zero);
    if (!isfinite(idle) || idle > budget) return wr_off(x, out);
    float goal = idle + throttle * (budget - idle);
    float cn = sqrtf(wr_dot(corr, corr));
    if (!isfinite(cn)) return wr_off(x, out);
    float hi = cn > k->i_rel ? k->i_rel / cn : 1.0f;
    float scale = wr_fit(zero, corr, hi, goal, rpm);
    float pushing = wr_dot(e, corr);
    for (int i = 0; i < 4; ++i) corr[i] *= scale;
    float top = braking ? fminf(k->i_brake, -s * k->k_brake) : 32000.0f;
    float drive = wr_fit(corr, q, top, goal, rpm);
    for (int i = 0; i < 4; ++i)
        out[i] = wr_cmd(corr[i] + drive * q[i]);
    if (wr_watts(rpm, out) > goal) return wr_off(x, out);
    x->error_norm = sqrtf(wr_dot(e, e));
    x->drive = drive;
    x->scale = scale;
    x->goal_w = goal;
    if (braking) return 2;

    int limited = scale < 0.99999f && pushing > 0.0f;
    for (int i = 0; i < 4; ++i) {
        if (limited) x->iz[i] *= fmaxf(0.0f, 1.0f - dt * k->decay);
        else x->iz[i] += dt * k->ki * e[i];
    }
    wr_perp(x->iz, q);
    wr_cap(x->iz, k->i_integral);
    return 1;
}
#endif
