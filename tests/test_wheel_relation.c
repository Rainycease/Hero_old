/* Desktop simulation. Plant dynamics and gains are examples. */
#include "wheel_relation.h"
#include <assert.h>
#include <stdio.h>

static const WheelConfig k = {
    .kp = 1.5f, .ki = 2.0f, .decay = 4.0f,
    .i_rel = 4500.0f, .i_integral = 1200.0f,
    .reverse_rpm = 30.0f, .k_brake = 1.5f, .i_brake = 5000.0f
};
static const BufferConfig g = {
    .target_j = 30.0f, .kp = 1.2f, .ki = 0.5f, .max_cut_w = 20.0f
};

static void check_mix(void) {
    float r[4], a;
    a = wr_mix(1, 0, 0, 0, 0, r);
    assert(a == 1 && r[0] == 1 && r[1] == -1 && r[2] == -1 && r[3] == 1);
    a = wr_mix(0, 1, 0, 0, 0, r);
    assert(a == 1 && r[0] == 1 && r[1] == 1 && r[2] == -1 && r[3] == -1);
    a = wr_mix(0, 0, 0.5f, 0, 0, r);
    for (int j = 0; j < 4; ++j) assert(a == 0.5f && r[j] == a);
    a = wr_mix(1, 1, 0, 0, 0, r);
    assert(a == 1 && r[1] == 0 && r[3] == 0 && r[0] == -r[2]);
    a = wr_mix(1, 0, 0, 0, 6144, r);
    assert(a == 1 && fabsf(r[0] - 1) < 1e-5f && fabsf(r[1] - 1) < 1e-5f);
    a = wr_mix(0.8f, -0.6f, 0.4f, 0, 0, r);
    assert(fabsf(a - 1) < 1e-5f && fabsf(r[3] - 1.8f) < 1e-5f);
    a = wr_mix(0, 0, 0, 0, 0, r);
    assert(a == 0 && wr_dot(r, r) == 0);
}

static void check_saturation(void) {
    WheelPI x = {0};
    float r[4], out[4];
    float stuck[4] = {5500, -5500, -5500, 0};
    float a = wr_mix(1, 0, 0, 0, 0, r);
    for (int j = 0; j < 4000; ++j) {
        int mode = wr_step(&x, &k, r, stuck, a, 40, 0.005f, 1, out);
        assert(mode == 1 && wr_dot(x.iz, x.iz) < 1e-6f);
        assert(wr_watts(stuck, out) <= 40.001f);
    }
    assert(out[3] > 0);
}

static void simulate(int mixed, float bias, int end_ms) {
    WheelPI x = {0};
    BufferPI b = {0};
    float command[4] = {0}, drag[4] = {1, 1, 1, 1.15f};
    float w[4] = {0}, out[4] = {0}, zero[4] = {0}, energy = 50.0f, sensed = 50.0f;
    if (mixed) {
        drag[0] = 1.1f; drag[1] = 1.2f; drag[2] = 1.3f; drag[3] = 1.0f;
    }
    for (int t = 0; t < end_ms; t += 5) {
        float hard = (mixed || t < 4000) ? 40.0f : 25.0f;
        float x_cmd = t < 8000 ? 0.8f : -0.8f;
        float a = mixed ? wr_mix(0.8f, -0.6f, 0.4f, 0, 0, command)
                        : wr_mix(x_cmd, 0, 0, 0, 0, command);
        if (t % 100 == 0) sensed = floorf(energy);
        wr_buffer(&b, &g, hard, sensed, 0.005f, 1);
        float budget = fminf(hard, b.cap_w);
        int mode = wr_step(&x, &k, command, w, a, budget, 0.005f,
                           1, out);
        assert(mode != 0);
        if (!mixed && t == 8000) assert(mode == 2);
        float watts = wr_watts(w, out);
        float idle = wr_watts(w, zero);
        float goal = idle + a * (budget - idle);
        assert(watts <= goal + 0.0001f);
        energy = wr_clamp(energy + 0.005f * (hard - bias * watts), 0.0f, 60.0f);
        for (int j = 0; j < 4; ++j) {
            assert(fabsf(out[j]) <= 16000.0f + 0.0001f);
            w[j] += 0.005f * (4.0f * out[j] - 2.5f * w[j] * drag[j]);
        }
        if ((t + 5) % 1000 == 0) {
            float err[4];
            for (int j = 0; j < 4; ++j) err[j] = w[j];
            wr_perp(err, x.prev);
            float rel = sqrtf(wr_dot(err, err));
            printf("%2d s  %6.2f W  %6.2f J  %7.3f rpm  %8.1f rpm\n",
                   (t + 5) / 1000, watts, energy, rel, w[0]);
            if (t + 5 == end_ms) {
                assert(rel < 5.0f && fabsf(watts - goal) < 0.1f);
                assert(wr_dot(w, command) > 0.0f);
                if (bias > 1.0f) assert(fabsf(energy - g.target_j) <= 1.2f);
            }
        }
    }
    int off = wr_step(&x, &k, command, w, 0, 25, 0.005f, 1, out);
    assert(off == 0 && wr_dot(out, out) == 0 && wr_dot(x.iz, x.iz) == 0);
}

int main(void) {
    check_mix();
    check_saturation();
    puts("time   model      buffer     error      wheel 0");
    simulate(1, 1.0f, 6000);
    simulate(0, 1.0f, 12000);
    simulate(1, 1.12f, 30000);
    return 0;
}
