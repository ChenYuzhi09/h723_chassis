#include "vqf.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

static double attitude_error(const float q[4], const double expected[4])
{
    double positive = 0, negative = 0;
    for (unsigned i = 0; i < 4; ++i) {
        positive += (q[i] - expected[i]) * (q[i] - expected[i]);
        negative += (q[i] + expected[i]) * (q[i] + expected[i]);
    }
    return 4 * std::asin(std::fmin(1.0, std::sqrt(std::fmin(positive, negative)) / 2));
}

// Analytic ZYX trajectory, with body angular rates and body-frame gravity.
static void trajectory(double t, float gyro[3], float accel[3], double q[4])
{
    const double roll = 0.5 * std::sin(1.7 * t), pitch = 0.35 * std::sin(2.3 * t);
    const double yaw = 12 * std::sin(1.3 * t);
    const double dr = 0.85 * std::cos(1.7 * t), dp = 0.805 * std::cos(2.3 * t);
    const double dy = 15.6 * std::cos(1.3 * t);
    gyro[0] = float(dr - dy * std::sin(pitch));
    gyro[1] = float(dp * std::cos(roll) + dy * std::sin(roll) * std::cos(pitch));
    gyro[2] = float(-dp * std::sin(roll) + dy * std::cos(roll) * std::cos(pitch));
    accel[0] = float(-9.81 * std::sin(pitch));
    accel[1] = float(9.81 * std::sin(roll) * std::cos(pitch));
    accel[2] = float(9.81 * std::cos(roll) * std::cos(pitch));
    const double cr = std::cos(roll/2), sr = std::sin(roll/2);
    const double cp = std::cos(pitch/2), sp = std::sin(pitch/2);
    const double cy = std::cos(yaw/2), sy = std::sin(yaw/2);
    q[0] = cr*cp*cy + sr*sp*sy; q[1] = sr*cp*cy - cr*sp*sy;
    q[2] = cr*sp*cy + sr*cp*sy; q[3] = cr*cp*sy - sr*sp*cy;
}

static void multi_axis(bool jitter)
{
    VqfInfo f;
    assert(vqf_init(&f, 0.001f));
    double t = 0, maximum = 0;
    for (unsigned i = 0; i < 60000; ++i) {
        const float dt = jitter ? ((i & 1U) ? 0.0015f : 0.0005f) : 0.001f;
        float gyro[3], accel[3]; double expected[4];
        trajectory(t + dt/2, gyro, accel, expected);
        assert(vqf_update(&f, gyro, accel, dt) && !f.fault);
        t += dt;
        // Compare with the last completed internal period, excluding pending output latency.
        trajectory(t - f.pending_s, gyro, accel, expected);
        if (f.ready) maximum = std::fmax(maximum, attitude_error(f.q, expected));
    }
    std::printf("multi-axis%s: max attitude error %.9g rad\n", jitter ? " jitter" : "", maximum);
    assert(maximum < 0.005);
}

static void freefall()
{
    VqfInfo f;
    assert(vqf_init(&f, 0.001f));
    float gyro[3] = {0, 0, 0}, accel[3] = {0, 0, 9.81f};
    for (unsigned i = 0; i < 4000; ++i) assert(vqf_update(&f, gyro, accel, 0.001f));
    gyro[2] = 8;
    for (unsigned i = 0; i < 700; ++i) {
        // 200 ms without an accelerometer direction reference, followed by recovery.
        accel[2] = i < 200 ? 0.0f : 9.81f;
        assert(vqf_update(&f, gyro, accel, 0.001f) && f.ready && !f.fault);
        const double angle = 8 * double(i + 1) * 0.001f;
        const double expected[4] = {std::cos(angle/2), 0, 0, std::sin(angle/2)};
        assert(attitude_error(f.q, expected) < 0.002);
    }
    std::puts("zero acceleration: gyro integration and gravity recovery passed");
}

static void acceleration_burst()
{
    VqfInfo f;
    assert(vqf_init(&f, 0.001f));
    float gyro[3] = {0, 0, 8}, accel[3] = {0, 0, 9.81f};
    double max_tilt = 0;
    for (unsigned i = 0; i < 30000; ++i) {
        // Establish gravity for 4 s, then apply alternating 20 ms lateral pulses at 458 deg/s.
        accel[0] = i >= 4000 && i < 14000 && i % 1000 < 20 ? ((i / 1000) & 1U ? 30.0f : -30.0f) : 0;
        assert(vqf_update(&f, gyro, accel, 0.001f) && f.ready && !f.fault);
        const double tilt = std::acos(std::fmax(-1.0, std::fmin(1.0,
            1.0 - 2.0 * (double(f.q[1])*f.q[1] + double(f.q[2])*f.q[2]))));
        max_tilt = std::fmax(max_tilt, tilt);
        if (i == 29999) assert(tilt < 0.02);
    }
    std::printf("acceleration pulses: max tilt %.9g rad, recovery passed\n", max_tilt);
    assert(max_tilt < 0.05);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    if (std::strcmp(argv[1], "high_rate") == 0) multi_axis(false);
    else if (std::strcmp(argv[1], "jitter") == 0) multi_axis(true);
    else if (std::strcmp(argv[1], "freefall") == 0) freefall();
    else if (std::strcmp(argv[1], "acceleration_burst") == 0) acceleration_burst();
    else assert(false);
}
