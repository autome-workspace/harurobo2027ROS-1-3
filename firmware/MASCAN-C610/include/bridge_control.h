#pragma once
#include <cmath>
#include <cstdint>
#include "mas/can/node.h"

namespace bridge {
inline float clamp(float v, float lo, float hi) { return fmaxf(lo, fminf(hi, v)); }
constexpr int angleDelta(uint16_t next, uint16_t previous) {
    int delta = int(next) - int(previous);
    if (delta > 4096) delta -= 8192;
    if (delta < -4096) delta += 8192;
    return delta;
}
static_assert(angleDelta(2, 8190) == 4, "Positive encoder wrap");
static_assert(angleDelta(8190, 2) == -4, "Negative encoder wrap");
static_assert(angleDelta(100, 100) == 0, "Stationary encoder");
inline uint32_t position(int64_t counts, uint32_t cpr, float ratio) {
    double value = fmod(double(counts) * 65536.0 / cpr / ratio, 16777216.0);
    if (value < 0) value += 16777216.0;
    return uint32_t(value) & 0xFFFFFF;
}
struct SpeedController {
    float integral = 0, previousSpeed = 0, target = 0;
    bool limited = false;
    void reset(float speed) {
        integral = 0;
        previousSpeed = target = speed;
        limited = false;
    }
    float update(float requested, float measured, const mas_can_md_settings_t &s,
                 float dt, bool restart) {
        if (restart) reset(measured);
        if (s.max_speed_rpm > 0) requested = clamp(requested, -s.max_speed_rpm, s.max_speed_rpm);
        if (s.max_accel_rpm_s > 0)
            target += clamp(requested - target, -s.max_accel_rpm_s * dt, s.max_accel_rpm_s * dt);
        else target = requested;
        const float error = target - measured;
        const float proportional = s.speed_kp * error;
        const float derivative = -s.speed_kd * (measured - previousSpeed) / dt;
        previousSpeed = measured;
        const float candidateIntegral = integral + s.speed_ki * error * dt;
        const float candidate = proportional + candidateIntegral + derivative;
        const float limit = fminf(10000, s.current_limit_ma);
        if (fabsf(candidate) <= limit || (candidate > limit && error < 0) ||
            (candidate < -limit && error > 0)) integral = candidateIntegral;
        const float output = proportional + integral + derivative;
        if (!std::isfinite(output)) { reset(measured); return 0; }
        limited = fabsf(output) >= limit;
        return clamp(output, -limit, limit);
    }
};
} // namespace bridge
