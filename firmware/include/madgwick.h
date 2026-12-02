// Madgwick gradient-descent orientation filter, 6-DoF (gyro + accel).
// Header-only, no Arduino dependency, so it is unit-tested on the PC
// (test/host) against the Python reference in host/kinesis/fusion.py.
//
// State q = q_ws (world <- sensor), world Z up, scalar first.
#pragma once
#include <cmath>

namespace kinesis {

struct Quat {
    float w = 1.f, x = 0.f, y = 0.f, z = 0.f;
};

class Madgwick {
public:
    explicit Madgwick(float beta = 0.05f) : beta_(beta) {}

    // Tilt from one accelerometer sample; heading is set to zero.
    void initFromAccel(float ax, float ay, float az) {
        const float n = std::sqrt(ax * ax + ay * ay + az * az);
        if (n < 1e-6f) { q_ = Quat{}; return; }
        ax /= n; ay /= n; az /= n;
        // rotation taking measured 'up' onto +Z: axis = up x z, angle = atan2(|axis|, up.z)
        const float axX = ay, axY = -ax;
        const float s = std::sqrt(axX * axX + axY * axY);
        if (s < 1e-9f) { q_ = az > 0 ? Quat{} : Quat{0.f, 1.f, 0.f, 0.f}; return; }
        const float half = 0.5f * std::atan2(s, az);
        const float sh = std::sin(half) / s;
        q_ = Quat{std::cos(half), axX * sh, axY * sh, 0.f};
    }

    // gx,gy,gz in rad/s; ax,ay,az in any unit (normalised); dt in seconds.
    void update(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
        float q0 = q_.w, q1 = q_.x, q2 = q_.y, q3 = q_.z;
        float qd0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
        float qd1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
        float qd2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
        float qd3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

        const float an = std::sqrt(ax * ax + ay * ay + az * az);
        if (an > 1e-6f) {
            ax /= an; ay /= an; az /= an;
            const float f0 = 2.f * (q1 * q3 - q0 * q2) - ax;
            const float f1 = 2.f * (q0 * q1 + q2 * q3) - ay;
            const float f2 = 2.f * (0.5f - q1 * q1 - q2 * q2) - az;
            // step = J^T f
            float s0 = -2.f * q2 * f0 + 2.f * q1 * f1;
            float s1 =  2.f * q3 * f0 + 2.f * q0 * f1 - 4.f * q1 * f2;
            float s2 = -2.f * q0 * f0 + 2.f * q3 * f1 - 4.f * q2 * f2;
            float s3 =  2.f * q1 * f0 + 2.f * q2 * f1;
            const float sn = std::sqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
            if (sn > 1e-12f) {
                const float k = beta_ / sn;
                qd0 -= k * s0; qd1 -= k * s1; qd2 -= k * s2; qd3 -= k * s3;
            }
        }
        q0 += qd0 * dt; q1 += qd1 * dt; q2 += qd2 * dt; q3 += qd3 * dt;
        const float qn = 1.f / std::sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
        q_ = Quat{q0 * qn, q1 * qn, q2 * qn, q3 * qn};
    }

    const Quat& q() const { return q_; }
    void setBeta(float b) { beta_ = b; }

private:
    float beta_;
    Quat q_{};
};

}  // namespace kinesis
