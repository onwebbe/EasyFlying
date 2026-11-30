#include "attitude.h"
#include <math.h>

static constexpr float RAD_TO_DEG_F = 57.2957795f;

namespace Attitude {

void quatToEuler(const float q[4], float& roll_deg, float& pitch_deg, float& yaw_deg) {
    const float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];

    // roll (x)
    float sinr = 2.0f * (q0*q1 + q2*q3);
    float cosr = 1.0f - 2.0f * (q1*q1 + q2*q2);
    roll_deg = atan2f(sinr, cosr) * RAD_TO_DEG_F;

    // pitch (y)
    float sinp = 2.0f * (q0*q2 - q3*q1);
    if (sinp >  1.0f) sinp =  1.0f;
    if (sinp < -1.0f) sinp = -1.0f;
    pitch_deg = asinf(sinp) * RAD_TO_DEG_F;

    // yaw (z) — 0..360 (Betaflight 期望)
    float siny = 2.0f * (q0*q3 + q1*q2);
    float cosy = 1.0f - 2.0f * (q2*q2 + q3*q3);
    yaw_deg = atan2f(siny, cosy) * RAD_TO_DEG_F;
    if (yaw_deg < 0) yaw_deg += 360.0f;
}

} // namespace Attitude
