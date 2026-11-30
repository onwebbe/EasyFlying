#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <Arduino.h>

namespace Attitude {
    // 四元数 → 欧拉角 (Z-Y-X), 单位 °
    void quatToEuler(const float q[4], float& roll_deg, float& pitch_deg, float& yaw_deg);
}

#endif // ATTITUDE_H
