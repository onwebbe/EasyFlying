#ifndef CONTROL_CASCADE_H
#define CONTROL_CASCADE_H

#include "pid.h"
#include <Arduino.h>

/**
 * Cascade PID: Angle 外环 (100Hz) + Rate 内环 (500Hz)
 *
 *     setpoint_angle (roll/pitch, deg)  ─┐
 *                                        ├─► Angle PID ─► setpoint_rate (dps)
 *     measured_angle (roll/pitch, deg)  ─┘                  │
 *                                                           ▼
 *     setpoint_rate_yaw (直通 from RX)  ─────► + ──► Rate PID ─► normalized_out ±1
 *                                                 ▲         (per axis)
 *     measured_rate (gyro_dps, 3 axes) ───────────┘
 *
 * yaw 没有 angle 环, setpoint_rate[YAW] 由 RX 直接给.
 */
class Cascade {
public:
    void begin();
    void reset();                               // ARM 瞬间调

    // Angle 外环: 100Hz
    //   sp_angle_rp: roll/pitch 目标角度 (°)
    //   meas_angle_rp: 当前 roll/pitch (°)
    //   out_sp_rate_rp: 写回 setpoint rate (roll/pitch), 单位 dps
    void updateAngle(const float sp_angle_rp[2],
                     const float meas_angle_rp[2],
                     float out_sp_rate_rp[2],
                     float dt);

    // Rate 内环: 500Hz
    //   sp_rate: 三轴目标角速度 dps  (roll/pitch 来自 angle 环, yaw 来自 RX)
    //   meas_rate: 三轴实测 gyro_dps
    //   out: 归一化输出 ±1 (过 mixer 前)
    void updateRate(const float sp_rate[3],
                    const float meas_rate[3],
                    float out[3],
                    float dt);

    Pid& angleAxis(uint8_t i) { return _angle[i]; }
    Pid& rateAxis (uint8_t i) { return _rate[i]; }

private:
    Pid _angle[2];   // roll, pitch
    Pid _rate[3];    // roll, pitch, yaw
};

#endif // CONTROL_CASCADE_H
