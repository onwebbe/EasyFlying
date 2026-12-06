#ifndef MAHONY_AHRS_H
#define MAHONY_AHRS_H

#include <Arduino.h>

/**
 * Mahony AHRS (IMU 版, 无磁力计 → yaw 会漂移但 roll/pitch 稳)
 *
 * Kp = 比例增益 (加速度拉回陀螺的强度, 默认 2.0)
 * Ki = 积分增益 (消除陀螺长期零偏, 默认 0.005)
 *
 * updateIMU: gx/gy/gz 单位 °/s; ax/ay/az 任意单位 (内部归一化)
 */
class MahonyAHRS {
public:
    void setGains(float kp, float ki) { _kp = kp; _ki = ki; }
    void updateIMU(float gx, float gy, float gz,
                   float ax, float ay, float az, float dt);
    // M9: MARG 版 (加磁力计, yaw 可绝对对齐). 若 |mag|≈0 自动退化到 IMU 分支.
    void updateMARG(float gx, float gy, float gz,
                    float ax, float ay, float az,
                    float mx, float my, float mz, float dt);
    void getQuat(float q[4]) const { q[0]=_q0; q[1]=_q1; q[2]=_q2; q[3]=_q3; }
    void reset() {
        _q0 = 1.0f; _q1 = 0.0f; _q2 = 0.0f; _q3 = 0.0f;
        _exInt = 0.0f; _eyInt = 0.0f; _ezInt = 0.0f;
    }

private:
    float _q0 = 1, _q1 = 0, _q2 = 0, _q3 = 0;
    float _exInt = 0, _eyInt = 0, _ezInt = 0;
    float _kp = 2.0f;
    float _ki = 0.005f;
};

#endif // MAHONY_AHRS_H
