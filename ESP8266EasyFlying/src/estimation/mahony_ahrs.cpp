#include "mahony_ahrs.h"
#include <math.h>

static constexpr float DEG_TO_RAD_F = 0.0174532925f;

void MahonyAHRS::updateIMU(float gx, float gy, float gz,
                           float ax, float ay, float az, float dt) {
    // 陀螺 °/s → rad/s
    gx *= DEG_TO_RAD_F;
    gy *= DEG_TO_RAD_F;
    gz *= DEG_TO_RAD_F;

    // 加速度向量归一化 (若为 0 跳过加速度校正, 仅陀螺积分)
    float an2 = ax*ax + ay*ay + az*az;
    if (an2 > 0.0001f) {
        float inv = 1.0f / sqrtf(an2);
        ax *= inv; ay *= inv; az *= inv;

        // 当前姿态对应的重力方向 (机体系)
        float vx = 2.0f * (_q1*_q3 - _q0*_q2);
        float vy = 2.0f * (_q0*_q1 + _q2*_q3);
        float vz = _q0*_q0 - _q1*_q1 - _q2*_q2 + _q3*_q3;

        // 误差 = 加速度向量 × 估计重力 (叉积)
        float ex = ay*vz - az*vy;
        float ey = az*vx - ax*vz;
        float ez = ax*vy - ay*vx;

        // 积分项 (Ki > 0 时启用)
        if (_ki > 0.0f) {
            _exInt += ex * _ki * dt;
            _eyInt += ey * _ki * dt;
            _ezInt += ez * _ki * dt;
            gx += _exInt;
            gy += _eyInt;
            gz += _ezInt;
        }

        // 比例校正
        gx += _kp * ex;
        gy += _kp * ey;
        gz += _kp * ez;
    }

    // 四元数积分 q += 0.5 * q ⊗ ω * dt
    float halfDt = 0.5f * dt;
    float q0 = _q0 + (-_q1*gx - _q2*gy - _q3*gz) * halfDt;
    float q1 = _q1 + ( _q0*gx + _q2*gz - _q3*gy) * halfDt;
    float q2 = _q2 + ( _q0*gy - _q1*gz + _q3*gx) * halfDt;
    float q3 = _q3 + ( _q0*gz + _q1*gy - _q2*gx) * halfDt;

    // 归一化
    float qn2 = q0*q0 + q1*q1 + q2*q2 + q3*q3;
    float inv = 1.0f / sqrtf(qn2);
    _q0 = q0 * inv;
    _q1 = q1 * inv;
    _q2 = q2 * inv;
    _q3 = q3 * inv;
}

// MARG 版: 多一路磁场叉积校正 yaw. 公式参考 Mahony 原论文.
// 若 mag≈0 (驱动失败或断线), 自动等价于 updateIMU.
void MahonyAHRS::updateMARG(float gx, float gy, float gz,
                            float ax, float ay, float az,
                            float mx, float my, float mz, float dt) {
    gx *= DEG_TO_RAD_F;
    gy *= DEG_TO_RAD_F;
    gz *= DEG_TO_RAD_F;

    float ex = 0, ey = 0, ez = 0;

    // 加速度分支: 和 updateIMU 完全一致
    float an2 = ax*ax + ay*ay + az*az;
    if (an2 > 0.0001f) {
        float inv = 1.0f / sqrtf(an2);
        ax *= inv; ay *= inv; az *= inv;

        float vx = 2.0f * (_q1*_q3 - _q0*_q2);
        float vy = 2.0f * (_q0*_q1 + _q2*_q3);
        float vz = _q0*_q0 - _q1*_q1 - _q2*_q2 + _q3*_q3;

        ex += ay*vz - az*vy;
        ey += az*vx - ax*vz;
        ez += ax*vy - ay*vx;
    }

    // 磁力计分支: 投到地面系去 tilt-compensate, 再叉积
    float mn2 = mx*mx + my*my + mz*mz;
    if (mn2 > 0.0001f) {
        float inv = 1.0f / sqrtf(mn2);
        mx *= inv; my *= inv; mz *= inv;

        // 把机体系磁场旋到地球系 h = R(q) * m
        float hx = 2.0f*(mx*(0.5f - _q2*_q2 - _q3*_q3) + my*(_q1*_q2 - _q0*_q3) + mz*(_q1*_q3 + _q0*_q2));
        float hy = 2.0f*(mx*(_q1*_q2 + _q0*_q3) + my*(0.5f - _q1*_q1 - _q3*_q3) + mz*(_q2*_q3 - _q0*_q1));
        float hz = 2.0f*(mx*(_q1*_q3 - _q0*_q2) + my*(_q2*_q3 + _q0*_q1) + mz*(0.5f - _q1*_q1 - _q2*_q2));

        // 参考磁场方向: bx 水平分量, bz 垂直分量 (地球系, 保持两分量真实对应性)
        float bx = sqrtf(hx*hx + hy*hy);
        float bz = hz;

        // 参考磁场转回机体系 w = R^T(q) * b
        float wx = 2.0f*(bx*(0.5f - _q2*_q2 - _q3*_q3) + bz*(_q1*_q3 - _q0*_q2));
        float wy = 2.0f*(bx*(_q1*_q2 - _q0*_q3) + bz*(_q0*_q1 + _q2*_q3));
        float wz = 2.0f*(bx*(_q0*_q2 + _q1*_q3) + bz*(0.5f - _q1*_q1 - _q2*_q2));

        // 磁场叉积误差 (机体系)
        ex += my*wz - mz*wy;
        ey += mz*wx - mx*wz;
        ez += mx*wy - my*wx;
    }

    // 积分 + 比例校正 (ex/ey/ez 已经包含 accel + mag 两分量)
    if (_ki > 0.0f) {
        _exInt += ex * _ki * dt;
        _eyInt += ey * _ki * dt;
        _ezInt += ez * _ki * dt;
        gx += _exInt;
        gy += _eyInt;
        gz += _ezInt;
    }
    gx += _kp * ex;
    gy += _kp * ey;
    gz += _kp * ez;

    float halfDt = 0.5f * dt;
    float q0 = _q0 + (-_q1*gx - _q2*gy - _q3*gz) * halfDt;
    float q1 = _q1 + ( _q0*gx + _q2*gz - _q3*gy) * halfDt;
    float q2 = _q2 + ( _q0*gy - _q1*gz + _q3*gx) * halfDt;
    float q3 = _q3 + ( _q0*gz + _q1*gy - _q2*gx) * halfDt;

    float qn2 = q0*q0 + q1*q1 + q2*q2 + q3*q3;
    float inv = 1.0f / sqrtf(qn2);
    _q0 = q0 * inv;
    _q1 = q1 * inv;
    _q2 = q2 * inv;
    _q3 = q3 * inv;
}
