#include "mixer.h"

#if defined(FRAME_QUAD) || (!defined(FRAME_QUAD) && !defined(FRAME_PLANE))

/**
 * Betaflight 风格 X 构型:
 *
 *     机头 ↑
 *     M2 (前左 CW)   M1 (前右 CCW)
 *          ╲          ╱
 *           ╲        ╱
 *            ╲      ╱
 *             ╲    ╱
 *              ╳
 *             ╱    ╲
 *            ╱      ╲
 *           ╱        ╲
 *          ╱          ╲
 *     M3 (后左 CCW)  M4 (后右 CW)
 *
 * roll (+) 右滚  → M2 M3 加,  M1 M4 减
 * pitch (+) 前俯 → M3 M4 加 (后面升高),  M1 M2 减
 * yaw (+) 顺时针 → CW 电机 (M2 M4) 加,  CCW 电机 (M1 M3) 减
 *
 * 代码里 M1..M4 对应 motor_pwm.cpp 的 PIN_M1..PIN_M4 (GPIO 12..15).
 * 真机烧好后 Motors 页测试每路物理方向，不对就在这里改符号或 pin 映射。
 */
void Mixer::mix(float throttle, float roll, float pitch, float yaw, float out[4]) {
    // X 混控矩阵
    out[0] = throttle - roll + pitch - yaw;   // M1 前右 CCW
    out[1] = throttle + roll + pitch + yaw;   // M2 前左 CW
    out[2] = throttle + roll - pitch - yaw;   // M3 后左 CCW
    out[3] = throttle - roll - pitch + yaw;   // M4 后右 CW

    // Clamp 0..1 (负值 = 死区下沿, mixer 层统一处理, 不留给 motor_pwm)
    for (uint8_t i = 0; i < 4; ++i) {
        if (out[i] < 0.0f) out[i] = 0.0f;
        if (out[i] > 1.0f) out[i] = 1.0f;
    }
}

#endif // FRAME_QUAD
