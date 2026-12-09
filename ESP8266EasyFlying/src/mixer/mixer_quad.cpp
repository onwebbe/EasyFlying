#include "mixer.h"

#if defined(FRAME_QUAD) || (!defined(FRAME_QUAD) && !defined(FRAME_PLANE))

/**
 * X 构型, 内部使用 FLU 机体系 (X 前、Y 左、Z 上):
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
 * yaw (+) 俯视逆时针 → CW 电机 (M2 M4) 加, CCW 电机 (M1 M3) 减 (机身反扭矩)
 *
 * 代码里 M1..M4 对应 motor_pwm.cpp 的 PIN_M1..PIN_M4 (GPIO 12..15).
 * 真机烧好后 Motors 页测试每路物理方向，不对就在这里改符号或 pin 映射。
 */
void Mixer::mix(float throttle, float roll, float pitch, float yaw, float out[4]) {
    // 1. X 混控基础矩阵
    out[0] = throttle - roll - pitch - yaw;   // M1 前右 CCW
    out[1] = throttle + roll - pitch + yaw;   // M2 前左 CW
    out[2] = throttle + roll + pitch - yaw;   // M3 后左 CCW
    out[3] = throttle - roll + pitch + yaw;   // M4 后右 CW

    // 2. AirMode 动态防削顶平移: 仅在满油门超出 1.0 时下移 (杜绝高油门打顶失控)
    // 严禁在 min_motor < 0 时上推整体油门! 否则低油门下任何姿态微偏都会强行推高全部电机转速造成"低油门暴冲"
    float max_motor = out[0];
    for (uint8_t i = 1; i < 4; ++i) {
        if (out[i] > max_motor) max_motor = out[i];
    }

    if (max_motor > 1.0f) {
        float shift = max_motor - 1.0f;
        for (uint8_t i = 0; i < 4; ++i) {
            out[i] -= shift;
        }
    }

    // 3. 安全 clamp 0..1
    for (uint8_t i = 0; i < 4; ++i) {
        if (out[i] < 0.0f) out[i] = 0.0f;
        if (out[i] > 1.0f) out[i] = 1.0f;
    }
}

#endif // FRAME_QUAD
