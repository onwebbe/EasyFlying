#include "mixer.h"

#if defined(FRAME_PLANE)

/**
 * 固定翼混控 (M6):
 *   out[0] = throttle                (电机 ESC, 50Hz 1-2ms)
 *   out[1] = 0.5 + pitch/2 * sign    (升降舵: 板子前俯 → PID 要抬 elevator)
 *   out[2] = 0.5 + roll /2 * sign    (副翼:  板子右倒 → PID 要左 aileron 下压)
 *   out[3] = 0.5 + yaw  /2 * sign    (方向舵)
 *
 * motor_pwm.cpp 的 plane 分支把 0..1 映射到 DUTY_MIN..DUTY_MAX (51..102).
 * 舵机中位 = duty 77 (1.5ms), 对应 out = 0.5.
 *
 * 符号翻转 (首飞实测后在 build_flags 里加对应宏):
 *   -DPLANE_ELEV_FLIP   板子前俯时 PID 把 elevator 打反
 *   -DPLANE_AILE_FLIP   板子右倒时 PID 把 aileron 打反
 *   -DPLANE_RUDD_FLIP   板子右偏航时 PID 把 rudder 打反
 *
 * 验证方法: 不接电机不接舵, 板上接 LED + 330Ω 到 M2/M3/M4, 手持板子倾斜,
 * 看哪路 LED 亮度跟板子倾斜方向反了 → 加对应 flip flag 重烧.
 */
#ifdef PLANE_ELEV_FLIP
    static constexpr float ELEV_SIGN = -1.0f;
#else
    static constexpr float ELEV_SIGN = +1.0f;
#endif
#ifdef PLANE_AILE_FLIP
    static constexpr float AILE_SIGN = -1.0f;
#else
    static constexpr float AILE_SIGN = +1.0f;
#endif
#ifdef PLANE_RUDD_FLIP
    static constexpr float RUDD_SIGN = -1.0f;
#else
    static constexpr float RUDD_SIGN = +1.0f;
#endif

void Mixer::mix(float throttle, float roll, float pitch, float yaw, float out[4]) {
    out[0] = throttle;
    out[1] = 0.5f + pitch * ELEV_SIGN * 0.5f;
    out[2] = 0.5f + roll  * AILE_SIGN * 0.5f;
    out[3] = 0.5f + yaw   * RUDD_SIGN * 0.5f;

    for (uint8_t i = 0; i < 4; ++i) {
        if (out[i] < 0.0f) out[i] = 0.0f;
        if (out[i] > 1.0f) out[i] = 1.0f;
    }
}

#endif // FRAME_PLANE
