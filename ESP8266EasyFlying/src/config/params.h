#pragma once
#include <Arduino.h>

class Cascade;  // fwd

struct RuntimeParams {
    uint8_t pid[10][3];
    // M4 原 4 字段 (rc_rate / rc_expo / roll_pitch_rate / yaw_rate) 对应 BF 2.4
    // 字段顺序, 和 BF 4.3 Configurator 发的 MSP_SET_RC_TUNING (23B API 1.44)
    // 字段 offset 错位 → Save 后值 reset. 这里改为透传完整 23B raw buffer,
    // SET 时整段 memcpy 存, GET 时整段回放. rc_tuning raw 不进任何飞控逻辑,
    // 只在 Configurator 和 EEPROM 之间透传, 对 PID / RX mapping 零影响.
    //
    // Byte layout (BF 4.3 crunch MSP_SET_RC_TUNING, API 1.44):
    //  [0]      RC_RATE × 100          (U8)
    //  [1]      RC_EXPO × 100          (U8)
    //  [2]      roll_rate × 100        (U8)
    //  [3]      pitch_rate × 100       (U8)
    //  [4]      yaw_rate × 100         (U8)
    //  [5]      dyn_THR_PID × 100      (U8, API<1.45)
    //  [6]      throttle_MID × 100     (U8)
    //  [7]      throttle_EXPO × 100    (U8)
    //  [8..9]   dyn_THR_breakpoint     (U16 LE, API<1.45)
    //  [10]     RC_YAW_EXPO × 100      (U8)
    //  [11]     rcYawRate × 100        (U8)
    //  [12]     rcPitchRate × 100      (U8)
    //  [13]     RC_PITCH_EXPO × 100    (U8)
    //  [14]     throttleLimitType      (U8)
    //  [15]     throttleLimitPercent   (U8)
    //  [16..17] roll_rate_limit        (U16 LE, API≥1.42)
    //  [18..19] pitch_rate_limit       (U16 LE, API≥1.42)
    //  [20..21] yaw_rate_limit         (U16 LE, API≥1.42)
    //  [22]     rates_type             (U8,  API≥1.43)
    uint8_t rc_tuning[23];

    // M14+ (2026-11-16): IMU 水平安装偏移 (deg). Joy1 长按 3s 触发标定, 存 EEPROM.
    //   飞机静止平放时采样 accel, 反算 roll/pitch 偏移; 100Hz attitude task
    //   从 Mahony 解出 Euler 后扣这两个值, 让 "平放 = 0°" 对齐机体水平面.
    //   默认 0 表示 IMU 装得完美水平 (无补偿). 典型范围 ±10°.
    float attitude_offset_roll_deg  = 0.0f;
    float attitude_offset_pitch_deg = 0.0f;
};

extern RuntimeParams g_params;

namespace Params {
    void loadDefaults();                   // fill g_params from DefaultParams BF-display defaults
    void applyToCascade(Cascade& pid);     // push g_params.pid into cascade (rate 0..2 + angle slot 7)
}
