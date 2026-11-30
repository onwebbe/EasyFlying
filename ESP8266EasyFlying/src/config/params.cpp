#include "params.h"
#include "default_params.h"
#include "../control/cascade.h"
#include <string.h>

RuntimeParams g_params = {};

namespace Params {

void loadDefaults() {
    // Load BF display values from DefaultParams
    for (uint8_t i = 0; i < 3; ++i) {
        g_params.pid[i][0] = DefaultParams::RATE_P_DISP[i];    // Rate P
        g_params.pid[i][1] = DefaultParams::RATE_I_DISP[i];    // Rate I
        g_params.pid[i][2] = DefaultParams::RATE_D_DISP[i];    // Rate D
    }
    // Angle P (slot 7): only roll/pitch, I/D = 0
    g_params.pid[7][0] = DefaultParams::ANGLE_P_DISP;
    g_params.pid[7][1] = 0;
    g_params.pid[7][2] = 0;

    // Slots 3-6, 8-9 unused (rate alt/pos/posr/navr, mag/vel)
    for (uint8_t i = 3; i < 7; ++i) {
        g_params.pid[i][0] = 0;
        g_params.pid[i][1] = 0;
        g_params.pid[i][2] = 0;
    }
    g_params.pid[8][0] = g_params.pid[8][1] = g_params.pid[8][2] = 0;
    g_params.pid[9][0] = g_params.pid[9][1] = g_params.pid[9][2] = 0;

    // RC Tuning: BF 4.3 23B 默认 (对应 Configurator Rates 页出厂值)
    //   RC_RATE=1.00, RC_EXPO=0, roll/pitch/yaw rate=0.70,
    //   throttle_MID=0.50, rcYawRate=rcPitchRate=1.00, limits=1998, rates_type=0 (BETAFLIGHT)
    static const uint8_t kRcTuningDefault[23] = {
        100,                 // [0]  RC_RATE × 100 = 1.00
        0,                   // [1]  RC_EXPO
        70, 70, 70,          // [2..4]  roll/pitch/yaw rate × 100 = 0.70
        0,                   // [5]  dyn_THR_PID (API<1.45 → 保留实值, 这里 0)
        50, 0,               // [6..7] throttle_MID=0.50, EXPO=0
        0, 0,                // [8..9] dyn_THR_breakpoint U16 = 0
        0,                   // [10] RC_YAW_EXPO
        100, 100,            // [11..12] rcYawRate=1.00, rcPitchRate=1.00
        0,                   // [13] RC_PITCH_EXPO
        0, 100,              // [14..15] throttleLimitType=0, Percent=100
        0xCE, 0x07,          // [16..17] roll_rate_limit  = 1998 (BF default)
        0xCE, 0x07,          // [18..19] pitch_rate_limit = 1998
        0xCE, 0x07,          // [20..21] yaw_rate_limit   = 1998
        0,                   // [22] rates_type = 0 (BETAFLIGHT)
    };
    memcpy(g_params.rc_tuning, kRcTuningDefault, 23);

    // M14+: 默认 IMU 安装水平 (无偏移). 用户用 Joy1 长按 3s 标定后 EEPROM 覆盖.
    g_params.attitude_offset_roll_deg  = 0.0f;
    g_params.attitude_offset_pitch_deg = 0.0f;
}

void applyToCascade(Cascade& cascade) {
    // Rate PID: slots 0..2 (roll, pitch, yaw)
    for (uint8_t axis = 0; axis < 3; ++axis) {
        float kp = g_params.pid[axis][0] * DefaultParams::RATE_P_SCALE;
        float ki = g_params.pid[axis][1] * DefaultParams::RATE_I_SCALE;
        float kd = g_params.pid[axis][2] * DefaultParams::RATE_D_SCALE;
        cascade.rateAxis(axis).setGains(kp, ki, kd);
    }

    // Angle PID: slot 7 (roll/pitch, yaw unused)
    // Only roll and pitch have angle loop
    for (uint8_t i = 0; i < 2; ++i) {
        float kp = g_params.pid[7][0] * DefaultParams::ANGLE_P_SCALE;
        // For angle loop, typically ki and kd are 0
        cascade.angleAxis(i).setGains(kp, 0.0f, 0.0f);
    }
}

} // namespace Params
