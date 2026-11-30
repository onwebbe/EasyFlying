#include "cascade.h"
#include "../config/default_params.h"

void Cascade::begin() {
    using namespace DefaultParams;

    for (uint8_t i = 0; i < 2; ++i) {
        _angle[i].setGains(ANGLE_KP[i], ANGLE_KI[i], ANGLE_KD[i]);
        _angle[i].setLimits(ANGLE_I_LIMIT, RX_YAW_MAX_DPS);    // 外环 out = rate_sp, clamp 到 yaw max 同量级
        _angle[i].setDerivOnMeasurement(true);
        _angle[i].setDerivLpf(0);    // angle 环不加 D
    }
    for (uint8_t i = 0; i < 3; ++i) {
        _rate[i].setGains(RATE_KP[i], RATE_KI[i], RATE_KD[i]);
        _rate[i].setLimits(RATE_I_LIMIT, RATE_OUT_LIMIT);
        _rate[i].setDerivOnMeasurement(true);
        _rate[i].setDerivLpf(RATE_D_LPF_HZ);
    }
}

void Cascade::reset() {
    for (uint8_t i = 0; i < 2; ++i) _angle[i].reset();
    for (uint8_t i = 0; i < 3; ++i) _rate[i].reset();
}

void Cascade::updateAngle(const float sp_angle_rp[2],
                          const float meas_angle_rp[2],
                          float out_sp_rate_rp[2],
                          float dt) {
    out_sp_rate_rp[0] = _angle[0].update(sp_angle_rp[0], meas_angle_rp[0], dt);
    out_sp_rate_rp[1] = _angle[1].update(sp_angle_rp[1], meas_angle_rp[1], dt);
}

void Cascade::updateRate(const float sp_rate[3],
                         const float meas_rate[3],
                         float out[3],
                         float dt) {
    for (uint8_t i = 0; i < 3; ++i) {
        out[i] = _rate[i].update(sp_rate[i], meas_rate[i], dt);
    }
}
