#include "pid.h"
#include <math.h>

void Pid::setGains(float kp, float ki, float kd) {
    _kp = kp; _ki = ki; _kd = kd;
}

void Pid::setLimits(float i_limit, float out_limit) {
    _i_limit = i_limit;
    _out_limit = out_limit;
}

void Pid::setDerivLpf(float cutoff_hz) {
    if (cutoff_hz <= 0.0f) {
        _lpf_alpha = 1.0f;
        return;
    }
    // 单极 EMA: alpha = dt / (RC + dt), RC = 1/(2π fc)
    // dt 用名义 500Hz = 2ms, 实际 update 时按真实 dt 二次校正
    const float dt = 0.002f;
    const float rc = 1.0f / (2.0f * (float)M_PI * cutoff_hz);
    _lpf_alpha = dt / (rc + dt);
}

void Pid::setDerivOnMeasurement(bool enable) {
    _d_on_meas = enable;
}

float Pid::update(float setpoint, float measurement, float dt) {
    if (dt < 1e-6f) dt = 1e-6f;

    const float err = setpoint - measurement;

    // 第一次调用: 初始化历史，不输出 D
    if (_first) {
        _prev_meas = measurement;
        _prev_err  = err;
        _prev_d_filt = 0;
        _first = false;
    }

    // I 项: 梯形积分 + 限幅
    _i += _ki * err * dt;
    if (_i >  _i_limit) _i =  _i_limit;
    if (_i < -_i_limit) _i = -_i_limit;

    // D 项: 可选取 measurement (消 setpoint 阶跃) 或 error
    float d_raw;
    if (_d_on_meas) {
        d_raw = -(measurement - _prev_meas) / dt;   // 负号: dError/dt = -dMeas/dt (若 sp 恒定)
    } else {
        d_raw = (err - _prev_err) / dt;
    }
    _prev_meas = measurement;
    _prev_err  = err;

    // D 项 EMA 低通
    const float d_filt = _prev_d_filt + _lpf_alpha * (d_raw - _prev_d_filt);
    _prev_d_filt = d_filt;

    const float d_term = _kd * d_filt;

    float out = _kp * err + _i + d_term;
    _last_p = _kp * err;
    _last_d = d_term;
    if (out >  _out_limit) out =  _out_limit;
    if (out < -_out_limit) out = -_out_limit;
    _last_output = out;
    return out;
}

void Pid::reset() {
    _i = 0;
    _last_p = _last_d = 0;
    _last_output = 0;
    _prev_d_filt = 0;
    _first = true;
}
