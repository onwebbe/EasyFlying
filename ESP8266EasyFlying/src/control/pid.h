#ifndef CONTROL_PID_H
#define CONTROL_PID_H

#include <Arduino.h>

/**
 * 单路 PID (并联):
 *   out = Kp*e + Ki*∫e dt + Kd*de/dt
 *
 * 特性:
 *   - I 积分限幅 (抗 wind-up)
 *   - D 项一阶 LPF (时间常数由 cutoff Hz 配)
 *   - 支持用 measurement 而非 error 做 D 项 (消除 setpoint 跳变导致的 D 尖峰)
 *   - reset() 清积分 & 上次测量, 用于 ARM 瞬间
 */
class Pid {
public:
    void setGains(float kp, float ki, float kd);
    void setLimits(float i_limit, float out_limit);
    void setDerivLpf(float cutoff_hz);          // 0 = 关闭 LPF
    void setDerivOnMeasurement(bool enable);    // 默认 true

    float update(float setpoint, float measurement, float dt);
    void  reset();

    float getIntegral() const { return _i; }
    float getProportional() const { return _last_p; }
    float getDerivative() const { return _last_d; }
    float getOutput() const { return _last_output; }

private:
    float _kp = 0, _ki = 0, _kd = 0;
    float _i_limit = 1.0f, _out_limit = 1.0f;
    float _lpf_alpha = 1.0f;                    // D 项 EMA 系数
    bool  _d_on_meas = true;

    float _i = 0;
    float _last_p = 0, _last_d = 0;             // 本次 update 的诊断分项
    float _last_output = 0;
    float _prev_meas = 0;
    float _prev_err  = 0;
    float _prev_d_filt = 0;
    bool  _first = true;
};

#endif // CONTROL_PID_H
