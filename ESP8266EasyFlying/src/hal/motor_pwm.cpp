#include "motor_pwm.h"

// M12+: begin() 不启 TIM1 — 让 setup 顺序可控:
//   begin() → BOOT chirp (tone 借 TIM1) → gyro_cal (TIM1 必须空闲, 否则 M1 微振污染零偏) → startPwm()
// ARM/DISARM 边沿: state_machine 触发 stopPwm → buzzer chirp → startPwm.
void MotorPwm::begin() {
    pinMode(PIN_M1, OUTPUT);
    pinMode(PIN_M2, OUTPUT);
    pinMode(PIN_M3, OUTPUT);
    pinMode(PIN_M4, OUTPUT);
    // 显式 LOW: plane 舵机无 PWM = 松垂 (无害), quad 电机 MOS 关断.
    digitalWrite(PIN_M1, LOW);
    digitalWrite(PIN_M2, LOW);
    digitalWrite(PIN_M3, LOW);
    digitalWrite(PIN_M4, LOW);
    for (uint8_t i = 0; i < 4; ++i) _duty[i] = 0;
    _running = false;
}

// 启动 TIM1 并写入"静止/中立"初值. 幂等.
void MotorPwm::startPwm() {
    if (_running) return;
    // ESP8266 Arduino core: noTone() 后必须 analogWriteFreq 显式重新配置 TIM1.
    // 这里无论之前 TIM1 状态如何, 都强制一次 freq+range, 确保干净.
    analogWriteRange(DUTY_RANGE);
    analogWriteFreq(PWM_FREQ_HZ);
    _running = true;
    allOff();   // 首次写入 TIM1 开始跑 (plane: 电机怠速+舵机中位; quad: 全 0)
}

// 停 TIM1, 让 tone() 可以占用.
void MotorPwm::stopPwm() {
    if (!_running) return;
    // 先把 duty 写 0 让 ISR 停止向 pin toggle, 再切回 digital LOW.
    writePin(PIN_M1, 0);
    writePin(PIN_M2, 0);
    writePin(PIN_M3, 0);
    writePin(PIN_M4, 0);
    // ESP8266 Arduino core: pin 设为 OUTPUT + digitalWrite LOW 等效于 "停 PWM".
    // 不调 pinMode 反转, 保持 OUTPUT; digitalWrite 会覆盖 PWM 周期.
    digitalWrite(PIN_M1, LOW);
    digitalWrite(PIN_M2, LOW);
    digitalWrite(PIN_M3, LOW);
    digitalWrite(PIN_M4, LOW);
    _running = false;
}

uint16_t MotorPwm::mapOne(float in) {
#if defined(FRAME_PLANE)
    // 固定翼 M1 电机 ESC: 怠速 1ms, 满油 2ms, 不走"停转=0"
    if (in < 0.0f) in = 0.0f;
    if (in > 1.0f) in = 1.0f;
    return (uint16_t)(DUTY_MIN + in * (DUTY_MAX - DUTY_MIN));
#else
    // quad 飞行映射: 即使姿态环拉到下限 (in=0), 电机也保持在 DUTY_MIN 怠速运转,
    // 严禁在空中将电机完全断电停转! 彻底消除电机反复骤停/重启带来的 30ms 滞后与 1Hz 剧烈秋千摇摆!
    // (地面停转由 main.cpp 在油门归零时调用 allOff() 统一处理)
    if (in < 0.0f) in = 0.0f;
    if (in > 1.0f) in = 1.0f;
    uint16_t duty = (uint16_t)(DUTY_MIN + in * (DUTY_MAX - DUTY_MIN));
    return duty;
#endif
}

#if defined(FRAME_PLANE)
uint16_t MotorPwm::mapServo(float in) {
    // 舵机: 0.0 → DUTY_MIN (-90°), 0.5 → DUTY_CENTER (0°), 1.0 → DUTY_MAX (+90°)
    // mixer_plane 送 0.5 ± roll/pitch/yaw × 0.5, clamp 到 [0..1] 已在 mixer 里做.
    if (in < 0.0f) in = 0.0f;
    if (in > 1.0f) in = 1.0f;
    return (uint16_t)(DUTY_MIN + in * (DUTY_MAX - DUTY_MIN));
}
#endif

void MotorPwm::writePin(uint8_t pin, uint16_t duty) {
    analogWrite(pin, duty);
    if (pin == PIN_M1) _duty[0] = duty;
    else if (pin == PIN_M2) _duty[1] = duty;
    else if (pin == PIN_M3) _duty[2] = duty;
    else if (pin == PIN_M4) _duty[3] = duty;
}

void MotorPwm::write(const float in[4]) {
    // M12: TIM1 被 tone() 占用的 ARM/DISARM chirp 窗口内, 任何 analogWrite 会和 tone 冲突.
    // 保护性 no-op, 让上层 (main.cpp 500Hz PID) 不用处处 if-guard.
    if (!_running) return;
#if defined(FRAME_PLANE)
    // M6: M1 = motor (ESC 1-2ms), M2/M3/M4 = servos (elevator/aileron/rudder)
    writePin(PIN_M1, mapOne  (in[0]));   // throttle → ESC
    writePin(PIN_M2, mapServo(in[1]));   // elevator
    writePin(PIN_M3, mapServo(in[2]));   // aileron
    writePin(PIN_M4, mapServo(in[3]));   // rudder
#else
    writePin(PIN_M1, mapOne(in[0]));
    writePin(PIN_M2, mapOne(in[1]));
    writePin(PIN_M3, mapOne(in[2]));
    writePin(PIN_M4, mapOne(in[3]));
#endif
}

void MotorPwm::allOff() {
    // M12: 同 write(), chirp 窗口内 no-op.
    if (!_running) return;
#if defined(FRAME_PLANE)
    // M1 电机怠速 (1ms, 不是 "0"), 否则 ESC 失手刹;
    // M2/M3/M4 舵机中位 (1.5ms, 不是 "DUTY_MIN"), 否则一上电舵机打死到一端撞齿轮
    writePin(PIN_M1, DUTY_MIN);
    writePin(PIN_M2, DUTY_CENTER);
    writePin(PIN_M3, DUTY_CENTER);
    writePin(PIN_M4, DUTY_CENTER);
#else
    // quad: 四路都 0 duty 完全停转, 并强制 digitalWrite LOW 锁死 (防止 16kHz 软件 PWM 寄存器残留高电平)
    writePin(PIN_M1, 0);
    writePin(PIN_M2, 0);
    writePin(PIN_M3, 0);
    writePin(PIN_M4, 0);
    digitalWrite(PIN_M1, LOW);
    digitalWrite(PIN_M2, LOW);
    digitalWrite(PIN_M3, LOW);
    digitalWrite(PIN_M4, LOW);
#endif
}
