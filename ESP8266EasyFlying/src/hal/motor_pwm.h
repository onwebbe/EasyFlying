#ifndef MOTOR_PWM_H
#define MOTOR_PWM_H

#include <Arduino.h>

/**
 * 电机 PWM 封装
 *   quad : analogWriteFreq(32000), PWM range 1023
 *          AO3400 N-MOS 自制 ESC, 吃高频没问题 (开关纳秒级)
 *          死区 20% (duty 205..970)
 *          M3+ (2026-10-31) 频率选择 — U 型曲线, 16kHz 是甜蜜点:
 *          ESP8266 analogWrite 是**软件 timer ISR**, 不是硬件 PWM. 两个独立损耗:
 *          (a) analogWrite 更新 duty 阻塞到当前周期结束 (单 pin 均值 = 周期/2);
 *              → 频率越低, 阻塞越大
 *          (b) 软件 PWM timer ISR 频率, 污染 I2C/浮点等所有其他段;
 *              → 频率越高, ISR 污染越大
 *          实测 ARMED motor_avg / imu_avg / cpu:
 *          2kHz  : 1700 / ?    / 85% ❌ (a) 主导: analogWrite 阻塞爆炸
 *          16kHz : 350  / 890  / 78% ✅ 平衡点
 *          32kHz : 392  / 1326 / 91% ❌ (b) 主导: I2C 被 ISR 拉长翻倍
 *          AO3400 ESC 虽吃得了 32kHz, 但 MCU 吃不了.
 *   plane: analogWriteFreq(50),    PWM range 1023
 *          ESC 1-2ms 脉冲 (duty 51..102)
 *
 * write(in[4]): in = 0..1 (归一化油门)
 *   quad : 0 -> 0 duty (停转)；(0, 1] -> duty 205..970 (死区 clamp)
 *   plane: 0 -> duty 51 (1ms, 怠速)；1 -> duty 102 (2ms, 满油)
 *
 * M12+ lifecycle (motor-as-speaker buzzer 共用 TIM1):
 *   begin()     → 只 pinMode OUTPUT + LOW, 不启 TIM1 (给 BOOT chirp + gyro_cal 留静默窗口)
 *   startPwm()  → analogWriteFreq + 首次 allOff() 写入, TIM1 开始跑, _running=true
 *   stopPwm()   → 四 pin 写 0 duty + pinMode LOW, _running=false, TIM1 让给 tone()
 *   write/allOff 要求 _running==true, 否则 no-op (保护 ARM/DISARM chirp 窗口内的误调用)
 */
class MotorPwm {
public:
    void begin();                               // 只 pinMode OUTPUT + LOW, 不启 TIM1
    void startPwm();                            // 启 TIM1 + 首次 allOff, _running=true
    void stopPwm();                             // 停 TIM1 + pin LOW, _running=false (让 tone 占 TIM1)
    void write(const float in[4]);              // 要求 _running==true
    void allOff();                              // 要求 _running==true
    bool isPwmRunning() const { return _running; }
    uint16_t duty(uint8_t channel) const { return _duty[channel]; } // 最近写入值, 非转速测量

private:
    static constexpr uint8_t PIN_M1 = 12;
    static constexpr uint8_t PIN_M2 = 13;
    static constexpr uint8_t PIN_M3 = 14;
    static constexpr uint8_t PIN_M4 = 15;

#if defined(FRAME_PLANE)
    static constexpr uint16_t PWM_FREQ_HZ = 50;
    static constexpr uint16_t DUTY_MIN    = 51;   // 1.0ms / 20ms * 1023 (ESC 怠速 / 舵机 -90°)
    static constexpr uint16_t DUTY_CENTER = 77;   // 1.5ms / 20ms * 1023 (舵机中位)
    static constexpr uint16_t DUTY_MAX    = 102;  // 2.0ms / 20ms * 1023 (ESC 满油 / 舵机 +90°)
    static constexpr uint16_t DUTY_RANGE  = 1023;
#else
    // quad (default)
    static constexpr uint16_t PWM_FREQ_HZ = 16000;   // M3+ (2026-10-31): 16kHz 是甜蜜点. 低于导致 analogWrite 阻塞爆炸; 高于导致软件 PWM ISR 污染 I2C/浮点
    static constexpr uint16_t DUTY_MIN    = 205;  // 20% 死区下沿
    static constexpr uint16_t DUTY_MAX    = 1023; // 100% 满负荷极限导通 (榨取 720 电机全部物理推力)
    static constexpr uint16_t DUTY_RANGE  = 1023;
#endif

    static uint16_t mapOne(float in);           // 通用: 0..1 → DUTY_MIN..DUTY_MAX (plane 用于 M1 电机)
#if defined(FRAME_PLANE)
    static uint16_t mapServo(float in);         // plane 舵机: 0..1 → DUTY_MIN..DUTY_MAX, 0.5=CENTER
#endif
    void writePin(uint8_t pin, uint16_t duty);

    bool _running = false;                      // M12: TIM1 当前是否被 analogWrite 占用
    uint16_t _duty[4] = {0, 0, 0, 0};
};

#endif // MOTOR_PWM_H
