#include "buzzer.h"
#include "../config/board_pins.h"
#include "motor_pwm.h"

// M12 motor-tone backend 默认开. 两 backend 只差 write() 底层实现.
#if !defined(BUZZER_BACKEND_GPIO) && !defined(BUZZER_BACKEND_MOTOR_TONE)
    // 向后兼容: 未显式定义 backend 时选 motor_tone (M12 默认方案)
    #define BUZZER_BACKEND_MOTOR_TONE 1
#endif

#if defined(BUZZER_BACKEND_MOTOR_TONE)
    // motor-as-speaker: tone(M1, 2kHz). M1 (GPIO12) 是电机 pin, 复用.
    static constexpr uint8_t  BUZ_PIN      = Pins::MOTOR_1;   // GPIO12
    static constexpr uint16_t BUZ_AUDIO_HZ = 2000;            // 电机振膜共振甜蜜点, 真机可调
    extern MotorPwm g_motor;   // main.cpp 定义, guard tone/analogWrite TIM1 冲突
#else
    static constexpr uint8_t BUZ_PIN = Pins::BUZZER;          // GPIO16 legacy
#endif

// Pattern 节拍说明 (10Hz tick = 100ms/格):
//   "pi"  = 1 格响
//   "pii" = 3 格响 (300ms, 听感明显长音)
//   间隔 1 格静 = 100ms
//
// 一次性事件 _phase 从 1 开始累加 (0 是刚触发那帧, update 自增后到 1 开始写第一格).
// 到 pattern 末尾时置 _event = NONE 并写 LOW.

void Buzzer::begin() {
#if defined(BUZZER_BACKEND_MOTOR_TONE)
    // motor_pwm.begin() 已 pinMode OUTPUT + LOW, 这里不重复设置.
    // tone() 第一次调用时 ESP8266 core 会自己 pinMode. 无需显式初始化.
    (void)BUZ_PIN;
#else
    pinMode(BUZ_PIN, OUTPUT);
    digitalWrite(BUZ_PIN, LOW);   // 高有效 NPN, LOW = 静默
#endif
}

void Buzzer::write(bool on) {
#if defined(BUZZER_BACKEND_MOTOR_TONE)
    // Guard: motor_pwm 正在跑 (TIM1 被 analogWrite 占) → tone 不能插入. 静默即可.
    if (g_motor.isPwmRunning()) {
        // 不调 noTone (若上一轮 tone 过 motor startPwm 已显式 analogWriteFreq 覆盖)
        return;
    }
    if (on) {
        tone(BUZ_PIN, BUZ_AUDIO_HZ);
    } else {
        noTone(BUZ_PIN);
        // noTone 后 pin 浮空, 显式拉低避免 MOS 栅极悬空开关噪声
        digitalWrite(BUZ_PIN, LOW);
    }
#else
    digitalWrite(BUZ_PIN, on ? HIGH : LOW);
#endif
}

void Buzzer::event(BuzzerEvent e) {
    // FAILSAFE 持续响时, 一次性事件静默排队无意义, 直接丢弃
    if (_failsafe) return;
#if defined(BUZZER_BACKEND_MOTOR_TONE)
    // motor-tone backend: 只有 ARM/DISARM 边沿会 stopPwm 让出 TIM1, 其他事件 motor 持续跑,
    // tone 发不了声. 过滤非 chirp 事件, 避免 "_event 被设了但 write() 永远静默" 的误导状态.
    // BOOT 事件例外: setup 期 motor_pwm 未 startPwm, TIM1 空闲, 能发声.
    switch (e) {
        case BuzzerEvent::BOOT:
        case BuzzerEvent::ARMED:
        case BuzzerEvent::DISARMED:
            break;   // 允许
        default:
            // GYRO_CAL_START/DONE, IMU_FAIL, STORAGE_RESET, FAILSAFE_RECOVER: 都是 motor 跑着,
            // tone 发不了. 走 Serial 日志替代 (DBG_PRINTF 在 debug_udp.h, 这里不引避免循环依赖).
            return;
    }
#endif
    _event = e;
    _phase = 0;    // 新事件从头开始, update() 自增后从 phase=1 开始出声
}

void Buzzer::setFailsafe(bool on) {
#if defined(BUZZER_BACKEND_MOTOR_TONE)
    // motor-tone backend: FAILSAFE 期间 motor_pwm 跑着做油门衰减, TIM1 不能让. 静音.
    // 失联反馈走 OLED Page 5 FS 大字 + LED SOS (M11 已实现).
    (void)on;
    _failsafe = false;
    return;
#else
    if (on && !_failsafe) {
        _fsPhase = 0;                       // 新进 FAILSAFE: SOS 从头开始
    }
    _failsafe = on;
    if (!on) {
        // 刚退出 FAILSAFE: 关蜂鸣器, 后续 event() (如 FAILSAFE_RECOVER) 正常触发
        write(false);
    }
#endif
}

bool Buzzer::isIdle() const {
    return !_failsafe && _event == BuzzerEvent::NONE;
}

void Buzzer::update() {
    // FAILSAFE 持续响优先级最高
    if (_failsafe) {
        _fsPhase++;
        // SOS: 3 短 (6 格) + 停 2 格 + 3 长 (6 格 "pi" 其实是 2 格一响) + 停 2 格 + 3 短 (6 格) + 停 8 格 = 30 格 (3s 循环)
        // 为了简化, 用和 LED SOS 完全一致的 30 格节拍, 听感和闪烁同步
        uint8_t p = _fsPhase % 30;
        bool on;
        if      (p < 6)  on = (p % 2) == 0;         // 短: 1 格响 1 格停, 3 次
        else if (p < 8)  on = false;                 // 间隔
        else if (p < 14) on = (p / 2) % 2 == 0;      // 长: 2 格响 2 格停, 3 次
        else if (p < 16) on = false;
        else if (p < 22) on = (p % 2) == 0;         // 短
        else             on = false;                 // 长间隔
        write(on);
        return;
    }

    _phase++;
    switch (_event) {
        case BuzzerEvent::NONE:
            write(false);
            break;

        case BuzzerEvent::BOOT:
            // "pi": phase 1 响
            if (_phase == 1) { write(true); }
            else             { write(false); _event = BuzzerEvent::NONE; }
            break;

        case BuzzerEvent::GYRO_CAL_START:
            // "pi-pi-pi": 1响 1停 1响 1停 1响 1停  (6 phase = 600ms)
            if (_phase == 1 || _phase == 3 || _phase == 5) write(true);
            else if (_phase <= 6)                           write(false);
            else { write(false); _event = BuzzerEvent::NONE; }
            break;

        case BuzzerEvent::GYRO_CAL_DONE:
            // "pi": phase 1 响
            if (_phase == 1) { write(true); }
            else             { write(false); _event = BuzzerEvent::NONE; }
            break;

        case BuzzerEvent::IMU_FAIL:
            // "piiiii": 10 格 (1s) 长鸣, 严重错误明显区分
            if (_phase <= 10) write(true);
            else { write(false); _event = BuzzerEvent::NONE; }
            break;

        case BuzzerEvent::STORAGE_RESET:
            // "pi-pi": 1响 1停 1响 1停  (4 phase = 400ms)
            if (_phase == 1 || _phase == 3) write(true);
            else if (_phase <= 4)           write(false);
            else { write(false); _event = BuzzerEvent::NONE; }
            break;

        case BuzzerEvent::ARMED:
            // "pi-pii": 短响 停 长响
            // 1 响, 2 停, 3-5 响 (300ms 长音), 6 停 → 6 phase (600ms)
            if      (_phase == 1)                                   write(true);
            else if (_phase == 2)                                   write(false);
            else if (_phase >= 3 && _phase <= 5)                    write(true);
            else if (_phase == 6)                                 { write(false); _event = BuzzerEvent::NONE; }
            break;

        case BuzzerEvent::DISARMED:
            // "pii": 单长音 300ms
            if (_phase <= 3) write(true);
            else { write(false); _event = BuzzerEvent::NONE; }
            break;

        case BuzzerEvent::FAILSAFE_RECOVER:
            // "pii-pii-pii": 3 组长音, 每组 3 响 1 停  (12 phase = 1.2s)
            // 1-3 响, 4 停, 5-7 响, 8 停, 9-11 响, 12 停
            if      ((_phase >= 1  && _phase <= 3) ||
                     (_phase >= 5  && _phase <= 7) ||
                     (_phase >= 9  && _phase <= 11)) write(true);
            else if (_phase <= 12)                   write(false);
            else { write(false); _event = BuzzerEvent::NONE; }
            break;
    }
}
