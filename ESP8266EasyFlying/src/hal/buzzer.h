#ifndef BUZZER_H
#define BUZZER_H

#include <Arduino.h>
#include "../core/fc_state.h"

/**
 * 蜂鸣器 — 两个 backend (compile-time 分叉):
 *
 * [BUZZER_BACKEND_GPIO] (legacy, env:dev 回滚用)
 *   硬件: GPIO16 → 1kΩ → NPN(S8050) 基极, 基极 10kΩ 下拉; VBAT → 蜂鸣器 → NPN 集电极.
 *     GPIO16 HIGH → NPN 导通 → 蜂鸣器响
 *   GPIO16 限制: 不能 analogWrite/tone/attachInterrupt (RTC 域). 本模块只用 digitalWrite,
 *     有源蜂鸣器内部自带 ~2.4kHz 振荡电路, 不需要我们打方波.
 *
 * [BUZZER_BACKEND_MOTOR_TONE] (M12+, 默认 for env:quad/plane, -1.2g)
 *   硬件: 复用 M1 (GPIO12) → AO3400 MOS → 电机线圈. 用 tone(12, 2000) 把电机线圈
 *     当振膜发声 (同 BLHeli ESC beeper 原理, 电机不转但线圈 2kHz 震动).
 *   TIM1 互斥: tone() 和 analogWrite() 共用 TIM1. 只在 motor_pwm.stopPwm() 之后的
 *     ARM/DISARM chirp 窗口内可发声. write() 内嵌 isPwmRunning() guard, PWM 跑着时
 *     调用自动 no-op, 避免跟 PID loop 的 analogWrite 竞争.
 *   能发声的事件只有 BOOT / ARMED / DISARMED (chirp 边沿); FAILSAFE/GYRO_CAL/IMU_FAIL
 *     期间 motor PWM 持续跑, event() 过滤 → Serial 日志替代.
 *
 * 节拍分辨率: 10Hz tick = 100ms. update() 由 scheduler 周期调用.
 *
 * 两类音:
 *   - 一次性事件 (event()): BOOT/ARMED/DISARMED/.. 播完即静默
 *   - 持续音 (setFailsafe(true)): FAILSAFE 下 SOS 节拍无限循环 (motor_tone backend 下 no-op)
 * FAILSAFE 持续音优先级最高, 期间 event() 被忽略 (但状态保留, 退出 FAILSAFE 可继续)
 */

enum class BuzzerEvent : uint8_t {
    NONE,                // 静默
    BOOT,                // "pi" 单声 - 开机确认
    GYRO_CAL_START,      // "pi-pi-pi" 慢节拍 - 校准前提示勿动 (必须播完再启动校准, 否则震动污染零偏)
    GYRO_CAL_DONE,       // "pi" 单声 - 校准完成可以拿起
    IMU_FAIL,            // "piiii" 长鸣 1s - 严重错误, IMU 未检出
    STORAGE_RESET,       // "pi-pi" 两声 - EEPROM 校验失败, 已恢复默认值
    ARMED,               // "pi-pii" 短 + 长 - motors live
    DISARMED,            // "pii" 单长音 - 已解除
    FAILSAFE_RECOVER,    // "pii-pii-pii" 三长音 - 失联恢复
};

class Buzzer {
public:
    void begin();                       // pinMode OUTPUT, 立即 LOW (关闭)
    void event(BuzzerEvent e);          // 触发一次性事件 (立即生效, 覆盖上一个未播完的)
    void setFailsafe(bool on);          // 持续 SOS 开关
    void update();                      // 10Hz tick, 推进节拍
    bool isIdle() const;                // true = 当前无事件且不在 FAILSAFE (用于 setup 阻塞等播完)

private:
    BuzzerEvent _event = BuzzerEvent::NONE;
    uint8_t     _phase = 0;             // 一次性事件 phase 计数
    bool        _failsafe = false;
    uint8_t     _fsPhase = 0;           // FAILSAFE 独立 phase (不被 event 重置)

    void write(bool on);                // 底层 digitalWrite, 高有效
};

#endif // BUZZER_H
