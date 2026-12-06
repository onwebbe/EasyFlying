#ifndef CAR_CONTROLLER_H
#define CAR_CONTROLLER_H

#include <Arduino.h>

class JoystickReader;
class UDPManager;
class WifiManager;

/**
 * @brief 小车控制逻辑类
 *
 * 使用 Joystick 2 (前后+转向) 驱动两轮差速小车。
 * 兼容性: 协议里的 leftSpeed/rightSpeed 不变 — 老的差速小车无需改动。
 *
 * 协议扩展: 同时携带 "throttle" 新字段 = 左手摇杆 UD。
 *   - 老小车: 看不到此字段, 继续用 (L+R)/2 作为油门
 *   - 新小车 (如 L298+Servo RC 车): 优先用新字段作为油门, steering 仍从 L-R 推
 *
 * 每 CONTROL_INTERVAL(20ms) 检测一次摇杆变化，
 * 有变化时立即发送，无变化时 CONTROL_KEEPALIVE_INTERVAL(100ms) 强制保活发送。
 * 状态包失联后两轮输出锁定为零, 恢复通信并回中后才允许重新行驶。
 */
class CarController {
public:
    CarController(JoystickReader& joystick, UDPManager& udp, WifiManager& wifi);
    void init();
    void update();

    int16_t getLeftSpeedCommand()  const { return _leftSpeedCmd; }
    int16_t getRightSpeedCommand() const { return _rightSpeedCmd; }
    int16_t getThrottleAlt()       const { return _throttleAlt; }  // 新: 左手 UD
    float   getActualLeftSpeed()   const;
    float   getActualRightSpeed()  const;
    bool    isCarConnected()       const;
    void    stop();
    void    triggerBtnBPulse(uint16_t durationMs = 250);

private:
    JoystickReader& _joystick;
    UDPManager&     _udp;
    WifiManager&    _wifi;

    int16_t  _leftSpeedCmd;
    int16_t  _rightSpeedCmd;
    int16_t  _throttleAlt;        // 新: 左手摇杆 UD, 作为 servo 车辆的油门
    int16_t  _rollCmd  = 0;       // 新: Joy1 LR  -100..+100
    int16_t  _pitchCmd = 0;       // 新: Joy2 FB  -100..+100
    int16_t  _yawCmd   = 0;       // 新: Joy2 Turn -100..+100
    bool     _btnA     = false;   // 新: 按钮电平采样
    bool     _btnB     = false;
    bool     _btnC     = false;   // M14+: Joy1 按入状态 (left-stick click), FC level cal 触发
    uint32_t _btnBPulseUntil = 0; // 短按 B 触发的 250ms 脉冲 (急停/Kill Switch)
    int16_t  _lastSentLeft;
    int16_t  _lastSentRight;
    int16_t  _lastSentThrottle;   // 变化检测
    int16_t  _lastSentRoll     = 9999;   // joy1_LR 独立, 不走 left/right, 必须单独跟
    int16_t  _lastSentPitch    = 9999;   // 虽然 pitch 已走 left/right, 但按钮事件可能让 pitch 单独变
    int16_t  _lastSentYaw      = 9999;
    bool     _lastSentBtnA     = false;
    bool     _lastSentBtnB     = false;
    bool     _lastSentBtnC     = false;
    uint32_t _lastControlTime;
    uint32_t _lastSendTime;
    bool _requiresNeutral = true;

    void _processJoystickInput();
    void _sendIfChanged();
};

#endif // CAR_CONTROLLER_H
