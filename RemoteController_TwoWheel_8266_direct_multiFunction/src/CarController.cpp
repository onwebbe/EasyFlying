#include "CarController.h"
#include "JoystickReader.h"
#include "UDPManager.h"
#include "WifiManager.h"
#include "Settings.h"

CarController::CarController(JoystickReader& joystick, UDPManager& udp, WifiManager& wifi)
    : _joystick(joystick),
      _udp(udp),
      _wifi(wifi),
      _leftSpeedCmd(0),
      _rightSpeedCmd(0),
      _throttleAlt(0),
      _lastSentLeft(9999),
      _lastSentRight(9999),
      _lastSentThrottle(9999),
      _lastControlTime(0),
      _lastSendTime(0) {}

void CarController::init() {
    _requiresNeutral = true;
    _lastSentLeft     = 9999;
    _lastSentRight    = 9999;
    _lastSentThrottle = 9999;
    _lastSentRoll     = 9999;
    _lastSentPitch    = 9999;
    _lastSentYaw      = 9999;
    _lastSentBtnA     = false;
    _lastSentBtnB     = false;
    _lastControlTime  = millis();
    _lastSendTime     = millis();
}

void CarController::update() {
    uint32_t now = millis();

    if (now - _lastControlTime >= Settings::CONTROL_INTERVAL) {
        _lastControlTime = now;

        if (!_wifi.isConnected()) {
            _requiresNeutral = true;
            _leftSpeedCmd = 0;
            _rightSpeedCmd = 0;
            return;
        }

        _processJoystickInput();
        _sendIfChanged();
    }
}

void CarController::_processJoystickInput() {
    // 右手差速 (保持老小车兼容性): A3=前后, A2=转向
    int16_t throttle = _joystick.getJoy2FB();    // 前后
    int16_t steering = _joystick.getJoy2Turn();  // 转向

    // 差速算法：左轮 = throttle + steering，右轮 = throttle - steering
    int32_t left  = (int32_t)throttle + (int32_t)steering;
    int32_t right = (int32_t)throttle - (int32_t)steering;

    left  = constrain(left,  Settings::SPEED_MIN, Settings::SPEED_MAX);
    right = constrain(right, Settings::SPEED_MIN, Settings::SPEED_MAX);

    if (_udp.consumeCarLinkLost() || !_udp.isCarDataFresh()) {
        _requiresNeutral = true;
    } else if (_requiresNeutral && throttle == 0 && steering == 0 &&
               (!_udp.carUsesThrottle() || _joystick.getJoy1UD() == 0)) {
        _requiresNeutral = false;
    }
    // 不改变飞控 roll/pitch/yaw/按钮的映射.
    _leftSpeedCmd  = _requiresNeutral ? 0 : (int16_t)left;
    _rightSpeedCmd = _requiresNeutral ? 0 : (int16_t)right;

    // 新字段: 左手 UD 作为 "另一种油门信号" (给 servo 转向车辆用)
    _throttleAlt = _joystick.getJoy1UD();  // -99..99
    if (_udp.carUsesThrottle() && _requiresNeutral) _throttleAlt = 0;

    // M1 扩展: 向飞控透传 roll/pitch/yaw + 两按钮
    _rollCmd  = _joystick.getJoy1LR();     // -100..+100
    _pitchCmd = _joystick.getJoy2FB();     // -100..+100
    _yawCmd   = _joystick.getJoy2Turn();   // -100..+100
    _btnA = (digitalRead(Settings::PIN_BUTTON_A) == LOW);
    _btnB = (millis() < _btnBPulseUntil);         // 短按 B 触发的急停脉冲 (长按翻页不触发)
    _btnC = _joystick.isJoy1ButtonDown();         // M14+: Joy1 按入 → FC level cal
}

void CarController::_sendIfChanged() {
    if (!_udp.isCarConnected()) return;
    uint32_t now = millis();
    bool changed =  (_leftSpeedCmd  != _lastSentLeft)
                 || (_rightSpeedCmd != _lastSentRight)
                 || (_throttleAlt   != _lastSentThrottle)
                 || (_rollCmd       != _lastSentRoll)      // ★ roll 独立于 left/right
                 || (_pitchCmd      != _lastSentPitch)
                 || (_yawCmd        != _lastSentYaw)
                 || (_btnA          != _lastSentBtnA)
                 || (_btnB          != _lastSentBtnB)
                 || (_btnC          != _lastSentBtnC);
    bool keepalive = (now - _lastSendTime >= Settings::CONTROL_KEEPALIVE_INTERVAL);

    if (changed || keepalive) {
        _udp.sendControl(_leftSpeedCmd, _rightSpeedCmd, _throttleAlt,
                         _rollCmd, _pitchCmd, _yawCmd, _btnA, _btnB, _btnC);
        _lastSentLeft     = _leftSpeedCmd;
        _lastSentRight    = _rightSpeedCmd;
        _lastSentThrottle = _throttleAlt;
        _lastSentRoll     = _rollCmd;
        _lastSentPitch    = _pitchCmd;
        _lastSentYaw      = _yawCmd;
        _lastSentBtnA     = _btnA;
        _lastSentBtnB     = _btnB;
        _lastSentBtnC     = _btnC;
        _lastSendTime     = now;
    }
}

float CarController::getActualLeftSpeed() const {
    return _udp.getCarLeftSpeed();
}

float CarController::getActualRightSpeed() const {
    return _udp.getCarRightSpeed();
}

bool CarController::isCarConnected() const {
    return _udp.isCarConnected();
}

void CarController::triggerBtnBPulse(uint16_t durationMs) {
    _btnBPulseUntil = millis() + durationMs;
    _btnB = true;
    _sendIfChanged(); // 立即触发发送，实现 0 延迟急停！
}

void CarController::stop() {
    _requiresNeutral = true;
    _leftSpeedCmd  = 0;
    _rightSpeedCmd = 0;
    _throttleAlt   = 0;
    _rollCmd       = 0;
    _pitchCmd      = 0;
    _yawCmd        = 0;
    _btnA          = false;
    _btnB          = false;
    _btnC          = false;
    _udp.sendControl(0, 0, 0, 0, 0, 0, false, false);
    _lastSentLeft     = 0;
    _lastSentRight    = 0;
    _lastSentThrottle = 0;
    _lastSendTime     = millis();
}
