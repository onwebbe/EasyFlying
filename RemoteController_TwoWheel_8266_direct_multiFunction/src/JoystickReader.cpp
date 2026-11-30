#include "JoystickReader.h"
#include "Settings.h"
#include <Wire.h>

JoystickReader::JoystickReader()
    : _initialized(false)
    , _logEnabled(false)
    , _joy1_voltageUD(Settings::joy1_voltageMidUD)
    , _joy1_voltageLR(Settings::joy1_voltageMidLR)
    , _joy1_ud(0)
    , _joy1_lr(0)
    , _joy2_voltageFB(Settings::joy2_voltageMidFB)
    , _joy2_voltageTurn(Settings::joy2_voltageMidTurn)
    , _joy2_fb(0)
    , _joy2_turn(0)
    , _leftSpeed(0)
    , _rightSpeed(0)
    , _joy1BtnLastState(HIGH)
    , _joy1BtnDebounceTime(0)
    , _joy1BtnPressed(false)
    , _joy2BtnLastState(false)
    , _joy2BtnDebounceTime(0)
    , _joy2BtnPressed(false)
    , _logCounter(0) {
}

bool JoystickReader::init() {
    Serial.println("[Joystick] Initializing ADS1115 (dual joystick)...");

    Wire.begin(Settings::PIN_SDA, Settings::PIN_SCL);

    if (!_ads.begin(Settings::ADS1115_ADDRESS)) {
        Serial.println("[Joystick] Failed to initialize ADS1115!");
        return false;
    }

    // GAIN_ONE: +/- 4.096V, 1 bit = 0.125mV
    _ads.setGain(GAIN_ONE);

    // Joystick 1 按钮 GPIO14 上拉输入
    pinMode(Settings::PIN_JOY1_BUTTON, INPUT_PULLUP);

    _initialized = true;
    Serial.println("[Joystick] ADS1115 initialized (4 channels for 2 joysticks)");
    return true;
}

void JoystickReader::update() {
    if (!_initialized) return;

    // ---- Joystick 1: A0(UD), A1(LR) ----
    int16_t rawJ1UD = _ads.readADC_SingleEnded(Settings::ADS_JOY1_CHANNEL_UD);
    _joy1_voltageUD = rawToVoltage(rawJ1UD);

    int16_t rawJ1LR = _ads.readADC_SingleEnded(Settings::ADS_JOY1_CHANNEL_LR);
    _joy1_voltageLR = rawToVoltage(rawJ1LR);

    _joy1_ud = voltageToControl(_joy1_voltageUD,
        Settings::joy1_voltageMinUD, Settings::joy1_voltageMaxUD,
        Settings::joy1_deadzoneUDMin(), Settings::joy1_deadzoneUDMax());
    _joy1_lr = voltageToControl(_joy1_voltageLR,
        Settings::joy1_voltageMinLR, Settings::joy1_voltageMaxLR,
        Settings::joy1_deadzoneLRMin(), Settings::joy1_deadzoneLRMax());

    // ---- Joystick 2: A3(FB), A2(Turn) ----
    int16_t rawJ2FB = _ads.readADC_SingleEnded(Settings::ADS_JOY2_CHANNEL_FB);
    _joy2_voltageFB = rawToVoltage(rawJ2FB);

    int16_t rawJ2Turn = _ads.readADC_SingleEnded(Settings::ADS_JOY2_CHANNEL_TURN);
    _joy2_voltageTurn = rawToVoltage(rawJ2Turn);

    _joy2_fb = voltageToControl(_joy2_voltageFB,
        Settings::joy2_voltageMinFB, Settings::joy2_voltageMaxFB,
        Settings::joy2_deadzoneFBMin(), Settings::joy2_deadzoneFBMax());
    _joy2_turn = voltageToControl(_joy2_voltageTurn,
        Settings::joy2_voltageMinTurn, Settings::joy2_voltageMaxTurn,
        Settings::joy2_deadzoneTurnMin(), Settings::joy2_deadzoneTurnMax());

    // 基于Joystick 2计算轮速
    calculateWheelSpeed();

    // 更新按钮状态
    updateButtons();

    // 调试日志：仅运行模式下输出，每50次一次
    if (_logEnabled) {
        if (++_logCounter >= 50) {
            _logCounter = 0;
            Serial.printf("[Joy] J1: V_UD=%.2f V_LR=%.2f UD=%d LR=%d | J2: V_FB=%.2f V_T=%.2f FB=%d T=%d | L=%d R=%d\n",
                _joy1_voltageUD, _joy1_voltageLR, _joy1_ud, _joy1_lr,
                _joy2_voltageFB, _joy2_voltageTurn, _joy2_fb, _joy2_turn,
                _leftSpeed, _rightSpeed);
        }
    } else {
        _logCounter = 0;
    }
}

void JoystickReader::updateButtons() {
    uint32_t now = millis();

    // ---- Joystick 1 Button: GPIO14 (active LOW) ----
    uint8_t joy1Raw = (uint8_t)digitalRead(Settings::PIN_JOY1_BUTTON);
    if (joy1Raw == LOW && _joy1BtnLastState == HIGH) {
        _joy1BtnDebounceTime = now;
    }
    if (joy1Raw == LOW && !_joy1BtnPressed &&
        (now - _joy1BtnDebounceTime >= Settings::BUTTON_DEBOUNCE)) {
        _joy1BtnPressed = true;
    }
    if (joy1Raw == HIGH) {
        // 按钮释放时不清除pressed标志，等待消费
    }
    // M14+: 维护稳态 "是否按住" — 和 _pressed 事件独立, 用于长按检测 (level cal)
    if (joy1Raw == LOW && (now - _joy1BtnDebounceTime >= Settings::BUTTON_DEBOUNCE)) {
        _joy1BtnDownStable = true;
    } else if (joy1Raw == HIGH) {
        _joy1BtnDownStable = false;
    }
    _joy1BtnLastState = joy1Raw;

    // ---- Joystick 2 Button: ESP8266 ADC (active LOW, <threshold = pressed) ----
    uint16_t adcVal = analogRead(A0);
    bool joy2Pressed = (adcVal < Settings::JOY2_BUTTON_ADC_THRESHOLD);
    if (joy2Pressed && !_joy2BtnLastState) {
        _joy2BtnDebounceTime = now;
    }
    if (joy2Pressed && !_joy2BtnPressed &&
        (now - _joy2BtnDebounceTime >= Settings::BUTTON_DEBOUNCE)) {
        _joy2BtnPressed = true;
    }
    _joy2BtnLastState = joy2Pressed;
}

// ==================== Getters ====================

int16_t JoystickReader::getJoy1UD() const { return _joy1_ud; }
int16_t JoystickReader::getJoy1LR() const { return _joy1_lr; }
float   JoystickReader::getJoy1VoltageUD() const { return _joy1_voltageUD; }
float   JoystickReader::getJoy1VoltageLR() const { return _joy1_voltageLR; }

int16_t JoystickReader::getJoy2FB() const { return _joy2_fb; }
int16_t JoystickReader::getJoy2Turn() const { return _joy2_turn; }
float   JoystickReader::getJoy2VoltageFB() const { return _joy2_voltageFB; }
float   JoystickReader::getJoy2VoltageTurn() const { return _joy2_voltageTurn; }

int16_t JoystickReader::getLeftWheelSpeed() const { return _leftSpeed; }
int16_t JoystickReader::getRightWheelSpeed() const { return _rightSpeed; }
bool    JoystickReader::isReady() const { return _initialized; }

bool JoystickReader::isJoy1ButtonPressed() {
    bool pressed = _joy1BtnPressed;
    _joy1BtnPressed = false;
    return pressed;
}

bool JoystickReader::isJoy2ButtonPressed() {
    bool pressed = _joy2BtnPressed;
    _joy2BtnPressed = false;
    return pressed;
}

// ==================== Private ====================

float JoystickReader::rawToVoltage(int16_t rawValue) {
    // GAIN_ONE: 1 bit = 0.125mV = 0.000125V
    return rawValue * 0.000125f;
}

int16_t JoystickReader::voltageToControl(float voltage, float vMin, float vMax, float dzMin, float dzMax) {
    if (voltage >= dzMin && voltage <= dzMax) return 0;

    int16_t control = 0;
    if (voltage > dzMax) {
        float range = vMax - dzMax;
        if (range > 0) control = (int16_t)((voltage - dzMax) / range * 100.0f);
    } else {
        float range = dzMin - vMin;
        if (range > 0) control = -(int16_t)((dzMin - voltage) / range * 100.0f);
    }

    return constrain(control, Settings::SPEED_MIN, Settings::SPEED_MAX);
}

void JoystickReader::calculateWheelSpeed() {
    // 差速算法：基于 Joystick 2 (前后 + 转向)
    int32_t left  = _joy2_fb + _joy2_turn;
    int32_t right = _joy2_fb - _joy2_turn;

    // 等比缩放，防止溢出
    int32_t maxVal = max(abs(left), abs(right));
    if (maxVal > 100) {
        left  = left  * 100 / maxVal;
        right = right * 100 / maxVal;
    }

    _leftSpeed  = constrain((int16_t)left,  Settings::SPEED_MIN, Settings::SPEED_MAX);
    _rightSpeed = constrain((int16_t)right, Settings::SPEED_MIN, Settings::SPEED_MAX);
}
