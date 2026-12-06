#include "ModeManager.h"
#include "Settings.h"

ModeManager::ModeManager()
    : _currentMode(WorkMode::RUN_MODE)
    , _lastMode(WorkMode::RUN_MODE)
    , _modeChanged(false)
    , _buttonAPressed(false)
    , _buttonBPressed(false)
    , _buttonBLongPressed(false) {
}

void ModeManager::init() {
    Serial.println("[Mode] Initializing GPIO...");
    pinMode(Settings::PIN_MODE_SWITCH, INPUT);
    pinMode(Settings::PIN_BUTTON_A, INPUT_PULLUP);
    pinMode(Settings::PIN_BUTTON_B, INPUT_PULLUP);

    _currentMode = readModeSwitch();
    _lastMode    = _currentMode;

    Serial.printf("[Mode] Initial mode: %s\n",
                  _currentMode == WorkMode::RUN_MODE ? "RUN" : "SETTING");
}

void ModeManager::update() {
    // -------- 模式开关消抖 --------
    static WorkMode pendingMode    = WorkMode::RUN_MODE;
    static uint32_t modeChangeTime = 0;
    static bool     modeStable     = true;

    WorkMode newMode = readModeSwitch();

    if (newMode != _currentMode) {
        if (modeStable) {
            pendingMode    = newMode;
            modeChangeTime = millis();
            modeStable     = false;
        } else if (newMode == pendingMode) {
            if (millis() - modeChangeTime > 100) {
                _modeChanged = true;
                _lastMode    = _currentMode;
                _currentMode = newMode;
                modeStable   = true;
                Serial.printf("[Mode] Mode changed to: %s\n",
                              _currentMode == WorkMode::RUN_MODE ? "RUN" : "SETTING");
            }
        } else {
            pendingMode    = newMode;
            modeChangeTime = millis();
        }
    } else {
        modeStable   = true;
        _modeChanged = false;
    }

    // -------- Button A (GPIO13) 检测 --------
    if (readButtonA()) {
        _buttonAPressed = true;
    }

    // -------- Button B (GPIO12) 检测 (支持短按/长按分离) --------
    updateButtonB();
}

WorkMode ModeManager::getMode() const { return _currentMode; }
bool ModeManager::isRunMode() const { return _currentMode == WorkMode::RUN_MODE; }
bool ModeManager::isSettingMode() const { return _currentMode == WorkMode::SETTING_MODE; }

bool ModeManager::isButtonAPressed() {
    bool pressed    = _buttonAPressed;
    _buttonAPressed = false;
    return pressed;
}

bool ModeManager::isButtonBPressed() {
    bool pressed    = _buttonBPressed;
    _buttonBPressed = false;
    return pressed;
}

bool ModeManager::isButtonBLongPressed() {
    bool pressed        = _buttonBLongPressed;
    _buttonBLongPressed = false;
    return pressed;
}

bool ModeManager::isModeJustChanged() {
    bool changed = _modeChanged;
    _modeChanged = false;
    return changed;
}

WorkMode ModeManager::readModeSwitch() {
    // 开关拨到"USE"端=LOW → 运行模式, 拨到"SET"端=HIGH → 设置模式
    return (digitalRead(Settings::PIN_MODE_SWITCH) == LOW)
           ? WorkMode::RUN_MODE
           : WorkMode::SETTING_MODE;
}

bool ModeManager::readButtonA() {
    static uint8_t  prevRaw = HIGH;
    static uint32_t pressAt = 0;
    static bool     fired   = false;

    uint8_t raw = (uint8_t)digitalRead(Settings::PIN_BUTTON_A);
    uint32_t now = millis();

    if (raw == LOW && prevRaw == HIGH) {
        pressAt = now;
        fired   = false;
    }

    if (raw == LOW && !fired && (now - pressAt >= Settings::BUTTON_DEBOUNCE)) {
        fired   = true;
        prevRaw = raw;
        Serial.printf("[Mode] Button A pressed (pin=%d)\n", Settings::PIN_BUTTON_A);
        return true;
    }

    if (raw == HIGH) {
        fired = false;
    }

    prevRaw = raw;
    return false;
}

void ModeManager::updateButtonB() {
    static uint8_t  prevRaw   = HIGH;
    static uint32_t pressAt   = 0;
    static bool     longFired = false;

    uint8_t raw = (uint8_t)digitalRead(Settings::PIN_BUTTON_B);
    uint32_t now = millis();

    // 刚按下边沿
    if (raw == LOW && prevRaw == HIGH) {
        pressAt   = now;
        longFired = false;
    }

    // 按住期间检测长按 (>= 500ms 触发一次长按事件，用于翻页)
    if (raw == LOW && !longFired && (now - pressAt >= 500)) {
        longFired = true;
        _buttonBLongPressed = true;
        Serial.printf("[Mode] Button B LONG pressed (>=500ms, pin=%d)\n", Settings::PIN_BUTTON_B);
    }

    // 松开边沿检测短按 (< 500ms 触发短按事件)
    if (raw == HIGH && prevRaw == LOW) {
        if (!longFired && (now - pressAt >= Settings::BUTTON_DEBOUNCE)) {
            _buttonBPressed = true;
            Serial.printf("[Mode] Button B SHORT pressed (<500ms, pin=%d)\n", Settings::PIN_BUTTON_B);
        }
        longFired = false;
    }

    prevRaw = raw;
}
