#ifndef MODE_MANAGER_H
#define MODE_MANAGER_H

#include <Arduino.h>

/**
 * @brief 工作模式枚举
 */
enum class WorkMode {
    RUN_MODE,       // 运行模式（遥控小车）
    SETTING_MODE    // 设置模式（参数设置）
};

/**
 * @brief 模式管理类
 *
 * 管理工作模式切换，处理按键输入。
 * GPIO16: 模式开关
 * GPIO13: Button A
 * GPIO12: Button B
 * Joystick按钮由JoystickReader处理
 */
class ModeManager {
public:
    ModeManager();
    void init();
    void update();
    WorkMode getMode() const;
    bool isRunMode() const;
    bool isSettingMode() const;
    bool isButtonAPressed();
    bool isButtonBPressed();
    bool isModeJustChanged();

private:
    WorkMode _currentMode;
    WorkMode _lastMode;
    bool _modeChanged;

    bool _buttonAPressed;
    bool _buttonBPressed;

    WorkMode readModeSwitch();
    bool readButtonA();
    bool readButtonB();
};

#endif // MODE_MANAGER_H
