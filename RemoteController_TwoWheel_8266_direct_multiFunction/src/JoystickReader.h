#ifndef JOYSTICK_READER_H
#define JOYSTICK_READER_H

#include <Arduino.h>
#include <Adafruit_ADS1X15.h>

/**
 * @brief 双摇杆读取类
 *
 * 使用ADS1115读取两个摇杆的模拟值，处理死区，计算控制值。
 * - Joystick 1: A0(UD) A1(LR) - 用于菜单导航/辅助功能
 * - Joystick 2: A3(FB) A2(Turn) - 用于小车驱动控制
 *
 * 按钮：
 * - Joystick 1 Button: GPIO14 (数字输入)
 * - Joystick 2 Button: ESP8266 ADC (模拟输入)
 */
class JoystickReader {
public:
    JoystickReader();

    bool init();
    void update();
    void setLogEnabled(bool enable) { _logEnabled = enable; }

    // Joystick 1 (导航/辅助)
    int16_t getJoy1UD() const;       // 上下 -100~+100
    int16_t getJoy1LR() const;       // 左右 -100~+100
    float   getJoy1VoltageUD() const;
    float   getJoy1VoltageLR() const;
    bool    isJoy1ButtonPressed();    // GPIO14 按钮（带消抖，边沿事件：读一次自动清）
    // M14+: 当前"是否按住"状态 (去抖后), 不消费. 用于长按检测 (level calibration).
    bool    isJoy1ButtonDown() const { return _joy1BtnDownStable; }

    // Joystick 2 (驱动控制)
    int16_t getJoy2FB() const;       // 前后 -100~+100
    int16_t getJoy2Turn() const;     // 转向 -100~+100
    float   getJoy2VoltageFB() const;
    float   getJoy2VoltageTurn() const;
    bool    isJoy2ButtonPressed();   // ADC按钮（带消抖）

    // 轮速计算结果 (基于Joystick 2)
    int16_t getLeftWheelSpeed() const;
    int16_t getRightWheelSpeed() const;

    bool isReady() const;

private:
    Adafruit_ADS1115 _ads;
    bool _initialized;
    bool _logEnabled;

    // Joystick 1 数据
    float   _joy1_voltageUD;
    float   _joy1_voltageLR;
    int16_t _joy1_ud;
    int16_t _joy1_lr;

    // Joystick 2 数据
    float   _joy2_voltageFB;
    float   _joy2_voltageTurn;
    int16_t _joy2_fb;
    int16_t _joy2_turn;

    // 轮速
    int16_t _leftSpeed;
    int16_t _rightSpeed;

    // 按钮状态
    bool     _joy1BtnLastState;
    uint32_t _joy1BtnDebounceTime;
    bool     _joy1BtnPressed;
    bool     _joy1BtnDownStable = false;   // M14+: 当前"按住"去抖稳态 (独立于 _pressed 事件)

    bool     _joy2BtnLastState;
    uint32_t _joy2BtnDebounceTime;
    bool     _joy2BtnPressed;

    uint32_t _logCounter;

    float   rawToVoltage(int16_t rawValue);
    int16_t voltageToControl(float voltage, float vMin, float vMax, float dzMin, float dzMax);
    void    calculateWheelSpeed();
    void    updateButtons();
};

#endif // JOYSTICK_READER_H
