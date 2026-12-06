#ifndef SETTINGS_H
#define SETTINGS_H

#include <Arduino.h>
#include <IPAddress.h>

/**
 * @brief 设置参数管理类
 * 集中管理所有可配置参数
 *
 * 双摇杆遥控器：
 * - Joystick 1: ADS1115 A0(UD) A1(LR), 按钮 GPIO14
 * - Joystick 2: ADS1115 A3(FB) A2(TurnLR), 按钮 ADC
 * - Button A: GPIO13, Button B: GPIO12
 */
class Settings {
public:
    // ==================== WiFi 配置 ====================
    static const char* WIFI_SSID;
    static const char* WIFI_PASSWORD;
    static const IPAddress WIFI_IP;
    static const IPAddress WIFI_GATEWAY;
    static const IPAddress WIFI_SUBNET;

    // ==================== UDP 配置 ====================
    static const uint16_t UDP_LOCAL_PORT;
    static const uint16_t UDP_REMOTE_PORT;
    static const uint32_t CAR_TIMEOUT;
    static const uint32_t CAR_STATUS_TIMEOUT;
    static const uint32_t CONTROL_KEEPALIVE_INTERVAL;

    // ==================== 设备注册中心配置 ====================
    static const uint16_t UDP_REGISTRY_PORT;
    static const uint32_t DEVICE_HEARTBEAT_INTERVAL;
    static const uint32_t DEVICE_TIMEOUT;
    static const uint8_t  MAX_DEVICES;

    // ==================== 摇杆1配置 (导航/辅助) ====================
    // Joystick 1: ADS1115 A0=UD, A1=LR
    static float joy1_voltageMaxLR;
    static float joy1_voltageMaxUD;
    static float joy1_voltageMinLR;
    static float joy1_voltageMinUD;
    static float joy1_voltageMidLR;
    static float joy1_voltageMidUD;
    static float joy1_deadzoneOffsetUD;
    static float joy1_deadzoneOffsetLR;

    static float joy1_deadzoneUDMin() { return joy1_voltageMidUD - joy1_deadzoneOffsetUD; }
    static float joy1_deadzoneUDMax() { return joy1_voltageMidUD + joy1_deadzoneOffsetUD; }
    static float joy1_deadzoneLRMin() { return joy1_voltageMidLR - joy1_deadzoneOffsetLR; }
    static float joy1_deadzoneLRMax() { return joy1_voltageMidLR + joy1_deadzoneOffsetLR; }

    // ==================== 摇杆2配置 (驱动控制) ====================
    // Joystick 2: ADS1115 A3=FB, A2=TurnLR
    static float joy2_voltageMaxFB;
    static float joy2_voltageMaxTurn;
    static float joy2_voltageMinFB;
    static float joy2_voltageMinTurn;
    static float joy2_voltageMidFB;
    static float joy2_voltageMidTurn;
    static float joy2_deadzoneOffsetFB;
    static float joy2_deadzoneOffsetTurn;

    static float joy2_deadzoneFBMin() { return joy2_voltageMidFB - joy2_deadzoneOffsetFB; }
    static float joy2_deadzoneFBMax() { return joy2_voltageMidFB + joy2_deadzoneOffsetFB; }
    static float joy2_deadzoneTurnMin() { return joy2_voltageMidTurn - joy2_deadzoneOffsetTurn; }
    static float joy2_deadzoneTurnMax() { return joy2_voltageMidTurn + joy2_deadzoneOffsetTurn; }

    // ADS1115 通道配置
    static const uint8_t ADS1115_ADDRESS;
    static const uint8_t ADS_JOY1_CHANNEL_UD;    // A0: Joystick1 上下
    static const uint8_t ADS_JOY1_CHANNEL_LR;    // A1: Joystick1 左右
    static const uint8_t ADS_JOY2_CHANNEL_TURN;  // A2: Joystick2 转向
    static const uint8_t ADS_JOY2_CHANNEL_FB;    // A3: Joystick2 前后

    // ==================== GPIO 配置 ====================
    static const uint8_t PIN_MODE_SWITCH;    // GPIO16 模式开关
    static const uint8_t PIN_JOY1_BUTTON;    // GPIO14 摇杆1按钮
    static const uint8_t PIN_BUTTON_A;       // GPIO13 Button A
    static const uint8_t PIN_BUTTON_B;       // GPIO12 Button B
    static const uint8_t PIN_SDA;
    static const uint8_t PIN_SCL;

    // 摇杆2按钮使用ESP8266 ADC引脚
    static const uint16_t JOY2_BUTTON_ADC_THRESHOLD;  // ADC阈值，低于此值视为按下

    // ==================== 显示配置 ====================
    static const uint8_t OLED_WIDTH;
    static const uint8_t OLED_HEIGHT;
    static const uint8_t OLED_ADDRESS;
    static const uint8_t RUN_MODE_PAGES;

    // ==================== 控制配置 ====================
    static const uint32_t CONTROL_INTERVAL;
    static const uint32_t DISPLAY_INTERVAL;
    static const uint32_t JOYSTICK_INTERVAL;
    static const int16_t SPEED_MIN;
    static const int16_t SPEED_MAX;

    // ==================== 按键配置 ====================
    static const uint32_t BUTTON_DEBOUNCE;

    // ==================== 飞控 PID 参数 (Betaflight 0..255 刻度) ====================
    static uint8_t fc_pid_angle_p;
    static uint8_t fc_pid_rate_p;
    static uint8_t fc_pid_rate_i;
    static uint8_t fc_pid_rate_d;

    // ==================== 方法 ====================
    static void init();
    static void save();
    static void load();
    static void resetDefaults();
};

#endif // SETTINGS_H
