#include "Settings.h"
#include <LittleFS.h>
#include <ArduinoJson.h>

// ==================== WiFi 配置 ====================
const char* Settings::WIFI_SSID           = "CarRemote";
const char* Settings::WIFI_PASSWORD       = "";
const IPAddress Settings::WIFI_IP         = IPAddress(192, 168, 1, 1);
const IPAddress Settings::WIFI_GATEWAY    = IPAddress(192, 168, 1, 1);
const IPAddress Settings::WIFI_SUBNET     = IPAddress(255, 255, 255, 0);

// ==================== UDP 配置 ====================
const uint16_t Settings::UDP_LOCAL_PORT           = 8266;
const uint16_t Settings::UDP_REMOTE_PORT          = 8267;
const uint32_t Settings::CAR_TIMEOUT              = 3000;
// 独立的数据有效期: 第一页和两轮安全保护使用, 不改其他页的连接判定.
const uint32_t Settings::CAR_STATUS_TIMEOUT       = 500;
// 必须明显短于小车的 500ms 控制超时, 给丢包和调度留出余量.
const uint32_t Settings::CONTROL_KEEPALIVE_INTERVAL = 100;

// ==================== 设备注册中心配置 ====================
const uint16_t Settings::UDP_REGISTRY_PORT        = 8268;
const uint32_t Settings::DEVICE_HEARTBEAT_INTERVAL = 2000;
const uint32_t Settings::DEVICE_TIMEOUT           = 6000;
const uint8_t  Settings::MAX_DEVICES              = 8;

// ==================== 摇杆1配置 (ADS1115 A0=UD, A1=LR) ====================
// 实测硬件: 电压范围 0 ~ 3.0V, 居中 ~1.5V (2026-10-31)
float Settings::joy1_voltageMaxLR     = 2.98f;
float Settings::joy1_voltageMaxUD     = 3.00f;
float Settings::joy1_voltageMinLR     = 0.0f;
float Settings::joy1_voltageMinUD     = 0.0f;
float Settings::joy1_voltageMidLR     = 1.48f;
float Settings::joy1_voltageMidUD     = 1.52f;
float Settings::joy1_deadzoneOffsetUD = 0.05f;
float Settings::joy1_deadzoneOffsetLR = 0.05f;

// ==================== 摇杆2配置 (ADS1115 A3=FB, A2=Turn) ====================
float Settings::joy2_voltageMaxFB     = 2.97f;
float Settings::joy2_voltageMaxTurn   = 2.98f;
float Settings::joy2_voltageMinFB     = 0.0f;
float Settings::joy2_voltageMinTurn   = 0.0f;
float Settings::joy2_voltageMidFB     = 1.48f;
float Settings::joy2_voltageMidTurn   = 1.50f;
float Settings::joy2_deadzoneOffsetFB   = 0.05f;
float Settings::joy2_deadzoneOffsetTurn = 0.05f;

// ==================== 飞控 PID 参数 (Betaflight 0..255 刻度) ====================
uint8_t Settings::fc_pid_angle_p = 25;
uint8_t Settings::fc_pid_rate_p  = 45;
uint8_t Settings::fc_pid_rate_i  = 80;
uint8_t Settings::fc_pid_rate_d  = 38;

// ADS1115 通道配置
const uint8_t Settings::ADS1115_ADDRESS       = 0x48;
const uint8_t Settings::ADS_JOY1_CHANNEL_UD   = 0;  // A0: Joystick1 上下
const uint8_t Settings::ADS_JOY1_CHANNEL_LR   = 1;  // A1: Joystick1 左右
const uint8_t Settings::ADS_JOY2_CHANNEL_TURN = 2;  // A2: Joystick2 转向
const uint8_t Settings::ADS_JOY2_CHANNEL_FB   = 3;  // A3: Joystick2 前后

// ==================== GPIO 配置 ====================
const uint8_t Settings::PIN_MODE_SWITCH  = 16; // GPIO16 (D0) 模式开关
const uint8_t Settings::PIN_JOY1_BUTTON  = 14; // GPIO14 (D5) 摇杆1按钮
const uint8_t Settings::PIN_BUTTON_A     = 13; // GPIO13 (D7) Button A
const uint8_t Settings::PIN_BUTTON_B     = 12; // GPIO12 (D6) Button B
const uint8_t Settings::PIN_SDA          = 4;  // GPIO4  (D2)
const uint8_t Settings::PIN_SCL          = 5;  // GPIO5  (D1)

// 摇杆2按钮 ADC 阈值 (ESP8266 ADC 0-1024, 按下时接地约<100)
const uint16_t Settings::JOY2_BUTTON_ADC_THRESHOLD = 100;

// ==================== 显示配置 ====================
const uint8_t Settings::OLED_WIDTH         = 128;
const uint8_t Settings::OLED_HEIGHT        = 64;
const uint8_t Settings::OLED_ADDRESS       = 0x3C;
const uint8_t Settings::RUN_MODE_PAGES     = 5;

// ==================== 控制配置 ====================
// CONTROL_INTERVAL 20ms (50Hz) 和 JOYSTICK_INTERVAL 同步, 匹配飞控 100Hz 轮询.
// 原值 100ms (10Hz) 导致飞控姿态/Betaflight Receiver 页响应延迟 ~130ms.
const uint32_t Settings::CONTROL_INTERVAL  = 20;
const uint32_t Settings::DISPLAY_INTERVAL  = 100;
const uint32_t Settings::JOYSTICK_INTERVAL = 20;
const int16_t  Settings::SPEED_MIN         = -99;
const int16_t  Settings::SPEED_MAX         = 99;

// ==================== 按键配置 ====================
const uint32_t Settings::BUTTON_DEBOUNCE = 50;

// ==================== 方法实现 ====================
void Settings::init() {
    if (!LittleFS.begin()) {
        Serial.println("[Settings] LittleFS mount failed, formatting...");
        LittleFS.format();
        LittleFS.begin();
    }
#ifdef WIPE_SETTINGS_ONCE
    // 一次性擦除标志: 编译烧录 env:wipe_settings 一次, 删除旧的坏值, 然后烧回正常固件.
    if (LittleFS.exists("/settings.json")) {
        LittleFS.remove("/settings.json");
        Serial.println("[Settings] *** WIPE_SETTINGS_ONCE: /settings.json removed ***");
    } else {
        Serial.println("[Settings] *** WIPE_SETTINGS_ONCE: no /settings.json to remove ***");
    }
    Serial.println("[Settings] *** 现在请烧回正常 env (env:esp12e) ***");
#endif
    load();
}

void Settings::load() {
    File file = LittleFS.open("/settings.json", "r");
    if (!file) {
        Serial.println("[Settings] No settings file, using defaults");
        return;
    }

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, file);
    file.close();

    if (err) {
        Serial.printf("[Settings] JSON parse error: %s\n", err.c_str());
        return;
    }

    // Sanity check: 校准必须满足 Min + off < Mid < Max - off (即正反两侧 range > 0).
    // 不满足则该轴整体回落默认, 防止 LittleFS 存入坏值后"推一侧死"的情况.
    auto validAxis = [](float Mn, float Mx, float Mid, float off, const char* name) -> bool {
        bool ok = (Mn < Mid - off) && (Mid + off < Mx);
        if (!ok) {
            Serial.printf("[Settings] %s invalid (Min=%.2f Mid=%.2f Max=%.2f off=%.2f) → keep defaults\n",
                name, Mn, Mid, Mx, off);
        }
        return ok;
    };

    // Joystick 1 — 先读入临时变量, sanity 通过再覆盖类静态成员
    // 兜底值 (JSON 缺字段) 与类静态初始值一致: 匹配实测硬件 0~3V 范围
    {
        float Mn  = doc["joy1_voltageMinLR"] | 0.0f;
        float Mx  = doc["joy1_voltageMaxLR"] | 2.98f;
        float Mid = doc["joy1_voltageMidLR"] | 1.48f;
        float off = doc["joy1_deadzoneOffsetLR"] | 0.05f;
        if (validAxis(Mn, Mx, Mid, off, "joy1_LR")) {
            joy1_voltageMinLR = Mn; joy1_voltageMaxLR = Mx;
            joy1_voltageMidLR = Mid; joy1_deadzoneOffsetLR = off;
        }
    }
    {
        float Mn  = doc["joy1_voltageMinUD"] | 0.0f;
        float Mx  = doc["joy1_voltageMaxUD"] | 3.00f;
        float Mid = doc["joy1_voltageMidUD"] | 1.52f;
        float off = doc["joy1_deadzoneOffsetUD"] | 0.05f;
        if (validAxis(Mn, Mx, Mid, off, "joy1_UD")) {
            joy1_voltageMinUD = Mn; joy1_voltageMaxUD = Mx;
            joy1_voltageMidUD = Mid; joy1_deadzoneOffsetUD = off;
        }
    }

    // Joystick 2
    {
        float Mn  = doc["joy2_voltageMinFB"] | 0.0f;
        float Mx  = doc["joy2_voltageMaxFB"] | 2.97f;
        float Mid = doc["joy2_voltageMidFB"] | 1.48f;
        float off = doc["joy2_deadzoneOffsetFB"] | 0.05f;
        if (validAxis(Mn, Mx, Mid, off, "joy2_FB")) {
            joy2_voltageMinFB = Mn; joy2_voltageMaxFB = Mx;
            joy2_voltageMidFB = Mid; joy2_deadzoneOffsetFB = off;
        }
    }
    {
        float Mn  = doc["joy2_voltageMinTurn"] | 0.0f;
        float Mx  = doc["joy2_voltageMaxTurn"] | 2.98f;
        float Mid = doc["joy2_voltageMidTurn"] | 1.50f;
        float off = doc["joy2_deadzoneOffsetTurn"] | 0.05f;
        if (validAxis(Mn, Mx, Mid, off, "joy2_Turn")) {
            joy2_voltageMinTurn = Mn; joy2_voltageMaxTurn = Mx;
            joy2_voltageMidTurn = Mid; joy2_deadzoneOffsetTurn = off;
        }
    }

    // 飞控 PID 参数
    fc_pid_angle_p = doc["fc_pid_angle_p"] | 25;
    fc_pid_rate_p  = doc["fc_pid_rate_p"]  | 45;
    fc_pid_rate_i  = doc["fc_pid_rate_i"]  | 80;
    fc_pid_rate_d  = doc["fc_pid_rate_d"]  | 38;

    Serial.printf("[Settings] Loaded /settings.json → J1 LR:[%.2f/%.2f/%.2f] UD:[%.2f/%.2f/%.2f] J2 FB:[%.2f/%.2f/%.2f] T:[%.2f/%.2f/%.2f]\n",
        joy1_voltageMinLR, joy1_voltageMidLR, joy1_voltageMaxLR,
        joy1_voltageMinUD, joy1_voltageMidUD, joy1_voltageMaxUD,
        joy2_voltageMinFB, joy2_voltageMidFB, joy2_voltageMaxFB,
        joy2_voltageMinTurn, joy2_voltageMidTurn, joy2_voltageMaxTurn);
}

void Settings::save() {
    JsonDocument doc;

    // Joystick 1
    doc["joy1_voltageMaxLR"]     = joy1_voltageMaxLR;
    doc["joy1_voltageMaxUD"]     = joy1_voltageMaxUD;
    doc["joy1_voltageMinLR"]     = joy1_voltageMinLR;
    doc["joy1_voltageMinUD"]     = joy1_voltageMinUD;
    doc["joy1_voltageMidLR"]     = joy1_voltageMidLR;
    doc["joy1_voltageMidUD"]     = joy1_voltageMidUD;
    doc["joy1_deadzoneOffsetUD"] = joy1_deadzoneOffsetUD;
    doc["joy1_deadzoneOffsetLR"] = joy1_deadzoneOffsetLR;

    // Joystick 2
    doc["joy2_voltageMaxFB"]     = joy2_voltageMaxFB;
    doc["joy2_voltageMaxTurn"]   = joy2_voltageMaxTurn;
    doc["joy2_voltageMinFB"]     = joy2_voltageMinFB;
    doc["joy2_voltageMinTurn"]   = joy2_voltageMinTurn;
    doc["joy2_voltageMidFB"]     = joy2_voltageMidFB;
    doc["joy2_voltageMidTurn"]   = joy2_voltageMidTurn;
    doc["joy2_deadzoneOffsetFB"]   = joy2_deadzoneOffsetFB;
    doc["joy2_deadzoneOffsetTurn"] = joy2_deadzoneOffsetTurn;

    // 飞控 PID 参数
    doc["fc_pid_angle_p"] = fc_pid_angle_p;
    doc["fc_pid_rate_p"]  = fc_pid_rate_p;
    doc["fc_pid_rate_i"]  = fc_pid_rate_i;
    doc["fc_pid_rate_d"]  = fc_pid_rate_d;

    File file = LittleFS.open("/settings.json", "w");
    if (!file) {
        Serial.println("[Settings] Failed to open settings file for writing");
        return;
    }
    serializeJson(doc, file);
    file.close();
    Serial.println("[Settings] Saved to /settings.json");
}

void Settings::resetDefaults() {
    joy1_voltageMaxLR     = 1.9f;
    joy1_voltageMaxUD     = 1.9f;
    joy1_voltageMinLR     = 0.0f;
    joy1_voltageMinUD     = 0.0f;
    joy1_voltageMidLR     = 0.99f;
    joy1_voltageMidUD     = 1.0f;
    joy1_deadzoneOffsetUD = 0.05f;
    joy1_deadzoneOffsetLR = 0.05f;

    joy2_voltageMaxFB     = 1.9f;
    joy2_voltageMaxTurn   = 1.9f;
    joy2_voltageMinFB     = 0.0f;
    joy2_voltageMinTurn   = 0.0f;
    joy2_voltageMidFB     = 1.0f;
    joy2_voltageMidTurn   = 0.99f;
    joy2_deadzoneOffsetFB   = 0.05f;
    joy2_deadzoneOffsetTurn = 0.05f;

    fc_pid_angle_p = 25;
    fc_pid_rate_p  = 45;
    fc_pid_rate_i  = 80;
    fc_pid_rate_d  = 38;
}
