#include <Arduino.h>
#include <Wire.h>

#include "Settings.h"
#include "WifiManager.h"
#include "UDPManager.h"
#include "JoystickReader.h"
#include "CarController.h"
#include "DisplayManager.h"
#include "ModeManager.h"
#include "DeviceRegistry.h"

// ==================== 全局对象 ====================
WifiManager    wifiManager;
UDPManager     udpManager;
JoystickReader joystick;
CarController  carController(joystick, udpManager, wifiManager);
DisplayManager display;
ModeManager    modeManager;
DeviceRegistry registry;

// ==================== 定时器 ====================
static uint32_t lastDisplayTime  = 0;
static uint32_t lastJoystickTime = 0;
static uint32_t lastStatusLog    = 0;

void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.println("\n[Main] TwoWheel Remote Controller starting...");
    Serial.println("[Main] Dual joystick configuration:");
    Serial.println("[Main]   Joy1: ADS1115 A0(UD) A1(LR), Button=GPIO14");
    Serial.println("[Main]   Joy2: ADS1115 A3(FB) A2(Turn), Button=ADC");
    Serial.println("[Main]   Button A=GPIO13, Button B=GPIO12");

    // I2C 初始化
    Wire.begin(Settings::PIN_SDA, Settings::PIN_SCL);

    // 配置参数初始化
    Settings::init();

    // 模式管理初始化
    modeManager.init();
    bool initRunMode = modeManager.isRunMode();
    Serial.printf("[Main] Mode: %s\n", initRunMode ? "RUN" : "SETTING");

    // WiFi AP 启动
    wifiManager.begin();

    // UDP 开始监听
    udpManager.begin();

    // 设备注册中心初始化
    registry.begin();
    udpManager.setRegistry(&registry);
    display.setRegistry(&registry);

    // 双摇杆（ADS1115 4通道）初始化
    joystick.init();
    joystick.setLogEnabled(initRunMode);

    // 控制器初始化
    carController.init();

    // OLED 显示初始化
    display.init();
    display.setJoystickReader(&joystick);
    display.setUDPManager(&udpManager);
    display.setMode(initRunMode ? DisplayMode::RUN_MODE : DisplayMode::SETTING_MODE);

    Serial.println("[Main] Init complete.");
}

void loop() {
    uint32_t now = millis();

    // ---------- 模式管理 ----------
    modeManager.update();

    // 模式变化时同步
    if (modeManager.isModeJustChanged()) {
        bool runMode = modeManager.isRunMode();
        display.setMode(runMode ? DisplayMode::RUN_MODE : DisplayMode::SETTING_MODE);
        Serial.printf("[Mode] Mode changed to: %s\n", runMode ? "RUN" : "SETTING");

        joystick.setLogEnabled(runMode);

        if (!runMode) {
            udpManager.clearCarData();
        }

        // 消费可能同时产生的按钮事件
        modeManager.isButtonAPressed();
        modeManager.isButtonBPressed();
        modeManager.isButtonBLongPressed();
    }

    // Button B (GPIO12):
    // 1. 长按 (>=500ms): 统一翻页！
    //    - 运行模式: 循环翻页 (1..5 页), 绝不向飞控发送停机指令!
    //    - 设置模式: 循环翻页 (1/2 RC 摇杆设置 <-> 2/2 飞控 PID 调参)
    if (modeManager.isButtonBLongPressed()) {
        if (modeManager.isRunMode()) {
            display.nextPage();
            Serial.println("[Main] Long press B (>=500ms) -> RUN Next Page");
        } else {
            display.nextSettingPage();
            Serial.println("[Main] Long press B (>=500ms) -> SETTING Next Page");
        }
    }

    // 2. 短按 (<500ms):
    //    - 运行模式: 触发紧急停机 (Kill Switch / DISARM), 屏幕绝不误翻页!
    //    - 设置模式: 确认 / 进入菜单 / 发送 PID
    if (modeManager.isButtonBPressed()) {
        if (modeManager.isRunMode()) {
            carController.triggerBtnBPulse(250);
            Serial.println("[Main] Short press B (<500ms) -> Emergency Disarm (Kill Switch)");
        } else {
            display.onButtonB();
        }
    }

    // Button A (GPIO13): Cancel/Back — setting mode=返回上一层
    if (modeManager.isButtonAPressed()) {
        if (modeManager.isSettingMode()) {
            display.onButtonA();
        }
    }

    // Joystick 1 Button (GPIO14): 预留功能
    // joystick.isJoy1ButtonPressed(); // 消费事件，暂不使用

    // Joystick 2 Button (ADC): 紧急停车
    if (joystick.isJoy2ButtonPressed()) {
        if (modeManager.isRunMode()) {
            // 紧急停车
            carController.stop();
            Serial.println("[Main] Emergency stop (Joy2 button)");
        }
    }

    // ---------- 摇杆采样（50Hz = 每20ms）----------
    if (now - lastJoystickTime >= Settings::JOYSTICK_INTERVAL) {
        lastJoystickTime = now;
        joystick.update();
    }

    // ---------- UDP 接收与运行控制 ----------
    udpManager.update();
    if (modeManager.isRunMode()) {
        carController.update();
    }

    // ---------- 设备注册中心（始终运行）----------
    registry.update();

    // ---------- 显示刷新（10Hz）----------
    if (now - lastDisplayTime >= Settings::DISPLAY_INTERVAL) {
        lastDisplayTime = now;

        display.setControlSpeed(
            carController.getLeftSpeedCommand(),
            carController.getRightSpeedCommand()
        );
        display.setActualSpeed(
            carController.getActualLeftSpeed(),
            carController.getActualRightSpeed()
        );
        display.setCarIP(udpManager.getCarIP());
        display.setConnected(udpManager.isCarConnected());
        display.setCarRSSI(udpManager.getCarRSSI());
        display.setCarDataFresh(udpManager.isCarDataFresh());

        // M9+: 飞控遥测 → Page 5. 独立于小车字段, 1.5s 内无包显示 STALE
        // M13+: rssi = FC WiFi.RSSI() dBm, 0=旧 FC 协议 (Page 5 不画)
        display.setFlightTelemetry(
            udpManager.getFcMode(),
            udpManager.getFcRoll(), udpManager.getFcPitch(), udpManager.getFcYaw(),
            udpManager.getFcAltitudeCm(), udpManager.getFcVarioCms(),
            udpManager.getFcLink(), udpManager.getFcArmBlock(),
            udpManager.getFcRssi(),
            udpManager.isFlightDataFresh()
        );

        display.update();
    }

    // ---------- 定时状态日志（每5秒）----------
    if (now - lastStatusLog >= 5000) {
        lastStatusLog = now;
        uint32_t uptime = now / 1000;
        Serial.printf("[Main] WiFi=%d UDP=%d Mode=%s Uptime=%us\n",
                      (int)wifiManager.isConnected(),
                      (int)udpManager.isCarConnected(),
                      modeManager.isRunMode() ? "RUN" : "SET",
                      (unsigned int)uptime);
    }
}
