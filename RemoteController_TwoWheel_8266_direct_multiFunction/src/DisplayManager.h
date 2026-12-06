#ifndef DISPLAY_MANAGER_H
#define DISPLAY_MANAGER_H

#include <Arduino.h>
#include <Adafruit_SSD1306.h>
#include <IPAddress.h>

class DeviceRegistry;
class JoystickReader;
class UDPManager;

enum class DisplayMode {
    RUN_MODE,
    SETTING_MODE
};

enum class SettingState {
    SHOW,       // 只读显示所有值
    MENU,       // 菜单选择
    EDITING     // 编辑选中项
};

// 双摇杆: 8项 Joy1 + 8项 Joy2 = 16 菜单项
static const uint8_t MENU_ITEM_COUNT = 16;
static const uint8_t MENU_VISIBLE    = 5;

class DisplayManager {
public:
    DisplayManager();
    ~DisplayManager();

    bool init();
    void update();

    void setMode(DisplayMode mode);
    DisplayMode getMode() const;

    // Paging
    void nextPage();
    void nextSettingPage(); // 长按 B 键在设置模式下翻页 (1/2 RC <-> 2/2 FC PID)
    uint8_t getCurrentPage() const;

    // Data setters
    void setControlSpeed(int16_t leftSpeed, int16_t rightSpeed);
    void setActualSpeed(float leftSpeed, float rightSpeed);
    void setCarIP(IPAddress ip);
    void setConnected(bool connected);
    void setCarRSSI(int32_t rssi);
    void setCarDataFresh(bool fresh);
    void setJoystickReader(JoystickReader* reader);
    void setRegistry(DeviceRegistry* registry);
    void setUDPManager(UDPManager* udp);

    // M9+: 飞控遥测 — Page 5 显示 (fresh=false 时覆盖 STALE 字样)
    // M13+: rssi = FC WiFi.RSSI() dBm, 0 表示旧 FC 无字段, Page 5 识别后不画
    void setFlightTelemetry(uint8_t mode, float r, float p, float y,
                            int32_t alt_cm, int16_t var_cms,
                            bool link, uint8_t arm_block, int8_t rssi, bool fresh);

    // Setting mode button handlers
    void onButtonA();
    void onButtonB();
    SettingState getSettingState() const;

    void showSplash();

private:
    Adafruit_SSD1306* _display;
    DisplayMode _mode;
    uint8_t _currentPage;
    uint8_t _maxPages;

    // Run mode data
    int16_t _ctrlLeftSpeed;
    int16_t _ctrlRightSpeed;
    float _actualLeftSpeed;
    float _actualRightSpeed;
    IPAddress _carIP;
    bool _connected;
    int32_t _carRSSI;
    bool _carDataFresh = false;  // 仅第一页使用, 其他页保持原连接逻辑.

    // M9+: 飞控遥测缓存 (由 main.cpp 10Hz setter 推送, drawRunPage5_Flight 读取)
    uint8_t _fcMode       = 0;
    float   _fcRoll       = 0;
    float   _fcPitch      = 0;
    float   _fcYaw        = 0;
    int32_t _fcAltitudeCm = 0;
    int16_t _fcVarioCms   = 0;
    bool    _fcLink       = false;
    uint8_t _fcArmBlock   = 0;
    int8_t  _fcRssi       = 0;   // M13: FC WiFi.RSSI() dBm, 0=旧 FC 或未知 (不画)
    bool    _fcFresh      = false;

    // Joystick reference (for voltage display & nav)
    JoystickReader* _joystickReader;

    // Device registry reference
    DeviceRegistry* _registry;

    // UDP Manager reference (for sending FC PID config)
    UDPManager* _udpManager = nullptr;

    // Setting state machine
    SettingState _settingState;
    uint8_t _menuCursor;
    uint8_t _menuScrollTop;
    float   _editingValue;
    uint32_t _lastJoyNavTime;

    // Setting Pages (1/3 RC, 2/3 EDIT PID, 3/3 FC PID CONFIRM)
    enum class PidState : uint8_t {
        IDLE = 0,
        WAITING_ACK,    // 已向飞控发送, 等待飞控回复确认包 (锁定调参与重复发送)
        CONFIRMED,      // 飞控确认成功修改并已存入 EEPROM
        TIMEOUT,        // 超时未收到确认包
        REJECTED_ARMED  // 飞控处于武装/飞行状态, 拒绝改动！
    };
    uint8_t   _settingPage     = 0;  // 0 = RC Joystick, 1 = FC PID Edit, 2 = FC PID Confirm
    uint8_t   _pidCursor       = 0;  // 0=AngleP, 1=RateP, 2=RateI, 3=RateD, 4=SEND
    PidState  _pidState        = PidState::IDLE;
    uint32_t  _pidSentTime     = 0;
    uint32_t  _pidStateTime    = 0;
    uint32_t  _pidRevertedTime = 0;
    uint32_t  _fcPidCopiedTime = 0;
    uint32_t  _fcPidQueryTime  = 0;
    uint32_t  _lastPidNavTime  = 0;
    uint8_t   _savedAngleP     = 25; // 记录上次保存的有效参数，按 A 键可还原
    uint8_t   _savedRateP      = 45;
    uint8_t   _savedRateI      = 80;
    uint8_t   _savedRateD      = 38;

    // Run mode pages
    void drawRunModePage();
    void drawRunPage1_Speed();
    void drawRunPage2_Connection();
    void drawRunPage3_Devices();
    void drawRunPage4_Joysticks();
    void drawRunPage5_Flight();     // M9+: 人工地平线 + 数字遥测

    // Setting mode pages
    void drawSettingModePage();
    void drawSettingDisplay();
    void drawSettingPage2_FCPID();
    void drawSettingPage3_FCConfirm();
    void drawSettingMenu();
    void drawSettingEditing();
    void handlePidNav();

    // Menu helpers
    float getMenuItemValue(uint8_t index);
    void  setMenuItemValue(uint8_t index, float value);
    bool  isJoy2Item(uint8_t index);
    bool  isDeadzoneItem(uint8_t index);
    bool  isFBAxisItem(uint8_t index);
    void  handleJoyNav();

    // Common
    void drawTitle(const char* title);
    void drawPageIndicator();
    void drawSignalBars(int16_t x, int16_t y, int32_t rssi);
};

#endif // DISPLAY_MANAGER_H
