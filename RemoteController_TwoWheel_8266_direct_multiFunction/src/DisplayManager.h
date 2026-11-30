#ifndef DISPLAY_MANAGER_H
#define DISPLAY_MANAGER_H

#include <Arduino.h>
#include <Adafruit_SSD1306.h>
#include <IPAddress.h>

class DeviceRegistry;
class JoystickReader;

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

    // Run mode paging
    void nextPage();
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

    // Setting state machine
    SettingState _settingState;
    uint8_t _menuCursor;
    uint8_t _menuScrollTop;
    float   _editingValue;
    uint32_t _lastJoyNavTime;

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
    void drawSettingMenu();
    void drawSettingEditing();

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
