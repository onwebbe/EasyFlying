#include "DisplayManager.h"
#include "Settings.h"
#include "DeviceRegistry.h"
#include "JoystickReader.h"
#include <Wire.h>

static const uint32_t JOY_NAV_REPEAT = 200; // ms between joystick-driven moves

// Menu item labels: Joy1 (0-7), Joy2 (8-15)
static const char* MENU_LABELS[MENU_ITEM_COUNT] = {
    "J1 MaxLR", "J1 MaxUD",
    "J1 MinLR", "J1 MinUD",
    "J1 MidLR", "J1 MidUD",
    "J1 DZ UD", "J1 DZ LR",
    "J2 MaxFB", "J2 MaxTn",
    "J2 MinFB", "J2 MinTn",
    "J2 MidFB", "J2 MidTn",
    "J2 DZ FB", "J2 DZ Tn"
};

DisplayManager::DisplayManager()
    : _display(nullptr)
    , _mode(DisplayMode::RUN_MODE)
    , _currentPage(0)
    , _maxPages(Settings::RUN_MODE_PAGES)
    , _ctrlLeftSpeed(0)
    , _ctrlRightSpeed(0)
    , _actualLeftSpeed(0)
    , _actualRightSpeed(0)
    , _carIP(0, 0, 0, 0)
    , _connected(false)
    , _carRSSI(0)
    , _joystickReader(nullptr)
    , _registry(nullptr)
    , _settingState(SettingState::SHOW)
    , _menuCursor(0)
    , _menuScrollTop(0)
    , _editingValue(0.0f)
    , _lastJoyNavTime(0) {
}

DisplayManager::~DisplayManager() {
    if (_display != nullptr) {
        delete _display;
        _display = nullptr;
    }
}

bool DisplayManager::init() {
    Serial.println("[Display] Initializing SSD1306...");
    _display = new Adafruit_SSD1306(Settings::OLED_WIDTH, Settings::OLED_HEIGHT, &Wire, -1);
    if (_display == nullptr) {
        Serial.println("[Display] Failed to allocate display!");
        return false;
    }
    if (!_display->begin(SSD1306_SWITCHCAPVCC, Settings::OLED_ADDRESS)) {
        Serial.println("[Display] SSD1306 allocation failed!");
        delete _display;
        _display = nullptr;
        return false;
    }
    _display->clearDisplay();
    _display->setTextColor(SSD1306_WHITE);
    _display->display();
    Serial.println("[Display] SSD1306 initialized successfully");
    return true;
}

void DisplayManager::update() {
    if (_display == nullptr) return;
    _display->clearDisplay();
    if (_mode == DisplayMode::RUN_MODE) {
        drawRunModePage();
    } else {
        drawSettingModePage();
    }
    _display->display();
}

void DisplayManager::setMode(DisplayMode mode) {
    if (_mode != mode) {
        _mode = mode;
        _currentPage = 0;
        _maxPages = Settings::RUN_MODE_PAGES;
        _settingState = SettingState::SHOW;
    }
}

DisplayMode DisplayManager::getMode() const { return _mode; }

void DisplayManager::nextPage() {
    _currentPage = (_currentPage + 1) % _maxPages;
}

uint8_t DisplayManager::getCurrentPage() const { return _currentPage; }

void DisplayManager::setControlSpeed(int16_t l, int16_t r) { _ctrlLeftSpeed = l; _ctrlRightSpeed = r; }
void DisplayManager::setActualSpeed(float l, float r) { _actualLeftSpeed = l; _actualRightSpeed = r; }
void DisplayManager::setCarIP(IPAddress ip) { _carIP = ip; }
void DisplayManager::setConnected(bool c) { _connected = c; }
void DisplayManager::setCarRSSI(int32_t rssi) { _carRSSI = rssi; }
void DisplayManager::setCarDataFresh(bool fresh) { _carDataFresh = fresh; }
void DisplayManager::setJoystickReader(JoystickReader* reader) { _joystickReader = reader; }
void DisplayManager::setRegistry(DeviceRegistry* registry) { _registry = registry; }

// M9+: 飞控遥测 setter — 由 main.cpp 10Hz 块调用, 推送 UDPManager 缓存的最新一帧
// M13+: rssi 新增 — FC WiFi.RSSI() dBm, 0 表示旧 FC 协议 (Page 5 不画)
void DisplayManager::setFlightTelemetry(uint8_t mode, float r, float p, float y,
                                        int32_t alt_cm, int16_t var_cms,
                                        bool link, uint8_t arm_block, int8_t rssi, bool fresh) {
    _fcMode       = mode;
    _fcRoll       = r;
    _fcPitch      = p;
    _fcYaw        = y;
    _fcAltitudeCm = alt_cm;
    _fcVarioCms   = var_cms;
    _fcLink       = link;
    _fcArmBlock   = arm_block;
    _fcRssi       = rssi;
    _fcFresh      = fresh;
}
SettingState DisplayManager::getSettingState() const { return _settingState; }

// ==================== Button Handlers ====================

void DisplayManager::onButtonA() {
    // Button A = Cancel / Back
    switch (_settingState) {
        case SettingState::SHOW:
            // 已在最外层，无操作
            break;
        case SettingState::MENU:
            _settingState = SettingState::SHOW;
            Serial.println("[Display] A: MENU -> DISPLAY");
            break;
        case SettingState::EDITING:
            _settingState = SettingState::MENU;
            Serial.println("[Display] A: Edit cancelled -> MENU");
            break;
    }
}

void DisplayManager::onButtonB() {
    // Button B = Enter / Confirm
    switch (_settingState) {
        case SettingState::SHOW:
            _settingState = SettingState::MENU;
            Serial.println("[Display] B: SHOW -> MENU");
            break;
        case SettingState::MENU:
            _editingValue = getMenuItemValue(_menuCursor);
            _settingState = SettingState::EDITING;
            _lastJoyNavTime = millis();
            Serial.printf("[Display] B: Editing item %d: %s\n", _menuCursor, MENU_LABELS[_menuCursor]);
            break;
        case SettingState::EDITING:
            if (isDeadzoneItem(_menuCursor)) {
                // 死区用摇杆调节后的值
                setMenuItemValue(_menuCursor, _editingValue);
            } else if (_joystickReader) {
                // 非死区项：捕获对应轴的当前电压
                float captured = 0.0f;
                if (isFBAxisItem(_menuCursor)) {
                    captured = isJoy2Item(_menuCursor)
                        ? _joystickReader->getJoy2VoltageFB()
                        : _joystickReader->getJoy1VoltageUD();
                } else {
                    captured = isJoy2Item(_menuCursor)
                        ? _joystickReader->getJoy2VoltageTurn()
                        : _joystickReader->getJoy1VoltageLR();
                }
                setMenuItemValue(_menuCursor, captured);
            }
            Settings::save();
            _settingState = SettingState::MENU;
            Serial.printf("[Display] Value confirmed for item %d\n", _menuCursor);
            break;
    }
}

// ==================== Menu Helpers ====================

float DisplayManager::getMenuItemValue(uint8_t idx) {
    switch (idx) {
        // Joy1
        case 0:  return Settings::joy1_voltageMaxLR;
        case 1:  return Settings::joy1_voltageMaxUD;
        case 2:  return Settings::joy1_voltageMinLR;
        case 3:  return Settings::joy1_voltageMinUD;
        case 4:  return Settings::joy1_voltageMidLR;
        case 5:  return Settings::joy1_voltageMidUD;
        case 6:  return Settings::joy1_deadzoneOffsetUD;
        case 7:  return Settings::joy1_deadzoneOffsetLR;
        // Joy2
        case 8:  return Settings::joy2_voltageMaxFB;
        case 9:  return Settings::joy2_voltageMaxTurn;
        case 10: return Settings::joy2_voltageMinFB;
        case 11: return Settings::joy2_voltageMinTurn;
        case 12: return Settings::joy2_voltageMidFB;
        case 13: return Settings::joy2_voltageMidTurn;
        case 14: return Settings::joy2_deadzoneOffsetFB;
        case 15: return Settings::joy2_deadzoneOffsetTurn;
        default: return 0.0f;
    }
}

void DisplayManager::setMenuItemValue(uint8_t idx, float val) {
    switch (idx) {
        // Joy1
        case 0:  Settings::joy1_voltageMaxLR     = val; break;
        case 1:  Settings::joy1_voltageMaxUD     = val; break;
        case 2:  Settings::joy1_voltageMinLR     = val; break;
        case 3:  Settings::joy1_voltageMinUD     = val; break;
        case 4:  Settings::joy1_voltageMidLR     = val; break;
        case 5:  Settings::joy1_voltageMidUD     = val; break;
        case 6:  Settings::joy1_deadzoneOffsetUD = val; break;
        case 7:  Settings::joy1_deadzoneOffsetLR = val; break;
        // Joy2
        case 8:  Settings::joy2_voltageMaxFB     = val; break;
        case 9:  Settings::joy2_voltageMaxTurn   = val; break;
        case 10: Settings::joy2_voltageMinFB     = val; break;
        case 11: Settings::joy2_voltageMinTurn   = val; break;
        case 12: Settings::joy2_voltageMidFB     = val; break;
        case 13: Settings::joy2_voltageMidTurn   = val; break;
        case 14: Settings::joy2_deadzoneOffsetFB   = val; break;
        case 15: Settings::joy2_deadzoneOffsetTurn = val; break;
    }
}

bool DisplayManager::isJoy2Item(uint8_t idx) {
    return idx >= 8;
}

bool DisplayManager::isDeadzoneItem(uint8_t idx) {
    return (idx == 6 || idx == 7 || idx == 14 || idx == 15);
}

bool DisplayManager::isFBAxisItem(uint8_t idx) {
    // Items that correspond to UD/FB axis (not LR/Turn)
    // Joy1: idx 1(MaxUD), 3(MinUD), 5(MidUD), 6(DZ_UD)
    // Joy2: idx 8(MaxFB), 10(MinFB), 12(MidFB), 14(DZ_FB)
    return (idx == 1 || idx == 3 || idx == 5 || idx == 6 ||
            idx == 8 || idx == 10 || idx == 12 || idx == 14);
}

void DisplayManager::handleJoyNav() {
    if (!_joystickReader) return;

    uint32_t now = millis();
    if (now - _lastJoyNavTime < JOY_NAV_REPEAT) return;

    // 使用Joystick 1的UD轴进行菜单导航
    float voltage = _joystickReader->getJoy1VoltageUD();
    float mid = Settings::joy1_voltageMidUD;
    float threshold = Settings::joy1_deadzoneOffsetUD + 0.10f;

    if (voltage > mid + threshold) {
        if (_menuCursor > 0) {
            _menuCursor--;
            if (_menuCursor < _menuScrollTop) _menuScrollTop = _menuCursor;
        }
        _lastJoyNavTime = now;
    } else if (voltage < mid - threshold) {
        if (_menuCursor < MENU_ITEM_COUNT - 1) {
            _menuCursor++;
            if (_menuCursor >= _menuScrollTop + MENU_VISIBLE) {
                _menuScrollTop = _menuCursor - MENU_VISIBLE + 1;
            }
        }
        _lastJoyNavTime = now;
    }
}

// ==================== Splash ====================

void DisplayManager::showSplash() {
    if (_display == nullptr) return;
    _display->clearDisplay();
    _display->setTextSize(2);
    _display->setCursor(10, 5);
    _display->println("TwoWheel");
    _display->setCursor(10, 25);
    _display->println("Remote");
    _display->setTextSize(1);
    _display->setCursor(40, 55);
    _display->println("v1.0");
    _display->display();
}

// ==================== Run Mode Pages ====================

void DisplayManager::drawRunModePage() {
    switch (_currentPage) {
        case 0:  drawRunPage1_Speed();      break;
        case 1:  drawRunPage2_Connection();  break;
        case 2:  drawRunPage3_Devices();     break;
        case 3:  drawRunPage4_Joysticks();   break;
        case 4:  drawRunPage5_Flight();      break;
        default: drawRunPage1_Speed();       break;
    }
}

void DisplayManager::drawRunPage1_Speed() {
    drawTitle("RUN - Speed");
    _display->setTextSize(1);
    if (!_carDataFresh) {
        // 失联只画一个 X, 不继续展示旧 RSSI.
        _display->drawLine(116, 1, 122, 7, SSD1306_WHITE);
        _display->drawLine(122, 1, 116, 7, SSD1306_WHITE);
    } else if (_carRSSI < 0 && _carRSSI >= -127) {
        char signal[5];
        snprintf(signal, sizeof(signal), "%ld", (long)_carRSSI);
        _display->setCursor(Settings::OLED_WIDTH - strlen(signal) * 6, 0);
        _display->print(signal);
    } else {
        _display->setCursor(Settings::OLED_WIDTH - 12, 0);
        _display->print("--");  // 已收到数据, 但 RSSI 未知.
    }

    _display->setCursor(0, 16);
    _display->print("Ctrl: L:");
    _display->print(_ctrlLeftSpeed >= 0 ? "+" : "");
    _display->print(_ctrlLeftSpeed);
    _display->print(" R:");
    _display->print(_ctrlRightSpeed >= 0 ? "+" : "");
    _display->println(_ctrlRightSpeed);

    _display->setCursor(0, 26);
    _display->print("RPM:  L:");
    if (_carDataFresh) {
        _display->print(_actualLeftSpeed >= 0 ? "+" : "");
        _display->print(_actualLeftSpeed, 1);
        _display->print(" R:");
        _display->print(_actualRightSpeed >= 0 ? "+" : "");
        _display->println(_actualRightSpeed, 1);
    } else {
        _display->println("-- R:--");
    }

    // 显示两个摇杆的电压
    if (_joystickReader) {
        _display->setCursor(0, 36);
        _display->print("J1:");
        _display->print(_joystickReader->getJoy1VoltageUD(), 1);
        _display->print("/");
        _display->print(_joystickReader->getJoy1VoltageLR(), 1);
        _display->print(" J2:");
        _display->print(_joystickReader->getJoy2VoltageFB(), 1);
        _display->print("/");
        _display->print(_joystickReader->getJoy2VoltageTurn(), 1);
    }

    _display->setCursor(0, 46);
    _display->print("Status: ");
    _display->println(_carDataFresh ? "Connected" : "Waiting...");

    drawPageIndicator();
}

void DisplayManager::drawRunPage2_Connection() {
    drawTitle("RUN - Connection");
    _display->setTextSize(1);

    _display->setCursor(0, 16);
    _display->print("Status: ");
    _display->println(_connected ? "Connected" : "Waiting...");

    _display->setCursor(0, 28);
    _display->print("Car IP:");
    _display->setCursor(0, 40);
    if (_connected) {
        _display->print(_carIP[0]); _display->print(".");
        _display->print(_carIP[1]); _display->print(".");
        _display->print(_carIP[2]); _display->print(".");
        _display->println(_carIP[3]);
    } else {
        _display->println("N/A");
    }

    _display->setCursor(0, 52);
    _display->print("RSSI: ");
    _display->print(_carRSSI);
    _display->println(" dBm");

    drawPageIndicator();
}

void DisplayManager::drawRunPage3_Devices() {
    drawTitle("RUN - Devices");
    _display->setTextSize(1);

    if (!_registry) {
        _display->setCursor(0, 20);
        _display->println("No registry");
        drawPageIndicator();
        return;
    }

    const DeviceEntry* devices = _registry->getDevices();
    uint8_t count = _registry->getActiveCount();

    _display->setCursor(0, 12);
    _display->print("Online: ");
    _display->println(count);

    uint8_t y = 22;
    for (uint8_t i = 0; i < 8 && y < 56; i++) {
        if (!devices[i].active) continue;
        _display->setCursor(0, y);
        _display->print(devices[i].role);
        _display->print(" ");
        _display->print(devices[i].ip[2]);
        _display->print(".");
        _display->print(devices[i].ip[3]);
        _display->print(":");
        _display->print(devices[i].port);
        y += 10;
    }

    drawPageIndicator();
}

void DisplayManager::drawRunPage4_Joysticks() {
    drawTitle("RUN - Input Debug");
    _display->setTextSize(1);

    if (_joystickReader) {
        // Joystick 1: voltage and control values
        _display->setCursor(0, 12);
        _display->print("J1 UD:");
        _display->print(_joystickReader->getJoy1VoltageUD(), 2);
        _display->print("V ");
        _display->print(_joystickReader->getJoy1UD());

        _display->setCursor(0, 22);
        _display->print("J1 LR:");
        _display->print(_joystickReader->getJoy1VoltageLR(), 2);
        _display->print("V ");
        _display->print(_joystickReader->getJoy1LR());

        // Joystick 2: voltage and control values
        _display->setCursor(0, 32);
        _display->print("J2 FB:");
        _display->print(_joystickReader->getJoy2VoltageFB(), 2);
        _display->print("V ");
        _display->print(_joystickReader->getJoy2FB());

        _display->setCursor(0, 42);
        _display->print("J2 Tn:");
        _display->print(_joystickReader->getJoy2VoltageTurn(), 2);
        _display->print("V ");
        _display->print(_joystickReader->getJoy2Turn());
    }

    // Button states: read live GPIO/ADC
    _display->setCursor(0, 54);
    bool j1Btn = (digitalRead(Settings::PIN_JOY1_BUTTON) == LOW);
    bool btnA  = (digitalRead(Settings::PIN_BUTTON_A) == LOW);
    bool btnB  = (digitalRead(Settings::PIN_BUTTON_B) == LOW);
    uint16_t adcVal = analogRead(A0);
    bool j2Btn = (adcVal < Settings::JOY2_BUTTON_ADC_THRESHOLD);

    _display->print("J1:");
    _display->print(j1Btn ? "ON" : "--");
    _display->print(" J2:");
    _display->print(j2Btn ? "ON" : "--");
    _display->print(" A:");
    _display->print(btnA ? "ON" : "--");
    _display->print(" B:");
    _display->print(btnB ? "ON" : "--");

    drawPageIndicator();
}

// ==================== M9+: Flight Telemetry Page ====================
// 布局 (128×64):
//   顶行: "Run - Fly"  + 右侧 mode 文字 (DIS/ARM?/ARM/FS)
//   左半 (0..52): 固定水平参考线 + 飞机轮廓(随 roll 旋转, pitch 上下平移)
//   右半 (56..127): 4 行数字遥测 A/V/R/P/B
//   底行: 页码指示 + L+ / L- 链路
//
// 视角: **第三人称** (从飞机后方看) — 用户直接看到飞机的真实姿态.
//   roll+  = 右翼下沉 → 飞机轮廓顺时针旋转 (SSD1306 y 轴向下, +roll_rad 刚好对应)
//   pitch+ = 机头上仰 → 飞机轮廓向上平移 (cy_adj = cy - pit_off)
// 地平线是**固定水平参考线**, 不随 FC 旋转 — 用户靠飞机相对参考线的倾斜/偏移读姿态.
void DisplayManager::drawRunPage5_Flight() {
    drawTitle("Run - Fly");
    _display->setTextSize(1);

    // 顶行右侧 mode 文字 (ARMED/DISARMED/ARMING/FAILSAFE)
    const char* modeStr = "???";
    switch (_fcMode) {
        case 0: modeStr = "DIS";  break;
        case 1: modeStr = "ARM?"; break;
        case 2: modeStr = "ARM"; break;
        case 3: modeStr = "FS";   break;
    }
    _display->setCursor(100, 1);
    _display->print(modeStr);

    // ---- 左半 固定水平参考线 (地面) ----
    const int16_t cx = 26, cy = 36;
    _display->drawLine(cx - 20, cy, cx + 20, cy, SSD1306_WHITE);
    _display->drawLine(cx - 20, cy - 2, cx - 20, cy + 2, SSD1306_WHITE);  // 左端刻度
    _display->drawLine(cx + 20, cy - 2, cx + 20, cy + 2, SSD1306_WHITE);  // 右端刻度

    // ---- Roll 横线: 一条过 (cx,cy) 的横线, 随 roll 旋转 ----
    // Roll+ 右翼下沉 → 顺时针转 (SSD1306 y 向下, +ang 直接对应)
    const float ang = _fcRoll * (3.14159265f / 180.0f);
    const float cs = cosf(ang), sn = sinf(ang);
    const int16_t half = 16;
    int16_t rx1 = cx + (int16_t)(-half * cs);
    int16_t ry1 = cy + (int16_t)(-half * sn);
    int16_t rx2 = cx + (int16_t)( half * cs);
    int16_t ry2 = cy + (int16_t)( half * sn);
    _display->drawLine(rx1, ry1, rx2, ry2, SSD1306_WHITE);
    // 两端加小圆点, 让 roll 方向明显 (对比固定水平参考线)
    _display->fillCircle(rx1, ry1, 1, SSD1306_WHITE);
    _display->fillCircle(rx2, ry2, 1, SSD1306_WHITE);

    // ---- 中部 垂直 Pitch 尺 (x=49..53, y=14..54, 40px 对应 ±45°) ----
    const int16_t pcx = 51;           // 尺中轴 x
    const int16_t pcy = 34;           // 零刻度 y
    _display->drawLine(pcx, 14, pcx, 54, SSD1306_WHITE);           // 主轴
    _display->drawLine(pcx - 2, 14, pcx + 2, 14, SSD1306_WHITE);   // +45° 顶端刻度
    _display->drawLine(pcx - 2, 54, pcx + 2, 54, SSD1306_WHITE);   // -45° 底端刻度
    _display->drawPixel(pcx - 1, 21, SSD1306_WHITE);               // +30°
    _display->drawPixel(pcx + 1, 21, SSD1306_WHITE);
    _display->drawPixel(pcx - 1, 27, SSD1306_WHITE);               // +15°
    _display->drawPixel(pcx + 1, 27, SSD1306_WHITE);
    _display->drawLine(pcx - 2, pcy, pcx + 2, pcy, SSD1306_WHITE); // 0° 居中粗刻度
    _display->drawPixel(pcx - 1, 41, SSD1306_WHITE);               // -15°
    _display->drawPixel(pcx + 1, 41, SSD1306_WHITE);
    _display->drawPixel(pcx - 1, 47, SSD1306_WHITE);               // -30°
    _display->drawPixel(pcx + 1, 47, SSD1306_WHITE);
    // 当前 pitch: 滑动三角指针. pitch+ (机头上仰) → 指针向上 (y 减小)
    int16_t pit_off = (int16_t)(_fcPitch * 20.0f / 45.0f);
    if (pit_off > 20)  pit_off = 20;
    if (pit_off < -20) pit_off = -20;
    const int16_t py = pcy - pit_off;
    _display->fillTriangle(pcx - 4, py - 2, pcx - 4, py + 2, pcx, py, SSD1306_WHITE);  // 左向右三角

    // ---- 右半 数字遥测 ----
    _display->setCursor(56, 14);
    _display->print("A:");
    _display->print((long)_fcAltitudeCm);        // cm
    _display->setCursor(56, 24);
    _display->print("V:");
    if (_fcVarioCms >= 0) _display->print("+");
    _display->print((int)_fcVarioCms);           // cm/s
    _display->setCursor(56, 34);
    _display->print("R");
    _display->print((int)_fcRoll);
    _display->print(" P");
    _display->print((int)_fcPitch);
    _display->setCursor(56, 44);
    _display->print("B:0x");
    _display->print(_fcArmBlock, HEX);           // arm_block 掩码

    // ---- STALE 覆盖 (1.5s 未收到 fc_telem 包, 覆盖 pitch 尺 + 右半数字) ----
    if (!_fcFresh) {
        _display->fillRect(48, 20, 80, 24, SSD1306_WHITE);
        _display->setTextColor(SSD1306_BLACK);
        _display->setCursor(66, 28);
        _display->print("STALE");
        _display->setTextColor(SSD1306_WHITE);
    }

    // ---- 底行 link 状态 ----
    _display->setCursor(0, 56);
    _display->print(_fcLink ? "L+" : "L-");

    // M13: FC WiFi RSSI (dBm). _fcRssi=0 → 旧 FC 无字段 / 未知, 不画
    //      典型值 -30 (极近) ~ -90 (边缘), 6 字符 "-55dBm" 36px, 页码在 x=104 不冲突
    if (_fcRssi != 0) {
        _display->setCursor(18, 56);
        _display->print(_fcRssi);
        _display->print("dBm");
    }

    drawPageIndicator();
}

// ==================== Setting Mode Pages ====================

void DisplayManager::drawSettingModePage() {
    switch (_settingState) {
        case SettingState::SHOW:     drawSettingDisplay();  break;
        case SettingState::MENU:     drawSettingMenu();     break;
        case SettingState::EDITING:  drawSettingEditing();  break;
    }
}

void DisplayManager::drawSettingDisplay() {
    drawTitle("SETTINGS");
    _display->setTextSize(1);

    // Joy1 info
    _display->setCursor(0, 12);
    _display->print("J1 Max:");
    _display->print(Settings::joy1_voltageMaxUD, 1);
    _display->print("/");
    _display->print(Settings::joy1_voltageMaxLR, 1);
    _display->print(" Mid:");
    _display->print(Settings::joy1_voltageMidUD, 1);

    _display->setCursor(0, 22);
    _display->print("J2 Max:");
    _display->print(Settings::joy2_voltageMaxFB, 1);
    _display->print("/");
    _display->print(Settings::joy2_voltageMaxTurn, 1);
    _display->print(" Mid:");
    _display->print(Settings::joy2_voltageMidFB, 1);

    // 实时电压
    if (_joystickReader) {
        _display->setCursor(0, 34);
        _display->print("Now J1:");
        _display->print(_joystickReader->getJoy1VoltageUD(), 2);
        _display->print("/");
        _display->print(_joystickReader->getJoy1VoltageLR(), 2);

        _display->setCursor(0, 44);
        _display->print("Now J2:");
        _display->print(_joystickReader->getJoy2VoltageFB(), 2);
        _display->print("/");
        _display->print(_joystickReader->getJoy2VoltageTurn(), 2);
    }

    _display->setCursor(0, 56);
    IPAddress ip = Settings::WIFI_IP;
    _display->print(ip[0]); _display->print(".");
    _display->print(ip[1]); _display->print(".");
    _display->print(ip[2]); _display->print(".");
    _display->print(ip[3]); _display->print(":");
    _display->print(Settings::UDP_LOCAL_PORT);
}

void DisplayManager::drawSettingMenu() {
    handleJoyNav();
    drawTitle("EDIT MENU");
    _display->setTextSize(1);

    for (uint8_t i = 0; i < MENU_VISIBLE && (_menuScrollTop + i) < MENU_ITEM_COUNT; i++) {
        uint8_t idx = _menuScrollTop + i;
        uint8_t y = 12 + i * 10;

        if (idx == _menuCursor) {
            _display->setCursor(0, y);
            _display->print(">");
        }

        _display->setCursor(8, y);
        _display->print(MENU_LABELS[idx]);
        _display->print(":");

        float val = getMenuItemValue(idx);
        if (isDeadzoneItem(idx)) {
            _display->print(val, 2);
        } else {
            _display->print(val, 2);
        }
    }

    if (_menuScrollTop > 0) {
        _display->setCursor(122, 12);
        _display->print("^");
    }
    if (_menuScrollTop + MENU_VISIBLE < MENU_ITEM_COUNT) {
        _display->setCursor(122, 12 + (MENU_VISIBLE - 1) * 10);
        _display->print("v");
    }
}

void DisplayManager::drawSettingEditing() {
    _display->setTextSize(1);

    if (isDeadzoneItem(_menuCursor)) {
        drawTitle(MENU_LABELS[_menuCursor]);

        // 用 Joystick 1 UD 调节死区大小
        if (_joystickReader) {
            uint32_t now = millis();
            if (now - _lastJoyNavTime >= JOY_NAV_REPEAT) {
                float voltage = _joystickReader->getJoy1VoltageUD();
                float mid = Settings::joy1_voltageMidUD;
                float threshold = Settings::joy1_deadzoneOffsetUD + 0.10f;
                if (voltage > mid + threshold) {
                    _editingValue += 0.01f;
                    if (_editingValue > 0.30f) _editingValue = 0.30f;
                    _lastJoyNavTime = now;
                } else if (voltage < mid - threshold) {
                    _editingValue -= 0.01f;
                    if (_editingValue < 0.01f) _editingValue = 0.01f;
                    _lastJoyNavTime = now;
                }
            }
        }

        _display->setCursor(0, 18);
        _display->print("Offset: ");
        _display->print(_editingValue, 2);
        _display->print("V");

        _display->setCursor(0, 34);
        _display->print("Joy Up/Down adjust");
        _display->setCursor(0, 46);
        _display->print("B=OK  A=Cancel");
    } else {
        drawTitle(MENU_LABELS[_menuCursor]);

        float current = getMenuItemValue(_menuCursor);
        float live = 0.0f;
        if (_joystickReader) {
            if (isFBAxisItem(_menuCursor)) {
                live = isJoy2Item(_menuCursor)
                    ? _joystickReader->getJoy2VoltageFB()
                    : _joystickReader->getJoy1VoltageUD();
            } else {
                live = isJoy2Item(_menuCursor)
                    ? _joystickReader->getJoy2VoltageTurn()
                    : _joystickReader->getJoy1VoltageLR();
            }
        }

        _display->setCursor(0, 16);
        _display->print("Current: ");
        _display->print(current, 3);
        _display->print("V");

        _display->setTextSize(2);
        _display->setCursor(0, 30);
        _display->print(live, 3);
        _display->print("V");

        _display->setTextSize(1);
        _display->setCursor(0, 56);
        _display->print("B=Capture A=Cancel");
    }
}

// ==================== Common ====================

void DisplayManager::drawTitle(const char* title) {
    _display->setTextSize(1);
    _display->setCursor(0, 0);
    _display->print("[ ");
    _display->print(title);
    _display->println(" ]");
    _display->drawLine(0, 10, Settings::OLED_WIDTH, 10, SSD1306_WHITE);
}

void DisplayManager::drawPageIndicator() {
    _display->setTextSize(1);
    _display->setCursor(Settings::OLED_WIDTH - 24, Settings::OLED_HEIGHT - 10);
    _display->print(_currentPage + 1);
    _display->print("/");
    _display->print(_maxPages);
}

void DisplayManager::drawSignalBars(int16_t x, int16_t y, int32_t rssi) {
    uint8_t level = 0;
    if (rssi < 0) {
        if      (rssi > -50) level = 4;
        else if (rssi > -60) level = 3;
        else if (rssi > -70) level = 2;
        else if (rssi > -80) level = 1;
    }

    const uint8_t barW = 3;
    const uint8_t gap  = 2;
    const uint8_t maxH = 10;
    const uint8_t bars = 4;

    for (uint8_t i = 0; i < bars; i++) {
        uint8_t barH = (maxH / bars) * (i + 1);
        int16_t bx = x + i * (barW + gap);
        int16_t by = y + maxH - barH;
        if (i < level) {
            _display->fillRect(bx, by, barW, barH, SSD1306_WHITE);
        } else {
            _display->drawRect(bx, by, barW, barH, SSD1306_WHITE);
        }
    }
}
