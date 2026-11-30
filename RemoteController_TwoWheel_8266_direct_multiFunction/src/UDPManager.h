#ifndef UDP_MANAGER_H
#define UDP_MANAGER_H

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <WiFiUdp.h>
#include "Settings.h"

class DeviceRegistry;

/**
 * @brief UDP通信管理类
 *
 * 负责：
 * - 监听小车状态包（端口8266）
 * - 发送控制指令到小车（端口8267）
 * - 小车IP自动发现
 * - 小车超时断线检测
 */
class UDPManager {
public:
    UDPManager();

    void begin();
    void setRegistry(DeviceRegistry* registry);
    void update();
    void sendControl(int16_t leftSpeed, int16_t rightSpeed,
                     int16_t throttleAlt = 0,
                     int16_t roll = 0, int16_t pitch = 0, int16_t yaw = 0,
                     bool btnA = false, bool btnB = false,
                     bool btnC = false);        // M14+: Joy1 按入 → FC level cal
    void clearCarData();

    bool isCarConnected() const { return _carConnected; }
    bool isCarDataFresh() const {
        return _carConnected && (millis() - _lastStatusTime < Settings::CAR_STATUS_TIMEOUT);
    }
    bool consumeCarLinkLost() {
        bool lost = _carLinkLost;
        _carLinkLost = false;
        return lost;
    }
    IPAddress getCarIP() const { return _carIP; }
    float getCarLeftSpeed() const { return _carLeftSpeed; }
    float getCarRightSpeed() const { return _carRightSpeed; }
    int32_t getCarRSSI() const { return _carRSSI; }
    bool carUsesThrottle() const { return _carUsesThrottle; }

    // ===== M9+: 飞控遥测 (type:"fc_telem") — 和小车通道完全独立 =====
    // 1.5s 内收到过 fc_telem 包 → fresh, Page 5 正常显示; 否则 STALE 覆盖
    bool    isFlightDataFresh() const { return (millis() - _lastFcTelemTime) < 1500; }
    uint8_t getFcMode()       const { return _fcMode; }
    float   getFcRoll()       const { return _fcRoll; }
    float   getFcPitch()      const { return _fcPitch; }
    float   getFcYaw()        const { return _fcYaw; }
    int32_t getFcAltitudeCm() const { return _fcAltitudeCm; }
    int16_t getFcVarioCms()   const { return _fcVarioCms; }
    bool    getFcLink()       const { return _fcLink; }
    uint8_t getFcArmBlock()   const { return _fcArmBlock; }
    int8_t  getFcRssi()       const { return _fcRssi; }         // M13: FC WiFi RSSI (dBm, 0=未知)

private:
    WiFiUDP _udp;
    bool    _carConnected;
    IPAddress _carIP;
    uint32_t  _lastStatusTime;
    float     _carLeftSpeed;
    float     _carRightSpeed;
    int32_t   _carRSSI;
    bool      _carLinkLost = false;
    bool      _carUsesThrottle = false;
    DeviceRegistry* _registry;

    // M9+: 飞控遥测字段 (独立于小车字段, 独立超时计时器)
    uint8_t   _fcMode        = 0;
    float     _fcRoll        = 0.0f;
    float     _fcPitch       = 0.0f;
    float     _fcYaw         = 0.0f;
    int32_t   _fcAltitudeCm  = 0;
    int16_t   _fcVarioCms    = 0;
    bool      _fcLink        = false;
    uint8_t   _fcArmBlock    = 0;
    int8_t    _fcRssi        = 0;         // M13: FC WiFi.RSSI() dBm (0=包内无字段, 旧 FC 默认值)
    uint32_t  _lastFcTelemTime = 0;

    void _parseStatusPacket(const char* buf, IPAddress remoteIP);

    uint32_t _rxLogCounter;
    uint32_t _txLogCounter;
};

#endif // UDP_MANAGER_H
