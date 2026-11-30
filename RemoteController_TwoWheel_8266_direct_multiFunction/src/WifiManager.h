#ifndef WIFI_MANAGER_H
#define WIFI_MANAGER_H

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include "Settings.h"

/**
 * @brief WiFi AP管理类
 *
 * 负责启动WiFi AP热点，固定IP 192.168.1.1，
 * 等待小车以STA模式连接。
 */
class WifiManager {
public:
    WifiManager();

    void begin();
    bool isConnected() const { return _apStarted; }
    uint8_t getStationCount() const;

private:
    bool _apStarted;
};

#endif // WIFI_MANAGER_H
