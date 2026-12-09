#pragma once
#include "WiFiUdp.h"

constexpr int WL_CONNECTED = 3;
struct TestWifi {
    int status() const { return WL_CONNECTED; }
    IPAddress broadcastIP() const { return IPAddress(192, 168, 4, 255); }
    IPAddress gatewayIP() const { return IPAddress(192, 168, 4, 1); }
    int RSSI() const { return -50; }
};
inline TestWifi WiFi;
