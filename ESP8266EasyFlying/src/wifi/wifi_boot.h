#ifndef WIFI_BOOT_H
#define WIFI_BOOT_H

#include <Arduino.h>
#include <IPAddress.h>

namespace WifiBoot {
    // 遥控器 SoftAP 约定: SSID "CarRemote" 无密码, GW 192.168.4.1
    constexpr const char* AP_SSID       = "CarRemote";
    constexpr const char* AP_PASS       = "";
    constexpr uint16_t    REMOTE_RX_PORT= 8266;  // 遥控器监听端口 (飞控发状态去这里)

    void begin();                // 非阻塞, 启动 STA 连接循环
    void loop();                 // 100Hz 调一次, 检查连接状态
    bool connected();
    IPAddress remoteIP();        // AP 网关 IP, 用于回发状态/日志
}

#endif // WIFI_BOOT_H
