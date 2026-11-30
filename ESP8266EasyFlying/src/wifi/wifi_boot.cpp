#include "wifi_boot.h"
#include <ESP8266WiFi.h>

namespace {
    bool     s_connected    = false;
    uint32_t s_lastAttempt  = 0;
}

namespace WifiBoot {

void begin() {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.persistent(false);
    WiFi.begin(AP_SSID, AP_PASS);
    s_lastAttempt = millis();
}

void loop() {
    const bool now = (WiFi.status() == WL_CONNECTED);
    if (now != s_connected) {
        s_connected = now;
        // 状态变化, 可供上层查询 (M5 日志通道加入后由 DBG_PRINTF 打印)
    }

    // 10 秒无连接触发一次 reconnect, SDK auto-reconnect 兜底之上多一层
    if (!s_connected && (millis() - s_lastAttempt > 10000)) {
        s_lastAttempt = millis();
        WiFi.disconnect();
        WiFi.begin(AP_SSID, AP_PASS);
    }
}

bool connected() { return s_connected; }

IPAddress remoteIP() {
    // ESP8266 STA 默认网关 = AP (遥控器端)
    return WiFi.gatewayIP();
}

} // namespace WifiBoot
