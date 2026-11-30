#include "tx_status.h"
#include <ESP8266WiFi.h>

void TxStatus::begin(uint16_t remotePort) {
    _remotePort = remotePort;
    // 不预先 begin() 本地端口, 发送时隐式分配即可
}

void TxStatus::tick() {
    if (WiFi.status() != WL_CONNECTED) return;

    IPAddress gw = WiFi.gatewayIP();
    if (gw == IPAddress(0, 0, 0, 0)) return;

    char buf[128];
    int len = snprintf(buf, sizeof(buf),
                       "{\"type\":\"status\",\"timestamp\":%lu,"
                       "\"data\":{\"leftRPM\":0,\"rightRPM\":0,\"rssi\":%d}}",
                       millis(), (int)WiFi.RSSI());
    if (len <= 0) return;

    _udp.beginPacket(gw, _remotePort);
    _udp.write(buf);
    _udp.endPacket();
}
