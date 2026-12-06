#include "tx_status.h"
#include <ESP8266WiFi.h>
#include "../config/params.h"
#include "../core/fc_state.h"

extern RuntimeParams g_params;
extern FcState       g_fc;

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
    if (len > 0) {
        _udp.beginPacket(gw, _remotePort);
        _udp.write(buf);
        _udp.endPacket();
    }

    // 当处于 DISARMED 停机状态时，每 2 秒向遥控器广播一次当前真实 PID，实现免查询主动同步
    _pidBroadcastCounter++;
    if (_pidBroadcastCounter >= 2) {
        _pidBroadcastCounter = 0;
        char pidBuf[128];
        int plen = snprintf(pidBuf, sizeof(pidBuf),
                            "{\"type\":\"pid_data\",\"data\":{\"ok\":1,\"ap\":%u,\"rp\":%u,\"ri\":%u,\"rd\":%u,\"arm\":%u}}",
                            (unsigned)g_params.pid[7][0],
                            (unsigned)g_params.pid[0][0],
                            (unsigned)g_params.pid[0][1],
                            (unsigned)g_params.pid[0][2],
                            (g_fc.mode == FlightMode::DISARMED) ? 0u : 1u);
        if (plen > 0) {
            IPAddress target = WiFi.broadcastIP();
            if (target == IPAddress(0, 0, 0, 0)) target = gw;
            _udp.beginPacket(target, _remotePort);
            _udp.write(pidBuf);
            _udp.endPacket();
        }
    }
}
