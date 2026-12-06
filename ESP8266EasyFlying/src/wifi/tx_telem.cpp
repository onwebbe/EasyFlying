#include "tx_telem.h"
#include "../core/fc_state.h"
#include <ESP8266WiFi.h>

TxTelem g_tx_telem;

void TxTelem::begin(uint16_t remotePort) {
    _remotePort = remotePort;
    // 不预先 begin() 本地端口, 发送时隐式分配 (和 TxStatus 一致)
}

void TxTelem::tick() {
    if (WiFi.status() != WL_CONNECTED) return;

    // 采用子网广播 (192.168.4.255): 遥控器与电脑地面站可同时监听 8266 端口收包
    IPAddress target = WiFi.broadcastIP();
    if (target == IPAddress(0, 0, 0, 0)) {
        target = WiFi.gatewayIP();
    }
    if (target == IPAddress(0, 0, 0, 0)) return;

    // 一包 ~90B, buf 128 够用. 单字母 key 省 ArduinoJson 解析开销.
    // 符号说明: r/p/y 直接发 FC 内部 g_fc.att.* 原值, 不做 MSP_ATTITUDE 式翻转.
    // 遥控器 drawPage5_Flight() 自己按 "roll+ 右端下 / pitch+ 地平线向下" 画,
    // 和 BTFL Configurator 的立方体渲染反向无关 — 别混了.
    // M13: rs = WiFi.RSSI() (int8 dBm), 遥控器 Page 5 底行显示, 失联预警.
    //      10Hz 读 WiFi 底层 wifi_get_rssi() 寄存器读取 <10μs, 对 PID 无影响.
    char buf[144];
    int len = snprintf(buf, sizeof(buf),
        "{\"type\":\"fc_telem\",\"data\":{"
        "\"m\":%u,\"r\":%.1f,\"p\":%.1f,\"y\":%.1f,"
        "\"a\":%ld,\"v\":%d,\"l\":%u,\"b\":%u,\"rs\":%d,\"th\":%d}}",
        (unsigned)g_fc.mode,
        g_fc.att.roll_deg, g_fc.att.pitch_deg, g_fc.att.yaw_deg,
        (long)g_fc.baro.altitude_cm, (int)g_fc.baro.vario_cm_s,
        g_fc.rx.linked ? 1u : 0u,
        (unsigned)g_fc.arm_block,
        (int)WiFi.RSSI(),
        (int)g_fc.rx.throttle_pct);
    if (len <= 0) return;

    _udp.beginPacket(target, _remotePort);
    _udp.write(buf);
    _udp.endPacket();
}
