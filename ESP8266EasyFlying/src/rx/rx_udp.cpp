#include "rx_udp.h"
#include <ArduinoJson.h>
#include <ESP8266WiFi.h>
#include "../config/params.h"
#include "../control/cascade.h"
#include "../hal/storage.h"
#include "../wifi/wifi_boot.h"

extern Cascade g_pid;
static WiFiUDP s_replyUdp;

void RxUdp::begin(uint16_t port) {
    _port = port;
    _udp.begin(port);
}

void RxUdp::poll() {
    int packetSize = _udp.parsePacket();
    while (packetSize > 0) {
        char buf[300];
        int len = _udp.read(buf, sizeof(buf) - 1);
        if (len > 0) {
            buf[len] = '\0';
            _parse(buf);
        }
        packetSize = _udp.parsePacket();
    }
    refreshLinkStatus();
}

void RxUdp::refreshLinkStatus() {
    _rx.linked = (_rx.last_rx_ms != 0) &&
                 (millis() - _rx.last_rx_ms < LINK_TIMEOUT_MS);
}

void RxUdp::_parse(const char* buf) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, buf);
    if (err) return;

    const char* type = doc["type"];
    if (!type) return;

    // 飞控参数查询报文: 供遥控器/地面站实时确认板载真实参数
    if (strcmp(type, "get_pid") == 0) {
        char ackBuf[128];
        int ackLen = snprintf(ackBuf, sizeof(ackBuf),
                              "{\"type\":\"pid_data\",\"data\":{\"ok\":1,\"ap\":%u,\"rp\":%u,\"ri\":%u,\"rd\":%u,\"arm\":%u}}",
                              (unsigned)g_params.pid[7][0],
                              (unsigned)g_params.pid[0][0],
                              (unsigned)g_params.pid[0][1],
                              (unsigned)g_params.pid[0][2],
                              (g_fc.mode == FlightMode::DISARMED) ? 0u : 1u);
        if (ackLen > 0) {
            IPAddress target = WifiBoot::remoteIP();
            if (target == IPAddress(0, 0, 0, 0)) target = WiFi.broadcastIP();
            if (target == IPAddress(0, 0, 0, 0)) target = IPAddress(192, 168, 4, 1);

            s_replyUdp.beginPacket(target, WifiBoot::REMOTE_RX_PORT);
            s_replyUdp.write((const uint8_t*)ackBuf, ackLen);
            s_replyUdp.endPacket();

            IPAddress bcast = WiFi.broadcastIP();
            if (bcast != IPAddress(0, 0, 0, 0) && bcast != target) {
                s_replyUdp.beginPacket(bcast, WifiBoot::REMOTE_RX_PORT);
                s_replyUdp.write((const uint8_t*)ackBuf, ackLen);
                s_replyUdp.endPacket();
            }
        }
        Serial.printf("[RX_UDP] get_pid: reported AP=%u RP=%u RI=%u RD=%u arm=%u\n",
                      (unsigned)g_params.pid[7][0], (unsigned)g_params.pid[0][0],
                      (unsigned)g_params.pid[0][1], (unsigned)g_params.pid[0][2],
                      (g_fc.mode == FlightMode::DISARMED) ? 0u : 1u);
        return;
    }

    // 遥控器在线调参报文: 免接电脑直接在线更新 PID 并存入 EEPROM
    if (strcmp(type, "set_pid") == 0) {
        // ★ 核心安全准则: PID 只能在 DISARMED 状态下修改！武装状态下严禁改动！
        if (g_fc.mode != FlightMode::DISARMED) {
            Serial.printf("[RX_UDP] REJECTED set_pid: FC is not DISARMED (mode=%d)!\n", (int)g_fc.mode);
            char ackBuf[128];
            int ackLen = snprintf(ackBuf, sizeof(ackBuf),
                                  "{\"type\":\"pid_ack\",\"data\":{\"ok\":0,\"err\":\"armed\",\"ap\":%u,\"rp\":%u,\"ri\":%u,\"rd\":%u,\"arm\":1}}",
                                  (unsigned)g_params.pid[7][0], (unsigned)g_params.pid[0][0],
                                  (unsigned)g_params.pid[0][1], (unsigned)g_params.pid[0][2]);
            if (ackLen > 0) {
                IPAddress target = WifiBoot::remoteIP();
                if (target == IPAddress(0, 0, 0, 0)) target = WiFi.broadcastIP();
                if (target == IPAddress(0, 0, 0, 0)) target = IPAddress(192, 168, 4, 1);
                s_replyUdp.beginPacket(target, WifiBoot::REMOTE_RX_PORT);
                s_replyUdp.write((const uint8_t*)ackBuf, ackLen);
                s_replyUdp.endPacket();
            }
            return;
        }

        JsonObject d = doc["data"];
        if (d.isNull()) return;

        uint8_t ap = d["ap"] | g_params.pid[7][0];
        uint8_t rp = d["rp"] | g_params.pid[0][0];
        uint8_t ri = d["ri"] | g_params.pid[0][1];
        uint8_t rd = d["rd"] | g_params.pid[0][2];

        g_params.pid[7][0] = ap; // Angle P (slot 7)
        for (uint8_t axis = 0; axis < 2; ++axis) {
            g_params.pid[axis][0] = rp; // Roll / Pitch Rate P
            g_params.pid[axis][1] = ri; // Roll / Pitch Rate I
            g_params.pid[axis][2] = rd; // Roll / Pitch Rate D
        }
        g_params.pid[2][1] = ri; // Yaw Rate I

        Params::applyToCascade(g_pid);
        g_storage.save();
        Serial.printf("[RX_UDP] Online PID updated from Remote: AngleP=%u RateP=%u RateI=%u RateD=%u -> Saved!\n",
                      (unsigned)ap, (unsigned)rp, (unsigned)ri, (unsigned)rd);

        // 向遥控器回送确认包 pid_ack (通知遥控器飞控已成功应用并写入 EEPROM)
        char ackBuf[128];
        int ackLen = snprintf(ackBuf, sizeof(ackBuf),
                              "{\"type\":\"pid_ack\",\"data\":{\"ok\":1,\"ap\":%u,\"rp\":%u,\"ri\":%u,\"rd\":%u,\"arm\":0}}",
                              (unsigned)ap, (unsigned)rp, (unsigned)ri, (unsigned)rd);
        if (ackLen > 0) {
            IPAddress target = WifiBoot::remoteIP();
            if (target == IPAddress(0, 0, 0, 0)) target = WiFi.broadcastIP();
            if (target == IPAddress(0, 0, 0, 0)) target = IPAddress(192, 168, 4, 1);

            s_replyUdp.beginPacket(target, WifiBoot::REMOTE_RX_PORT);
            s_replyUdp.write((const uint8_t*)ackBuf, ackLen);
            s_replyUdp.endPacket();

            IPAddress bcast = WiFi.broadcastIP();
            if (bcast != IPAddress(0, 0, 0, 0) && bcast != target) {
                s_replyUdp.beginPacket(bcast, WifiBoot::REMOTE_RX_PORT);
                s_replyUdp.write((const uint8_t*)ackBuf, ackLen);
                s_replyUdp.endPacket();
            }
        }
        return;
    }

    if (strcmp(type, "control") != 0) return;

    JsonObject d = doc["data"];
    if (d.isNull()) return;

    // throttle: 遥控器端已做死区 ±0.05V, 返回 -99..+99, 中位精确 0
    int16_t rx_throttle = d["throttle"] | 0;
#ifdef THROTTLE_INVERT
    rx_throttle = -rx_throttle;
#endif
    // 中位→0, 向正方向推 0..1000, 反方向视为 0
    _rx.throttle_pct = (rx_throttle > 0)
                       ? (int16_t)((int32_t)rx_throttle * 1000 / 99)
                       : 0;

    _rx.roll  = d["roll"]  | 0;
    _rx.pitch = d["pitch"] | 0;
    _rx.yaw   = d["yaw"]   | 0;
    _rx.btnA  = d["btnA"]  | false;
    _rx.btnB  = d["btnB"]  | false;
    _rx.btnC  = d["btnC"]  | false;   // M14+: Joy1 按入 (旧 RC 无此字段 → false, 不触发)

    _rx.last_rx_ms = millis();
    _rx.linked     = true;
}

bool RxUdp::linked() const { return _rx.linked; }
