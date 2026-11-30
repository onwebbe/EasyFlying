#include "rx_udp.h"
#include <ArduinoJson.h>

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
    if (!type || strcmp(type, "control") != 0) return;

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
