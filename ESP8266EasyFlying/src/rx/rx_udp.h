#ifndef RX_UDP_H
#define RX_UDP_H

#include <Arduino.h>
#include <WiFiUdp.h>
#include "../core/fc_state.h"

/**
 * UDP 控制包接收
 *   JSON schema (遥控器端 M1 扩展):
 *     type: "control"
 *     data: { leftSpeed, rightSpeed, throttle, roll, pitch, yaw, btnA, btnB }
 *
 * 向后兼容: 老遥控器只有 leftSpeed/rightSpeed/throttle, 缺字段默认 0
 */
class RxUdp {
public:
    void begin(uint16_t port);
    void poll();                 // 100Hz 调, 内部 parsePacket 直到清空队列
    bool linked() const;         // 距最近一次有效包 < LINK_TIMEOUT_MS
    void refreshLinkStatus();    // 不收包时也要调用, 更新 linked

    const RxState& snapshot() const { return _rx; }

private:
    static constexpr uint32_t LINK_TIMEOUT_MS = 300;

    WiFiUDP   _udp;
    RxState   _rx;
    uint16_t  _port = 0;

    void _parse(const char* buf);
};

#endif // RX_UDP_H
