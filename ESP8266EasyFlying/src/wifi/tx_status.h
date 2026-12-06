#ifndef TX_STATUS_H
#define TX_STATUS_H

#include <Arduino.h>
#include <WiFiUdp.h>

/**
 * 向遥控器周期性广播状态, 让遥控器端 UDPManager::_parseStatusPacket
 * 记录飞控 IP (遥控器之后才会发控制到飞控:8267).
 *
 * 兼容既有协议 (不能改遥控器端):
 *   type   = "status"
 *   data   = { leftRPM, rightRPM, rssi }
 * 为了不影响老差速车接收端, 字段原样保留；飞控没有左右 RPM, 填 0 占位.
 */
class TxStatus {
public:
    void begin(uint16_t remotePort);
    void tick();         // 建议 1Hz 调一次

private:
    WiFiUDP   _udp;
    uint16_t  _remotePort = 0;
    uint8_t   _pidBroadcastCounter = 0;
};

#endif // TX_STATUS_H
