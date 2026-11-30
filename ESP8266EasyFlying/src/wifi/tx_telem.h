#ifndef TX_TELEM_H
#define TX_TELEM_H

#include <Arduino.h>
#include <WiFiUdp.h>

/**
 * 向遥控器周期性发送飞控姿态/高度/vario/mode/link/arm_block 遥测, 让遥控器
 * UDPManager 识别 type:"fc_telem" 分支, 更新 OLED Page 5 (飞行遥测页).
 *
 * 协议 — JSON 单字母 key 省带宽, 一包 ~90B:
 *   {"type":"fc_telem","data":{"m":2,"r":12.3,"p":-5.1,"y":85.2,
 *                              "a":120,"v":80,"l":1,"b":15}}
 *   m = FlightMode (0=DISARMED 1=ARMING 2=ARMED 3=FAILSAFE)
 *   r/p/y = roll/pitch/yaw deg (符号 = FC 内部原始, 遥控器端 drawPage5 不翻)
 *   a = altitude_cm (相对地面校准点, int32)
 *   v = vario_cm_s (BMP180 LPF 微分, int16)
 *   l = rx.linked (bool)
 *   b = arm_block low 4 bit (bit0 btnAHeld / bit1 thrSafe / bit2 imu / bit3 link)
 *
 * 目标 IP = WiFi.gatewayIP() (遥控器 AP 网关), 目标端口 = REMOTE_RX_PORT (8266).
 * 和 TxStatus 共用遥控器 8266 端口, 遥控器 UDPManager 用 type 字段分发.
 *
 * 建议 10Hz 调用 (OLED 刷新上限 10Hz, 更高发包白浪费). 单次发送 ~800μs
 * (snprintf + UDP write), 占 FC CPU ~0.8%.
 */
class TxTelem {
public:
    void begin(uint16_t remotePort);
    void tick();         // 建议 10Hz 调一次

private:
    WiFiUDP   _udp;
    uint16_t  _remotePort = 0;
};

extern TxTelem g_tx_telem;

#endif // TX_TELEM_H
