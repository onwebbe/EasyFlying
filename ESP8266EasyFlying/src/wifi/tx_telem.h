#ifndef TX_TELEM_H
#define TX_TELEM_H

#include <Arduino.h>
#include <WiFiUdp.h>
#include "../telemetry/flight_frame.h"

/**
 * 向遥控器周期性发送飞控姿态/高度/vario/mode/link/arm_block 遥测, 让遥控器
 * UDPManager 识别 type:"fc_telem" 分支, 更新 OLED Page 5 (飞行遥测页).
 *
 * 基础包保持 <240B, 兼容遥控器 256B 收包上限; 带 ms/seq 与诊断包配对.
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
 * 5Hz 定长诊断写入 64 帧环形缓冲; 仅 DISARMED 时经 UDP 8268 回传.
 * ARMED/ARMING/FAILSAFE 不发送诊断包. 无飞行期诊断 JSON 格式化或动态分配.
 */
class TxTelem {
public:
    void begin(uint16_t remotePort);
    void tick();         // 建议 10Hz 调一次
    void drainDiagnostics(); // main loop 低优先级调用, 仅 DISARMED 回传

private:
    WiFiUDP   _udp;
    uint16_t  _remotePort = 0;
    uint32_t  _sequence = 0;
    uint32_t  _previousTxUs = 0;
    FlightTelemetry::Record _records[FlightTelemetry::RECORD_CAPACITY];
    uint8_t _head = 0, _count = 0;
    uint32_t _overwritten = 0;
    uint32_t _previousDiagTxUs = 0;
    uint32_t _lastDrainMs = 0;
};

extern TxTelem g_tx_telem;

#endif // TX_TELEM_H
