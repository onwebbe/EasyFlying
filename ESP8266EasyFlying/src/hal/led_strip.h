#ifndef LED_STRIP_H
#define LED_STRIP_H

#include <Arduino.h>
#include "../core/fc_state.h"

/**
 * 状态灯 (GPIO2, 板载灯条 MOS)
 * M1 阶段只做 ON/OFF 简单图案；后续 M3 根据 FlightMode 切换
 */
class LedStrip {
public:
    void begin();
    void setMode(FlightMode m);
    void update();      // 由 1Hz 或 10Hz 任务调度调

private:
    FlightMode _mode = FlightMode::DISARMED;
    uint8_t    _phase = 0;
};

#endif // LED_STRIP_H
