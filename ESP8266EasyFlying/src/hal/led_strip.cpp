#include "led_strip.h"
#include "../config/board_pins.h"

void LedStrip::begin() {
    pinMode(Pins::LIGHT_MOS, OUTPUT);
    digitalWrite(Pins::LIGHT_MOS, LOW);
}

void LedStrip::setMode(FlightMode m) {
    _mode = m;
}

void LedStrip::update() {
    _phase++;
    switch (_mode) {
        case FlightMode::DISARMED:
            // 慢闪 (调用频率 10Hz，20 phase 为一个周期 = 2s)
            digitalWrite(Pins::LIGHT_MOS, (_phase % 20) < 2 ? HIGH : LOW);
            break;
        case FlightMode::ARMING:
            // 快闪
            digitalWrite(Pins::LIGHT_MOS, (_phase % 4) < 2 ? HIGH : LOW);
            break;
        case FlightMode::ARMED:
            digitalWrite(Pins::LIGHT_MOS, HIGH);
            break;
        case FlightMode::FAILSAFE:
            // SOS 简化：三短三长三短
            {
                uint8_t p = _phase % 30;
                bool on;
                if      (p < 6)  on = (p % 2) == 0;       // 短
                else if (p < 8)  on = false;
                else if (p < 14) on = (p / 2) % 2 == 0;   // 长
                else if (p < 16) on = false;
                else if (p < 22) on = (p % 2) == 0;       // 短
                else             on = false;
                digitalWrite(Pins::LIGHT_MOS, on ? HIGH : LOW);
            }
            break;
    }
}
