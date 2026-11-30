#include "i2c_bus.h"
#include <Wire.h>
#include "../config/board_pins.h"

namespace I2cBus {

void begin() {
    Wire.begin(Pins::I2C_SDA, Pins::I2C_SCL);
    Wire.setClock(Pins::I2C_HZ);
}

bool present(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission() == 0;
}

uint8_t scan(uint8_t outFound[16]) {
    for (uint8_t i = 0; i < 16; ++i) outFound[i] = 0;
    uint8_t count = 0;
    // 标准 7-bit I2C 地址有效范围 0x08..0x77 (0x00..0x07 保留, 0x78..0x7F 保留)
    for (uint8_t a = 0x08; a <= 0x77; ++a) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) {
            outFound[a >> 3] |= (uint8_t)(1u << (a & 0x07));
            ++count;
        }
    }
    return count;
}

} // namespace I2cBus
