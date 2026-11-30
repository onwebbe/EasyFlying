#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <Arduino.h>

namespace I2cBus {
    void begin();                 // Wire.begin(SDA, SCL) + setClock
    bool present(uint8_t addr);   // 0x68 / 0x0D 探测

    // 启动期诊断: 扫 0x08..0x77 全范围, 把活着的地址写进 outFound (位掩码: bit=1 → 该地址有应答).
    // 返回活跃设备个数. outFound 用 128 bit (16 字节) 存.
    // 调用方自己 Serial.print / DBG_PRINTF 结果, 本函数不做 I/O.
    uint8_t scan(uint8_t outFound[16]);
}

#endif // I2C_BUS_H
