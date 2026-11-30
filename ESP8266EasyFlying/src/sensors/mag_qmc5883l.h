#ifndef MAG_QMC5883L_H
#define MAG_QMC5883L_H

#include <Arduino.h>

/**
 * 双兼容罗盘驱动: HMC5883L (0x1E) + QMC5883L (0x0D) 启动期自动识别.
 * GY-87 原版用 HMC, 近年克隆版可能换成 QMC. begin() 先试 HMC, 失败再试 QMC.
 *
 * HMC5883L (Honeywell):
 *   寄存器: CRA 0x00 / CRB 0x01 / MODE 0x02 / DATA 0x03..0x08 (X,Z,Y, big-endian)
 *   ID 寄存器: 0x0A/0x0B/0x0C = "H43" (0x48 0x34 0x33)
 *   配置: CRA=0x70 (8-avg, 15Hz), CRB=0x20 (±1.3G), MODE=0x00 (continuous)
 *
 * QMC5883L (QST, 寄存器集完全不同):
 *   寄存器: DATA 0x00..0x05 (X,Y,Z, little-endian) / CTRL1 0x09 / CTRL2 0x0A / SETRESET 0x0B
 *   ID 寄存器 0x0D = 0xFF
 *   配置: CTRL1=0x1D (OSR512, ±8G, 200Hz, Continuous), SETRESET=0x01
 */
class MagQmc5883l {
public:
    enum class Type : uint8_t { NONE = 0, HMC5883L, QMC5883L };

    bool begin();                             // Wire 必须先 init; MPU6050 要先开 bypass
    bool read(int16_t raw[3]);                // 返回 true = 读到新数据
    bool healthy() const { return _type != Type::NONE; }
    Type type()    const { return _type; }

    // 硬铁偏置 (零偏), 由 calibrate() 或 EEPROM 加载. read() 不自动扣减, 调用方自己处理.
    void setBias(int16_t bx, int16_t by, int16_t bz) {
        _bias[0] = bx; _bias[1] = by; _bias[2] = bz;
    }
    void getBias(int16_t out[3]) const {
        out[0] = _bias[0]; out[1] = _bias[1]; out[2] = _bias[2];
    }

    // 把 raw 读数应用零偏 + 坐标变换到 MPU6050 body frame.
    // body frame 和 MPU6050 对齐: X=前, Y=左, Z=上. GY-87 板上磁力计相对 MPU6050 的
    // 轴摆放是固定的 (同一块 PCB), 第一轮不翻, Configurator yaw 跟手方向反时在这里加变换.
    void readBody(float body[3]);

private:
    Type _type = Type::NONE;
    int16_t _bias[3] = {0, 0, 0};
    static constexpr uint8_t HMC_ADDR = 0x1E;
    static constexpr uint8_t QMC_ADDR = 0x0D;

    bool _beginHmc();
    bool _beginQmc();
    bool _readHmc(int16_t raw[3]);
    bool _readQmc(int16_t raw[3]);
};

extern MagQmc5883l g_mag;

#endif // MAG_QMC5883L_H
