#include "mag_qmc5883l.h"
#include <Wire.h>

MagQmc5883l g_mag;

// ─── HMC5883L (0x1E) ────────────────────────────────────────────────────────
bool MagQmc5883l::_beginHmc() {
    // 探活: 读 ID 寄存器 0x0A/0x0B/0x0C, 期待 "H43"
    Wire.beginTransmission(HMC_ADDR);
    Wire.write(0x0A);
    if (Wire.endTransmission(false) != 0) return false;
    Wire.requestFrom((uint8_t)HMC_ADDR, (uint8_t)3);
    if (Wire.available() < 3) return false;
    uint8_t id0 = Wire.read(), id1 = Wire.read(), id2 = Wire.read();
    if (id0 != 0x48 || id1 != 0x34 || id2 != 0x33) return false;   // 不是 "H43"

    // CRA (0x00) = 0x70: 8-sample average, 15Hz output rate, normal measurement
    Wire.beginTransmission(HMC_ADDR);
    Wire.write(0x00); Wire.write(0x70);
    Wire.endTransmission();

    // CRB (0x01) = 0x20: gain = ±1.3 Gauss (1090 LSB/Gauss)
    Wire.beginTransmission(HMC_ADDR);
    Wire.write(0x01); Wire.write(0x20);
    Wire.endTransmission();

    // MODE (0x02) = 0x00: continuous measurement
    Wire.beginTransmission(HMC_ADDR);
    Wire.write(0x02); Wire.write(0x00);
    Wire.endTransmission();
    delay(10);
    return true;
}

bool MagQmc5883l::_readHmc(int16_t raw[3]) {
    Wire.beginTransmission(HMC_ADDR);
    Wire.write(0x03);   // DATA 起始地址
    if (Wire.endTransmission(false) != 0) return false;
    Wire.requestFrom((uint8_t)HMC_ADDR, (uint8_t)6);
    if (Wire.available() < 6) return false;

    // HMC5883L 字节序: big-endian (MSB first), 顺序 X, Z, Y (!!!)
    uint8_t xh = Wire.read(), xl = Wire.read();
    uint8_t zh = Wire.read(), zl = Wire.read();
    uint8_t yh = Wire.read(), yl = Wire.read();
    raw[0] = (int16_t)((uint16_t)xh << 8 | xl);
    raw[1] = (int16_t)((uint16_t)yh << 8 | yl);   // ← 已重排成 (X,Y,Z) 返回
    raw[2] = (int16_t)((uint16_t)zh << 8 | zl);
    return true;
}

// ─── QMC5883L (0x0D) ────────────────────────────────────────────────────────
bool MagQmc5883l::_beginQmc() {
    // 探活: 读 chip ID 寄存器 0x0D (值 = 0xFF)
    Wire.beginTransmission(QMC_ADDR);
    Wire.write(0x0D);
    if (Wire.endTransmission(false) != 0) return false;
    Wire.requestFrom((uint8_t)QMC_ADDR, (uint8_t)1);
    if (Wire.available() < 1) return false;
    uint8_t id = Wire.read();
    if (id != 0xFF) return false;

    // 软复位
    Wire.beginTransmission(QMC_ADDR);
    Wire.write(0x0A); Wire.write(0x80);
    Wire.endTransmission();
    delay(10);

    // SET/RESET 周期, datasheet 要求固定 0x01
    Wire.beginTransmission(QMC_ADDR);
    Wire.write(0x0B); Wire.write(0x01);
    Wire.endTransmission();

    // CTRL1 (0x09) = 0x1D: OSR=512 | RNG=±8G | ODR=200Hz | MODE=CONT
    Wire.beginTransmission(QMC_ADDR);
    Wire.write(0x09); Wire.write(0x1D);
    Wire.endTransmission();
    return true;
}

bool MagQmc5883l::_readQmc(int16_t raw[3]) {
    Wire.beginTransmission(QMC_ADDR);
    Wire.write(0x00);
    if (Wire.endTransmission(false) != 0) return false;
    Wire.requestFrom((uint8_t)QMC_ADDR, (uint8_t)6);
    if (Wire.available() < 6) return false;

    // QMC5883L 字节序: little-endian, 顺序 X, Y, Z
    uint8_t xl = Wire.read(), xh = Wire.read();
    uint8_t yl = Wire.read(), yh = Wire.read();
    uint8_t zl = Wire.read(), zh = Wire.read();
    raw[0] = (int16_t)((uint16_t)xl | ((uint16_t)xh << 8));
    raw[1] = (int16_t)((uint16_t)yl | ((uint16_t)yh << 8));
    raw[2] = (int16_t)((uint16_t)zl | ((uint16_t)zh << 8));
    return true;
}

// ─── 门面接口 ────────────────────────────────────────────────────────────────
bool MagQmc5883l::begin() {
    _type = Type::NONE;
    if (_beginHmc()) { _type = Type::HMC5883L; return true; }
    if (_beginQmc()) { _type = Type::QMC5883L; return true; }
    return false;
}

bool MagQmc5883l::read(int16_t raw[3]) {
    switch (_type) {
        case Type::HMC5883L: return _readHmc(raw);
        case Type::QMC5883L: return _readQmc(raw);
        default:             return false;
    }
}

void MagQmc5883l::readBody(float body[3]) {
    int16_t raw[3];
    if (!read(raw)) {
        body[0] = body[1] = body[2] = 0;
        return;
    }
    // 零偏去除 + 转 float. HMC ±1.3G ~1090 LSB/G, QMC ±8G ~3000 LSB/G.
    // Mahony 内部归一化, 绝对 scale 无所谓.
    body[0] = (float)(raw[0] - _bias[0]);
    body[1] = (float)(raw[1] - _bias[1]);
    body[2] = (float)(raw[2] - _bias[2]);
    // 坐标变换: 第一轮不翻, 实测 yaw 方向反再在这里 body[1] = -body[1] 之类
}
