#include "baro_bmp180.h"
#include <Wire.h>
#include <math.h>

BaroBmp180 g_baro;

bool BaroBmp180::_writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(ADDR);
    Wire.write(reg); Wire.write(val);
    return Wire.endTransmission() == 0;
}

bool BaroBmp180::_readRegs(uint8_t reg, uint8_t* buf, uint8_t n) {
    Wire.beginTransmission(ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    Wire.requestFrom((uint8_t)ADDR, n);
    if (Wire.available() < n) return false;
    for (uint8_t i = 0; i < n; ++i) buf[i] = Wire.read();
    return true;
}

bool BaroBmp180::_readCalib() {
    uint8_t raw[22];
    if (!_readRegs(0xAA, raw, 22)) return false;
    // 11 个 int16/uint16 big-endian 系数
    _ac1 = (int16_t) ((raw[0]  << 8) | raw[1]);
    _ac2 = (int16_t) ((raw[2]  << 8) | raw[3]);
    _ac3 = (int16_t) ((raw[4]  << 8) | raw[5]);
    _ac4 = (uint16_t)((raw[6]  << 8) | raw[7]);
    _ac5 = (uint16_t)((raw[8]  << 8) | raw[9]);
    _ac6 = (uint16_t)((raw[10] << 8) | raw[11]);
    _b1  = (int16_t) ((raw[12] << 8) | raw[13]);
    _b2  = (int16_t) ((raw[14] << 8) | raw[15]);
    _mb  = (int16_t) ((raw[16] << 8) | raw[17]);
    _mc  = (int16_t) ((raw[18] << 8) | raw[19]);
    _md  = (int16_t) ((raw[20] << 8) | raw[21]);
    // 系数不能全 0 或全 0xFFFF (未上电或断线)
    if ((_ac1 == 0 && _ac2 == 0) || _ac1 == (int16_t)0xFFFF) return false;
    return true;
}

bool BaroBmp180::begin() {
    // Chip ID: 0xD0 寄存器 = 0x55
    uint8_t id = 0;
    if (!_readRegs(0xD0, &id, 1)) { _ok = false; return false; }
    if (id != 0x55)              { _ok = false; return false; }
    if (!_readCalib())           { _ok = false; return false; }
    _ok = true;
    _state = State::IDLE;
    return true;
}

void BaroBmp180::_computeTemperature() {
    // Bosch 原厂整数算法
    int32_t x1 = ((_ut - (int32_t)_ac6) * (int32_t)_ac5) >> 15;
    int32_t x2 = ((int32_t)_mc << 11) / (x1 + _md);
    _b5 = x1 + x2;
    int32_t t = (_b5 + 8) >> 4;      // 0.1 °C
    _t_cC = (int16_t)(t * 10);        // 0.01 °C 单位 (给 fc_state 用)
}

void BaroBmp180::_computePressure(int32_t up) {
    int32_t b6 = _b5 - 4000;
    int32_t x1 = (_b2 * ((b6 * b6) >> 12)) >> 11;
    int32_t x2 = (_ac2 * b6) >> 11;
    int32_t x3 = x1 + x2;
    int32_t b3 = ((((int32_t)_ac1 * 4 + x3) << OSS) + 2) >> 2;
    x1 = (_ac3 * b6) >> 13;
    x2 = (_b1 * ((b6 * b6) >> 12)) >> 16;
    x3 = ((x1 + x2) + 2) >> 2;
    uint32_t b4 = (_ac4 * (uint32_t)(x3 + 32768)) >> 15;
    uint32_t b7 = ((uint32_t)up - b3) * (50000 >> OSS);
    int32_t p;
    if (b7 < 0x80000000UL) p = (b7 << 1) / b4;
    else                   p = (b7 / b4) << 1;
    x1 = (p >> 8) * (p >> 8);
    x1 = (x1 * 3038) >> 16;
    x2 = (-7357 * p) >> 16;
    _p_pa = p + ((x1 + x2 + 3791) >> 4);   // Pa
}

void BaroBmp180::update() {
    if (!_ok) return;
    uint32_t now = millis();

    switch (_state) {
        case State::IDLE:
            // 启动温度转换: CTRL_MEAS (0xF4) = 0x2E
            if (_writeReg(0xF4, 0x2E)) {
                _wait_until_ms = now + 5;        // 需要 4.5ms, 保险 5ms
                _state = State::WAIT_T;
            }
            break;

        case State::WAIT_T:
            if ((int32_t)(now - _wait_until_ms) < 0) break;
            {
                uint8_t raw[2];
                if (_readRegs(0xF6, raw, 2)) {
                    _ut = ((int32_t)raw[0] << 8) | raw[1];
                    _computeTemperature();
                    // 立即启动压力转换
                    if (_writeReg(0xF4, 0x34 | (OSS << 6))) {
                        // OSS=1 → 7.5ms, OSS=2 → 13.5ms, OSS=3 → 25.5ms
                        _wait_until_ms = now + (OSS == 0 ? 5 : (OSS == 1 ? 8 : (OSS == 2 ? 14 : 26)));
                        _state = State::WAIT_P;
                    } else {
                        _state = State::IDLE;
                    }
                } else {
                    _state = State::IDLE;
                }
            }
            break;

        case State::WAIT_P:
            if ((int32_t)(now - _wait_until_ms) < 0) break;
            {
                uint8_t raw[3];
                if (_readRegs(0xF6, raw, 3)) {
                    int32_t up = (((int32_t)raw[0] << 16) |
                                  ((int32_t)raw[1] << 8)  |
                                  raw[2]) >> (8 - OSS);
                    _computePressure(up);

                    // Vario LPF 微分: v = v*(1-α) + (dh/dt)*α, τ≈300ms.
                    // 第一次产出 (_last_vario_ms==0) 只记基线, 跳过微分避免 huge spike.
                    const int32_t alt_now = altitude_cm();
                    if (_last_vario_ms != 0) {
                        const float dt_s = (float)(now - _last_vario_ms) * 0.001f;
                        if (dt_s > 0.001f) {       // 防除零
                            const float raw_v = (float)(alt_now - _last_alt_cm) / dt_s;
                            // α = dt/(τ+dt), τ=0.3s. dt≈0.08s → α≈0.21
                            const float alpha = dt_s / (0.3f + dt_s);
                            _vario_cm_s = _vario_cm_s * (1.0f - alpha) + raw_v * alpha;
                        }
                    }
                    _last_alt_cm   = alt_now;
                    _last_vario_ms = now;
                }
                _state = State::IDLE;    // 下一拍从温度重新开始
            }
            break;
    }
}

int32_t BaroBmp180::altitude_cm() const {
    if (!_ok || _p_pa <= 0) return 0;
    // 国际气压高度公式: h = 44330 * (1 - (p/p0)^(1/5.255)) m
    float ratio = (float)_p_pa / (float)_sea_pa;
    float h_m = 44330.0f * (1.0f - powf(ratio, 0.1902949f));
    return (int32_t)(h_m * 100.0f);
}

bool BaroBmp180::calibrateToAltitudeCm(int32_t target_cm) {
    if (!_ok || _p_pa <= 0) return false;
    // h = 44330 * (1 - (p/p0)^0.1902949)
    //  ⇒ p0 = p * (1 - h/44330)^(-1/0.1902949)
    //  ⇒ p0 = p * (1 - h/44330)^(-5.2558)
    const float h_m = (float)target_cm / 100.0f;
    const float base = 1.0f - h_m / 44330.0f;
    if (base <= 0.0f) return false;              // 目标高度不合理 (>44km)
    const float factor = powf(base, -5.2558f);
    _sea_pa = (int32_t)((float)_p_pa * factor + 0.5f);
    return true;
}
