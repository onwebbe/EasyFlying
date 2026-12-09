#include "imu_mpu6050.h"
#include <MPU6050.h>
#include <Wire.h>

static MPU6050 s_mpu;
static constexpr uint8_t MPU_ADDR = 0x68;

// ─── QMI8658 寄存器 ────────────────────────────────
// datasheet: https://www.qstcorp.com/upload/pdf/202202/QMI8658C%20Datasheet%20Rev%20A.pdf
namespace {
    constexpr uint8_t QMI_REG_WHO_AM_I = 0x00;   // = 0x05
    constexpr uint8_t QMI_REG_CTRL1    = 0x02;   // Serial interface
    constexpr uint8_t QMI_REG_CTRL2    = 0x03;   // Accel: FS[6:4] + ODR[3:0]
    constexpr uint8_t QMI_REG_CTRL3    = 0x04;   // Gyro:  FS[6:4] + ODR[3:0]
    constexpr uint8_t QMI_REG_CTRL5    = 0x06;   // LPF enable + bw
    constexpr uint8_t QMI_REG_CTRL7    = 0x08;   // Enable sensors: bit0=aEN, bit1=gEN
    constexpr uint8_t QMI_REG_DATA     = 0x35;   // AX_L (6 regs acc, 6 regs gyro, little-endian)
    constexpr uint8_t QMI_WHO_AM_I_VAL = 0x05;
}

// ─── I2C 底层 (无库依赖) ────────────────────────────
bool ImuMpu6050::_writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg); Wire.write(val);
    return Wire.endTransmission() == 0;
}

bool ImuMpu6050::_readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    Wire.requestFrom(addr, n);
    if (Wire.available() < n) return false;
    for (uint8_t i = 0; i < n; ++i) buf[i] = Wire.read();
    return true;
}

// ─── MPU6050 分支 (原逻辑) ──────────────────────────
bool ImuMpu6050::_beginMpu6050() {
    s_mpu.initialize();
    for (uint8_t i = 0; i < 5; ++i) {
        if (s_mpu.testConnection()) {
            s_mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);  // ±2000 °/s
            s_mpu.setFullScaleAccelRange(MPU6050_ACCEL_FS_8);   // ±8g
            s_mpu.setDLPFMode(MPU6050_DLPF_BW_42);              // 低通 42Hz
            s_mpu.setRate(0);                                   // 1kHz
            _gyroLsbPerDps = 16.4f;
            _accelLsbPerG  = 4096.0f;
            return true;
        }
        delay(50);
        s_mpu.initialize();
    }
    return false;
}

void ImuMpu6050::_readMpu6050(int16_t raw[6]) {
    s_mpu.getMotion6(&raw[0], &raw[1], &raw[2], &raw[3], &raw[4], &raw[5]);
}

bool ImuMpu6050::_bypassMpu6050() {
    // USER_CTRL (0x6A): I2C_MST_EN=0 (bit5) → MPU 让出 AUX
    if (!_writeReg(MPU_ADDR, 0x6A, 0x00)) return false;
    // INT_PIN_CFG (0x37): I2C_BYPASS_EN=1 (bit1) → AUX 直通主 I2C
    if (!_writeReg(MPU_ADDR, 0x37, 0x02)) return false;
    delay(5);
    return true;
}

// ─── QMI8658 分支 ────────────────────────────────
bool ImuMpu6050::_beginQmi8658() {
    // CTRL1: Serial Interface, SPI 3-wire disabled, address auto-increment on.
    // 0x60: AI(bit6)=1 (data regs 读完自动 ++), 其他 0.
    if (!_writeReg(QMI_ADDR, QMI_REG_CTRL1, 0x60)) return false;

    // CTRL2 Accel: FS=010 (±8g), ODR=0011 (1kHz) → 0x23
    if (!_writeReg(QMI_ADDR, QMI_REG_CTRL2, 0x23)) return false;

    // CTRL3 Gyro: FS=111 (±2048 °/s, 对齐 MPU6050 ±2000 的量程), ODR=0011 (1kHz) → 0x73
    if (!_writeReg(QMI_ADDR, QMI_REG_CTRL3, 0x73)) return false;

    // CTRL5 LPF: Acc LPF enable bit0, Acc mode[2:1]=10 (5.39% ODR ≈ 54Hz);
    //            Gyro LPF enable bit4, Gyro mode[6:5]=10 (5.39% ODR ≈ 54Hz) → 0x55
    if (!_writeReg(QMI_ADDR, QMI_REG_CTRL5, 0x55)) return false;

    // CTRL7: Enable Acc(bit0) + Gyro(bit1) → 0x03
    if (!_writeReg(QMI_ADDR, QMI_REG_CTRL7, 0x03)) return false;

    delay(10);     // 让 sensor 内部进入 normal mode

    _gyroLsbPerDps = 16.0f;      // ±2048 °/s → 32768/2048 = 16 LSB/dps
    _accelLsbPerG  = 4096.0f;    // ±8g      → 32768/8    = 4096 LSB/g
    return true;
}

void ImuMpu6050::_readQmi8658(int16_t raw[6]) {
    uint8_t buf[12];
    if (!_readRegs(QMI_ADDR, QMI_REG_DATA, buf, 12)) {
        raw[0] = raw[1] = raw[2] = 0;
        raw[3] = raw[4] = raw[5] = 0;
        return;
    }
    // 顺序: AX AY AZ GX GY GZ, little-endian int16
    raw[0] = (int16_t)(buf[0]  | (buf[1]  << 8));
    raw[1] = (int16_t)(buf[2]  | (buf[3]  << 8));
    raw[2] = (int16_t)(buf[4]  | (buf[5]  << 8));
    raw[3] = (int16_t)(buf[6]  | (buf[7]  << 8));
    raw[4] = (int16_t)(buf[8]  | (buf[9]  << 8));
    raw[5] = (int16_t)(buf[10] | (buf[11] << 8));
}

// ─── 公共 API ────────────────────────────────────
bool ImuMpu6050::begin() {
    // 先探 QMI8658 (0x6B WHO_AM_I=0x05) — 国产常用, 优先匹配
    uint8_t id = 0;
    if (_readRegs(QMI_ADDR, QMI_REG_WHO_AM_I, &id, 1) && id == QMI_WHO_AM_I_VAL) {
        if (_beginQmi8658()) {
            _type = Type::QMI8658;
            _ok = true;
            return true;
        }
    }
    // Fallback 到 MPU6050 (0x68)
    if (_beginMpu6050()) {
        _type = Type::MPU6050;
        _ok = true;
        return true;
    }
    _type = Type::NONE;
    _ok = false;
    return false;
}

const char* ImuMpu6050::name() const {
    switch (_type) {
        case Type::MPU6050: return "MPU6050";
        case Type::QMI8658: return "QMI8658";
        default:            return "none";
    }
}

bool ImuMpu6050::enableMagBypass() {
    if (!_ok) return false;
    switch (_type) {
        case Type::MPU6050: return _bypassMpu6050();
        case Type::QMI8658: return true;    // 无 AUX, noop
        default:            return false;
    }
}

bool ImuMpu6050::calibrateGyro(uint16_t samples) {
    if (!_ok) return false;

    int32_t sum[3] = {0, 0, 0};
    int16_t raw[6];

    for (uint16_t i = 0; i < samples; ++i) {
        switch (_type) {
            case Type::MPU6050: _readMpu6050(raw); break;
            case Type::QMI8658: _readQmi8658(raw); break;
            default: return false;
        }
        sum[0] += raw[3];       // gx
        sum[1] += raw[4];       // gy
        sum[2] += raw[5];       // gz
        delayMicroseconds(500); // ~2kHz 采样
    }
    _gyroBias[0] = (int16_t)(sum[0] / samples);
    _gyroBias[1] = (int16_t)(sum[1] / samples);
    _gyroBias[2] = (int16_t)(sum[2] / samples);
    return true;
}

void ImuMpu6050::read(float gyro_dps[3], float accel_g[3]) {
    if (!_ok) {
        gyro_dps[0] = gyro_dps[1] = gyro_dps[2] = 0;
        accel_g[0] = accel_g[1] = 0; accel_g[2] = 1;
        return;
    }

    int16_t raw[6];
    switch (_type) {
        case Type::MPU6050: _readMpu6050(raw); break;
        case Type::QMI8658: _readQmi8658(raw); break;
        default: return;
    }

    _lastRawA[0] = raw[0]; _lastRawA[1] = raw[1]; _lastRawA[2] = raw[2];
    _lastRawG[0] = raw[3]; _lastRawG[1] = raw[4]; _lastRawG[2] = raw[5];

    // 机体系 FLU: X 向前、Y 向左、Z 向上 (MPU6050 安装方向已确认).
    // accel / gyro 必须在同一个右手坐标系; 不能为显示方向单独翻 ax.
    // QMI8658 分支要求同样的安装朝向; 其他安装必须对两组向量统一旋转.
    gyro_dps[0] = (raw[3] - _gyroBias[0]) / _gyroLsbPerDps;
    gyro_dps[1] = (raw[4] - _gyroBias[1]) / _gyroLsbPerDps;
    gyro_dps[2] = (raw[5] - _gyroBias[2]) / _gyroLsbPerDps;

    accel_g[0] =  raw[0] / _accelLsbPerG;
    accel_g[1] =  raw[1] / _accelLsbPerG;
    accel_g[2] =  raw[2] / _accelLsbPerG;
}
