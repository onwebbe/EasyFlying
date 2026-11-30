#ifndef BARO_BMP180_H
#define BARO_BMP180_H

#include <Arduino.h>

/**
 * BMP180 (Bosch) 气压计驱动, I2C 地址 0x77.
 *
 * BMP180 不支持连续读, 必须显式触发+等待+读取, 分两步:
 *   1. 启动温度转换 (写 0xF4=0x2E) → 等 4.5ms → 读 UT (16-bit)
 *   2. 启动压力转换 (写 0xF4=0x34|(OSS<<6)) → 等 OSS 对应 ms → 读 UP (19-bit)
 *
 * 我们用 OSS=1 (SCO 延时 7.5ms), 更新频率 ~25Hz 足够高度估计.
 *
 * 读完后用 EEPROM (0xAA..0xBF) 的 11 个 int16/uint16 校准系数做 Bosch 原厂补偿公式,
 * 输出真实温度 (0.1°C) 和压强 (Pa).
 *
 * API 风格: 把状态机藏在 update() 里, 每次调一步 (读 or 发 or wait), 调用方按
 * 25Hz 节奏调即可. getLatest*() 读最新一次完成转换的值.
 */
class BaroBmp180 {
public:
    bool begin();                       // 读校准系数, probe chip ID (0x55)
    void update();                      // ~25Hz 调用; 内部状态机推进一步
    bool healthy() const { return _ok; }

    int32_t  pressure_pa()   const { return _p_pa; }
    int16_t  temperature_cC() const { return _t_cC; }   // 0.01 °C
    int16_t  vario_cm_s()    const { return (int16_t)_vario_cm_s; }   // 垂直爬升率

    // 以 seaLevel_pa 为海平面参考计算相对高度 (cm), 需要调用方先地面校准
    void     setSeaLevelPa(int32_t pa) { _sea_pa = pa; }
    int32_t  seaLevelPa() const        { return _sea_pa; }
    int32_t  altitude_cm() const;

    // 地面校准: 当前 _p_pa 反算 _sea_pa 使 altitude_cm() 读出 target_cm.
    // 公式: p0 = p * (1 - h/44330)^(-5.2558). 返回 true 表示有有效压力读数并
    // 完成校准; 返回 false 表示 _p_pa 还没准备好 (调用方该再等一拍).
    bool     calibrateToAltitudeCm(int32_t target_cm);

private:
    bool _ok = false;
    static constexpr uint8_t ADDR = 0x77;
    static constexpr uint8_t OSS  = 1;    // oversampling 1 = 7.5ms, 2 LSB 噪声

    // Bosch 原厂校准系数
    int16_t  _ac1 = 0, _ac2 = 0, _ac3 = 0;
    uint16_t _ac4 = 0, _ac5 = 0, _ac6 = 0;
    int16_t  _b1  = 0, _b2  = 0, _mb  = 0, _mc  = 0, _md  = 0;

    // 状态机
    enum class State : uint8_t { IDLE, WAIT_T, WAIT_P };
    State    _state = State::IDLE;
    uint32_t _wait_until_ms = 0;
    int32_t  _ut = 0;                    // 上一次原始温度
    int32_t  _b5 = 0;                    // 温度补偿中间量, 压力公式复用

    // 输出
    int32_t  _p_pa  = 0;
    int16_t  _t_cC  = 0;
    int32_t  _sea_pa = 101325;           // 默认 1 atm

    // Vario (垂直速度 cm/s): 对 altitude_cm 一阶 LPF 微分, τ≈300ms 抗压力噪声.
    // 只在 WAIT_P 产出新压力那一拍更新, 用实测 millis() 差分补偿 BMP180
    // 温压交替导致的不等间隔 (~80ms/新高度, 温度 tick 不动).
    float    _vario_cm_s     = 0.0f;
    int32_t  _last_alt_cm    = 0;
    uint32_t _last_vario_ms  = 0;

    bool _readCalib();
    bool _writeReg(uint8_t reg, uint8_t val);
    bool _readRegs(uint8_t reg, uint8_t* buf, uint8_t n);
    void _computeTemperature();          // 用 _ut 产出 _t_cC + _b5
    void _computePressure(int32_t up);   // 用 up + _b5 产出 _p_pa
};

extern BaroBmp180 g_baro;

#endif // BARO_BMP180_H
