#ifndef IMU_MPU6050_H
#define IMU_MPU6050_H

#include <Arduino.h>

/**
 * 6-DOF IMU 驱动, 运行时自动探测双兼容:
 *   - MPU6050 (InvenSense, 0x68, WHO_AM_I@0x75=0x68)
 *   - QMI8658 (QST,       0x6B, WHO_AM_I@0x00=0x05)
 * (类名保留 ImuMpu6050 向后兼容, 和 MagQmc5883l 下面藏着 HMC5883L 一个套路.)
 *
 * begin() 优先探 QMI8658 (国产便宜, 用户近期替换方向), 没有再 fallback MPU6050.
 * read() 内部按 _type 分发, 对外统一输出 gyro_dps / accel_g (FLU 机体系).
 *
 * 芯片物理摆放 (MPU6050 2026-12-09 用户确认):
 *   chip +X = 机头, chip +Y = 左翼(!非右), chip +Z = 上
 *   accel 与 gyro 均直通; 静止水平 accel ≈ (0, 0, +1g).
 *   roll+ = 右翼下沉, pitch+ = 机头下俯, yaw+ = 俯视逆时针.
 * Betaflight 显示坐标转换只在 MSP 出口做, 不污染姿态解算/控制轴系.
 * QMI8658 分支也要求上述安装朝向; 其他安装需对 accel/gyro 使用同一旋转.
 */
class ImuMpu6050 {
public:
    enum class Type : uint8_t { NONE, MPU6050, QMI8658 };

    bool begin();                      // 探测 + init, 失败重试 5 次
    bool calibrateGyro(uint16_t samples = 1000);
    void read(float gyro_dps[3], float accel_g[3]);

    // GY-87 等 10-DOF 模组的 HMC5883L 挂在 MPU6050 AUX I2C 上, 需要开 bypass.
    // QMI8658 单片无 AUX, 这里返回 true (noop), 调用方照常调, 后续 mag/baro
    // begin() 在空总线上自然失败 → healthy=false, 整条链路自动 cascade.
    bool enableMagBypass();

    bool healthy() const { return _ok; }
    Type type() const    { return _type; }
    const char* name() const;   // "MPU6050" / "QMI8658" / "none"

    int16_t rawGyro(uint8_t axis) const  { return _lastRawG[axis]; }
    int16_t rawAccel(uint8_t axis) const { return _lastRawA[axis]; }

private:
    bool _ok = false;
    Type _type = Type::NONE;
    int16_t _gyroBias[3] = {0, 0, 0};
    int16_t _lastRawG[3] = {0, 0, 0};
    int16_t _lastRawA[3] = {0, 0, 0};

    // 两种芯片在选中量程下的 LSB 系数.
    // MPU6050: ±2000 °/s → 16.4 LSB/dps; ±8g → 4096 LSB/g
    // QMI8658: ±2048 °/s → 16   LSB/dps; ±8g → 4096 LSB/g
    float _gyroLsbPerDps = 16.4f;
    float _accelLsbPerG  = 4096.0f;

    // ─── MPU6050 分支 ────────────────────────────────
    bool _beginMpu6050();
    void _readMpu6050(int16_t raw[6]);     // [ax ay az gx gy gz]
    bool _bypassMpu6050();

    // ─── QMI8658 分支 ────────────────────────────────
    static constexpr uint8_t QMI_ADDR = 0x6B;
    bool _beginQmi8658();
    void _readQmi8658(int16_t raw[6]);     // [ax ay az gx gy gz]
    bool _writeReg(uint8_t addr, uint8_t reg, uint8_t val);
    bool _readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n);
};

#endif // IMU_MPU6050_H
