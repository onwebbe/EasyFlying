#pragma once
#include <cstdint>

constexpr int MPU6050_GYRO_FS_2000 = 3;
constexpr int MPU6050_ACCEL_FS_8 = 2;
constexpr int MPU6050_DLPF_BW_42 = 3;

namespace TestImu {
inline int16_t raw[6] = {0, 0, 4096, 0, 0, 0};
}

class MPU6050 {
public:
    void initialize() {}
    bool testConnection() { return true; }
    void setFullScaleGyroRange(int) {}
    void setFullScaleAccelRange(int) {}
    void setDLPFMode(int) {}
    void setRate(int) {}
    void getMotion6(int16_t* ax, int16_t* ay, int16_t* az,
                    int16_t* gx, int16_t* gy, int16_t* gz) {
        *ax = TestImu::raw[0]; *ay = TestImu::raw[1]; *az = TestImu::raw[2];
        *gx = TestImu::raw[3]; *gy = TestImu::raw[4]; *gz = TestImu::raw[5];
    }
};
