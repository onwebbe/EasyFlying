// MPU6050 独立诊断 sketch
// 用途: 当飞控姿态立方体不动时, 排查 I2C 总线 / MPU6050 死活
// 用法:
//   ~/.platformio/penv/bin/pio run -e i2cscan -t upload
//   然后 pio device monitor -b 115200 (或 screen /dev/tty.usbserial-210 115200)

#include <Arduino.h>
#include <Wire.h>

static constexpr uint8_t SDA_PIN = 4;   // GPIO4 (与飞控一致)
static constexpr uint8_t SCL_PIN = 5;   // GPIO5
static constexpr uint32_t I2C_HZ = 400000UL;

// MPU6050 寄存器
static constexpr uint8_t MPU_ADDR_LOW  = 0x68;   // AD0=GND
static constexpr uint8_t MPU_ADDR_HIGH = 0x69;   // AD0=VCC
static constexpr uint8_t REG_WHO_AM_I  = 0x75;
static constexpr uint8_t REG_PWR_MGMT  = 0x6B;
static constexpr uint8_t REG_ACCEL_X   = 0x3B;

static uint8_t readReg(uint8_t addr, uint8_t reg) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.endTransmission(false);     // repeated start
    Wire.requestFrom((int)addr, 1, true);
    return Wire.available() ? Wire.read() : 0xFF;
}

static bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission(true) == 0;
}

static bool readBytes(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t len) {
    Wire.beginTransmission(addr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    Wire.requestFrom((int)addr, (int)len, (int)true);
    for (uint8_t i = 0; i < len; ++i) {
        if (!Wire.available()) return false;
        buf[i] = Wire.read();
    }
    return true;
}

static void scanBus() {
    Serial.println(F("\n[Scan] 扫描 I2C 0x03..0x77"));
    uint8_t count = 0;
    for (uint8_t a = 0x03; a < 0x78; ++a) {
        Wire.beginTransmission(a);
        uint8_t err = Wire.endTransmission();
        if (err == 0) {
            Serial.printf("  >> 发现设备 0x%02X\n", a);
            count++;
        }
    }
    Serial.printf("[Scan] 共 %u 个设备\n", count);
    if (count == 0) {
        Serial.println(F("[Scan] !!! 总线上没有任何设备 !!!"));
        Serial.println(F("  检查: SDA/SCL 接线, 上拉电阻 (4.7k 到 3.3V), MPU6050 电源"));
    }
}

static void probeMpu(uint8_t addr) {
    Serial.printf("\n[MPU] 探测 0x%02X ...\n", addr);

    uint8_t who = readReg(addr, REG_WHO_AM_I);
    Serial.printf("[MPU] 0x%02X.WHO_AM_I (0x75) = 0x%02X\n", addr, who);
    // 典型值: MPU6050=0x68, MPU6500=0x70, MPU9250=0x71, ICM20608=0xAF
    // 山寨 MPU6050 可能是 0x72, 0x98
    if (who == 0xFF) {
        Serial.println(F("[MPU]   NACK — 该地址没响应"));
        return;
    }
    const char* name = "未知";
    if (who == 0x68) name = "MPU6050 (正品)";
    else if (who == 0x70) name = "MPU6500";
    else if (who == 0x71) name = "MPU9250";
    else if (who == 0x72) name = "MPU6050 clone (常见)";
    else if (who == 0x73) name = "MPU6050 clone";
    else if (who == 0x98) name = "MPU6050 clone";
    else if (who == 0xAF) name = "ICM20608";
    Serial.printf("[MPU]   芯片识别: %s\n", name);

    // 唤醒 (clear sleep bit)
    Serial.printf("[MPU] 唤醒: 写 PWR_MGMT_1 (0x6B) = 0x00 ...");
    bool ok = writeReg(addr, REG_PWR_MGMT, 0x00);
    Serial.println(ok ? " OK" : " 写入失败");
    delay(50);

    uint8_t pwr = readReg(addr, REG_PWR_MGMT);
    Serial.printf("[MPU]   PWR_MGMT_1 回读 = 0x%02X (期待 0x00)\n", pwr);

    // 读 raw 加速度 + 温度 + 陀螺 (14B 从 0x3B 开始)
    uint8_t buf[14];
    if (!readBytes(addr, REG_ACCEL_X, buf, 14)) {
        Serial.println(F("[MPU] 读取 raw 数据失败"));
        return;
    }
    int16_t ax = (buf[0] << 8) | buf[1];
    int16_t ay = (buf[2] << 8) | buf[3];
    int16_t az = (buf[4] << 8) | buf[5];
    int16_t tp = (buf[6] << 8) | buf[7];
    int16_t gx = (buf[8] << 8) | buf[9];
    int16_t gy = (buf[10] << 8) | buf[11];
    int16_t gz = (buf[12] << 8) | buf[13];

    // ±2g 默认: 16384 LSB/g, 温度: /340 + 36.53
    float ag[3] = { ax / 16384.0f, ay / 16384.0f, az / 16384.0f };
    float tempC = tp / 340.0f + 36.53f;
    float gdps[3] = { gx / 131.0f, gy / 131.0f, gz / 131.0f };   // ±250 dps 默认

    Serial.printf("[MPU]   ACC_raw: X=%6d Y=%6d Z=%6d  → %+.2fg %+.2fg %+.2fg\n",
                  ax, ay, az, ag[0], ag[1], ag[2]);
    Serial.printf("[MPU]   TEMP   : %+.1f°C (raw %d)\n", tempC, tp);
    Serial.printf("[MPU]   GYR_raw: X=%6d Y=%6d Z=%6d  → %+.1f %+.1f %+.1f dps\n",
                  gx, gy, gz, gdps[0], gdps[1], gdps[2]);

    // 判定健康
    float a_norm = sqrtf(ag[0]*ag[0] + ag[1]*ag[1] + ag[2]*ag[2]);
    Serial.printf("[MPU]   |ACC| = %.2fg (静止期望 ≈ 1.0g)\n", a_norm);
    if (ag[0] == 0 && ag[1] == 0 && ag[2] == 0) {
        Serial.println(F("[MPU]   !!! 加速度全 0 — 读到的是 power-off 状态 !!!"));
    } else if (a_norm < 0.5f || a_norm > 1.5f) {
        Serial.println(F("[MPU]   加速度范围异常 (可能 FullScale 配置错)"));
    } else {
        Serial.println(F("[MPU]   ✓ 加速度合理"));
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println(F("\n\n===== ESP8266 MPU6050 诊断 ====="));
    Serial.printf("SDA=GPIO%u, SCL=GPIO%u, I2C=%luHz\n", SDA_PIN, SCL_PIN, I2C_HZ);

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(I2C_HZ);
    Wire.setClockStretchLimit(1500);

    scanBus();
    probeMpu(MPU_ADDR_LOW);
    probeMpu(MPU_ADDR_HIGH);

    Serial.println(F("\n===== 进入 1Hz 循环读取 (轻轻摇板子观察变化) ====="));
}

void loop() {
    static uint32_t last = 0;
    if (millis() - last < 500) return;
    last = millis();

    // 先尝试 0x68, 不行再 0x69
    uint8_t addr = (readReg(0x68, REG_WHO_AM_I) != 0xFF) ? 0x68
                 : (readReg(0x69, REG_WHO_AM_I) != 0xFF) ? 0x69 : 0;
    if (addr == 0) {
        Serial.println(F("[Loop] 两个地址都 NACK"));
        return;
    }

    uint8_t buf[14];
    if (!readBytes(addr, REG_ACCEL_X, buf, 14)) {
        Serial.println(F("[Loop] 读取失败"));
        return;
    }
    int16_t ax = (buf[0] << 8) | buf[1];
    int16_t ay = (buf[2] << 8) | buf[3];
    int16_t az = (buf[4] << 8) | buf[5];
    int16_t gx = (buf[8] << 8) | buf[9];
    int16_t gy = (buf[10] << 8) | buf[11];
    int16_t gz = (buf[12] << 8) | buf[13];
    float a_norm = sqrtf((float)ax*ax + (float)ay*ay + (float)az*az) / 16384.0f;
    Serial.printf("[Loop] 0x%02X  acc=(%+6d,%+6d,%+6d) |a|=%.2fg  gyr=(%+5d,%+5d,%+5d)\n",
                  addr, ax, ay, az, a_norm, gx, gy, gz);
}
