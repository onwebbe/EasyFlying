#pragma once
#include <Arduino.h>

struct __attribute__((packed)) PersistBlock {
    uint16_t magic;          // 0x8266
    uint8_t  version;        // M4=1, M5+=2, M14+=3 (加 attitude_offset_*)
    uint8_t  frame;          // 0=quad 1=plane (reserved, write current compile frame)
    uint8_t  pid[10][3];     // 30B, BF display values
    uint8_t  rc_tuning[23];  // M5: BF 4.3 MSP_SET_RC_TUNING 完整 raw payload 透传缓存.
                             // version 2 新字段, 替换 M4 的 rc_rate/rc_expo/roll_pitch_rate/yaw_rate 4B.
    int16_t  gyro_bias[3];   // 6B, reserved for future (write 0 for now)
    float    attitude_offset_roll_deg;   // V3: IMU 水平安装 roll 偏移 (Joy1 长按 3s 标定)
    float    attitude_offset_pitch_deg;  // V3: IMU 水平安装 pitch 偏移
    uint16_t crc;            // CRC16-CCITT over everything above
};
static_assert(sizeof(PersistBlock) <= 128, "EEPROM budget exceeded");

class Storage {
public:
    void begin();                 // EEPROM.begin(128). Call load(); if invalid, loadDefaults()+save().
    bool load();                  // Returns true if valid block found; copies pid/rc_* into g_params.
    void save();                  // Reads g_params, writes block + CRC, EEPROM.commit().
    bool loadedFromEeprom() const { return _loadedFromEeprom; }  // M8: false 代表走了默认值 (首次上电或 CRC 失败)
    static uint16_t crc16(const uint8_t* data, size_t len);

private:
    bool _loadedFromEeprom = false;   // begin() 内置位
    bool _needsUpgradeSave = false;   // M14+: load() 从 V2 迁移成功, begin() 收尾 save() 升 V3
};

extern Storage g_storage;
