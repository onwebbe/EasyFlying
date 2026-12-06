#include "storage.h"
#include "../config/params.h"
#include <EEPROM.h>
#include <string.h>

Storage g_storage;

namespace {
    constexpr uint16_t MAGIC = 0x8266;
    constexpr uint8_t  VERSION = 5;   // M15: 刷新 PID (消除空中电机死区交替停转极限环大摆动), 继承水平零偏
}

uint16_t Storage::crc16(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; ++j) {
            crc <<= 1;
            if (crc & 0x10000) {
                crc ^= 0x1021;
                crc |= 1;
            }
        }
        crc &= 0xFFFF;
    }
    return crc;
}

void Storage::begin() {
    EEPROM.begin(128);
    if (!load()) {
        // Invalid or first boot: load defaults and save
        Params::loadDefaults();
        save();
        _loadedFromEeprom = false;
    } else {
        _loadedFromEeprom = true;
        if (_needsUpgradeSave) {
            // V2 迁移成功, 以 V3 布局持久化 (下次 load() 走正常路径)
            save();
            _needsUpgradeSave = false;
        }
    }
}

bool Storage::load() {
    PersistBlock block;
    EEPROM.get(0, block);

    // Validate magic
    if (block.magic != MAGIC) {
        return false;
    }

    // V5 (当前): 完整 CRC 校验
    if (block.version == VERSION) {
        size_t crc_offset = offsetof(PersistBlock, crc);
        uint16_t computed_crc = crc16((const uint8_t*)&block, crc_offset);
        if (computed_crc != block.crc) {
            return false;
        }
        memcpy(g_params.pid, block.pid, sizeof(block.pid));
        memcpy(g_params.rc_tuning, block.rc_tuning, sizeof(block.rc_tuning));
        g_params.attitude_offset_roll_deg  = block.attitude_offset_roll_deg;
        g_params.attitude_offset_pitch_deg = block.attitude_offset_pitch_deg;
        return true;
    }

    // V3 / V4 迁移到 V5: 刷新最新的平滑默认 PID, 同时 100% 保留用户已测好的水平零偏 (attitude_offset)
    if (block.version == 4 || block.version == 3) {
        size_t prev_crc_offset = offsetof(PersistBlock, crc);
        uint16_t computed_crc = crc16((const uint8_t*)&block, prev_crc_offset);
        if (computed_crc == block.crc) {
            Params::loadDefaults();
            g_params.attitude_offset_roll_deg  = block.attitude_offset_roll_deg;
            g_params.attitude_offset_pitch_deg = block.attitude_offset_pitch_deg;
            _needsUpgradeSave = true;
            return true;
        }
    }

    // V2 迁移: 布局 magic(2)+version(1)+frame(1)+pid(30)+rc_tuning(23)+gyro_bias(6)+crc(2) = 65B.
    //   V2 的 pid/rc_tuning/gyro_bias 字段在 V3 struct 里偏移完全一致, 直接读 block 结构即可;
    //   V3 新增的 attitude_offset_* 字段在 V2 EEPROM 里是过去的 crc + 未初始化字节, 必须清零.
    //   V2 CRC 在 offset 63 (V2 结构尾), 不是 V3 的 offset 71. 单独校验.
    if (block.version == 2) {
        constexpr size_t V2_SIZE_NO_CRC = 2 + 1 + 1 + 30 + 23 + 6;  // = 63
        uint8_t v2_bytes[V2_SIZE_NO_CRC];
        for (size_t i = 0; i < V2_SIZE_NO_CRC; ++i) {
            v2_bytes[i] = EEPROM.read(i);
        }
        uint16_t v2_stored_crc = ((uint16_t)EEPROM.read(V2_SIZE_NO_CRC))
                               | ((uint16_t)EEPROM.read(V2_SIZE_NO_CRC + 1) << 8);
        if (crc16(v2_bytes, V2_SIZE_NO_CRC) != v2_stored_crc) {
            return false;   // V2 CRC 坏 → 不迁移, 走 loadDefaults
        }
        memcpy(g_params.pid, block.pid, sizeof(block.pid));
        memcpy(g_params.rc_tuning, block.rc_tuning, sizeof(block.rc_tuning));
        g_params.attitude_offset_roll_deg  = 0.0f;
        g_params.attitude_offset_pitch_deg = 0.0f;
        _needsUpgradeSave = true;    // begin() 收尾时 save() 升到 V3
        return true;
    }

    return false;
}

void Storage::save() {
    PersistBlock block;
    memset(&block, 0, sizeof(block));

    block.magic = MAGIC;
    block.version = VERSION;
    #ifdef FRAME_PLANE
        block.frame = 1;
    #else
        block.frame = 0;
    #endif

    memcpy(block.pid, g_params.pid, sizeof(block.pid));
    memcpy(block.rc_tuning, g_params.rc_tuning, sizeof(block.rc_tuning));

    // gyro_bias reserved, write 0
    block.gyro_bias[0] = 0;
    block.gyro_bias[1] = 0;
    block.gyro_bias[2] = 0;

    // M14+: attitude offset
    block.attitude_offset_roll_deg  = g_params.attitude_offset_roll_deg;
    block.attitude_offset_pitch_deg = g_params.attitude_offset_pitch_deg;

    // Compute CRC over all bytes except the trailing crc field
    size_t crc_offset = offsetof(PersistBlock, crc);
    block.crc = crc16((const uint8_t*)&block, crc_offset);

    EEPROM.put(0, block);
    EEPROM.commit();
}
