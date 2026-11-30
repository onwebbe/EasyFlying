#include "msp_handlers.h"
#include "msp_serial.h"
#include "msp_ids.h"
#include "msp_profile.h"
#include "../core/fc_state.h"
#include "../config/fw_version.h"
#include "../config/params.h"
#include "../hal/storage.h"
#include "../control/cascade.h"
#include <Arduino.h>
#include <string.h>

namespace {
    MspSerial* s_serial = nullptr;
    Cascade* s_cascade = nullptr;

    inline void put16(uint8_t* p, int16_t v) {
        p[0] = (uint8_t)(v & 0xFF);
        p[1] = (uint8_t)((v >> 8) & 0xFF);
    }
    inline void put32(uint8_t* p, uint32_t v) {
        p[0] = (uint8_t)(v & 0xFF);
        p[1] = (uint8_t)((v >> 8)  & 0xFF);
        p[2] = (uint8_t)((v >> 16) & 0xFF);
        p[3] = (uint8_t)((v >> 24) & 0xFF);
    }
}

namespace MspHandlers {

void setSerial(MspSerial* s) { s_serial = s; }
void setCascade(Cascade* c) { s_cascade = c; }

bool handle(uint8_t cmd, const uint8_t* data, uint8_t size) {
    if (!s_serial) return false;

    uint8_t buf[64];

    switch (cmd) {

    // ─── 握手 5 件套 ──────────────────────────────────
    case MSP_API_VERSION: {
        buf[0] = MSP_API_PROTOCOL;
        buf[1] = MSP_API_MAJOR;
        buf[2] = MSP_API_MINOR;
        s_serial->reply(cmd, buf, 3);
        return true;
    }
    case MSP_FC_VARIANT: {
        memcpy(buf, MSP_FC_VARIANT_STR, 4);
        s_serial->reply(cmd, buf, 4);
        return true;
    }
    case MSP_FC_VERSION: {
        buf[0] = MSP_FC_VERSION_MAJ;
        buf[1] = MSP_FC_VERSION_MIN;
        buf[2] = MSP_FC_VERSION_PAT;
        s_serial->reply(cmd, buf, 3);
        return true;
    }
    case MSP_BOARD_INFO: {
        // 4B id + 2B hw rev + 1B type (optional) → 用 BF 期望的最小 7B
        memcpy(buf, "ESP8", 4);     // board identifier
        buf[4] = 0; buf[5] = 1;     // hw rev
        buf[6] = 0;                 // type
        s_serial->reply(cmd, buf, 7);
        return true;
    }
    case MSP_UID: {
        // 12 字节 CPU unique id. ESP8266 只有 4B chipId, 重复填充到 12B.
        const uint32_t cid = ESP.getChipId();
        put32(buf + 0, cid);
        put32(buf + 4, cid ^ 0xA5A5A5A5u);
        put32(buf + 8, cid ^ 0x5A5A5A5Au);
        s_serial->reply(cmd, buf, 12);
        return true;
    }
    case MSP_NAME: {
        // 板子名字 (无长度前缀, 纯 ASCII)
        const char* name = "EASYFLY";
        uint8_t len = (uint8_t)strlen(name);
        memcpy(buf, name, len);
        s_serial->reply(cmd, buf, len);
        return true;
    }
    case MSP_BUILD_INFO: {
        // 11B date + 8B time + 7B hash = 26B
        memset(buf, ' ', 26);
        memcpy(buf,      __DATE__, 11);  // "Oct 30 2026"
        memcpy(buf + 11, __TIME__,  8);
        memcpy(buf + 19, "M3     ", 7);
        s_serial->reply(cmd, buf, 26);
        return true;
    }
    case MSP_IDENT: {
        // Legacy, 兼容老 Configurator: version(1), multitype(1), msp_version(1), capability(4)
        buf[0] = 240;      // 2.40
        buf[1] = 3;        // QUADX
        buf[2] = MSP_API_PROTOCOL;
        put32(buf + 3, 0);
        s_serial->reply(cmd, buf, 7);
        return true;
    }

    // ─── 状态 / 遥测 ──────────────────────────────────
    case MSP_STATUS: {
        // cycle_time(2) + i2c_err(2) + sensor(2) + flag(4) + profile(1)
        put16(buf + 0, g_fc.loop_time_us);
        put16(buf + 2, 0);                             // i2c err
        // M9: bit1 = BARO, bit2 = MAG, 健康时置位 (Configurator Setup 页激活)
        uint16_t sensors = 0x21;                       // ACC(bit0) + GYRO(bit5)
        if (g_fc.baro.healthy)    sensors |= 0x02;     // BARO(bit1)
        if (g_fc.att.mag_healthy) sensors |= 0x04;     // MAG(bit2)
        put16(buf + 4, sensors);
        uint32_t flag = (g_fc.mode == FlightMode::ARMED) ? 0x01 : 0x00;
        put32(buf + 6, flag);
        buf[10] = 0;
        s_serial->reply(cmd, buf, 11);
        return true;
    }
    case MSP_STATUS_EX: {
        // BF 4.3 Configurator (API 1.44) 期望 22B:
        // cycleTime(2) + i2cErr(2) + activeSensors(2) + mode(4) +
        // profile(1) + cpuload(2) + numProfiles(1) + rateProfile(1) +
        // flightModeFlagsByteCount(1)=0 + armingDisableCount(1) +
        // armingDisableFlags(4) + configStateFlag(1)
        put16(buf + 0, g_fc.loop_time_us);              // cycleTime µs
        put16(buf + 2, 0);                               // i2c err
        uint16_t sensors_ex = 0x21;                      // ACC + GYRO
        if (g_fc.baro.healthy)    sensors_ex |= 0x02;    // M9: BARO
        if (g_fc.att.mag_healthy) sensors_ex |= 0x04;    // M9: MAG
        put16(buf + 4, sensors_ex);                      // sensors
        uint32_t flightMode = (g_fc.mode == FlightMode::ARMED) ? 0x01 : 0x00;
        put32(buf + 6, flightMode);                      // mode flags u32
        buf[10] = 0;                                     // current PID profile
        put16(buf + 11, 0);                              // cpuload %
        buf[13] = 1;                                     // numProfiles
        buf[14] = 0;                                     // rateProfile
        buf[15] = 0;                                     // flightModeFlags byte count (0 = no extra bytes)
        buf[16] = 0;                                     // arming disable count
        put32(buf + 17, 0);                              // arming disable flags u32
        buf[21] = 0;                                     // config state flag (reboot required bits)
        s_serial->reply(cmd, buf, 22);
        return true;
    }
    case MSP_SENSOR_STATUS: {
        // 11B: hwHealthy(1) + hwGyroStatus(1) + hwAccStatus(1) + hwCompass(1) +
        //      hwBaro(1) + hwGps(1) + hwRangefinder(1) + hwPitot(1) + hwOptflow(1)
        buf[0] = 1;   // hardware healthy
        buf[1] = 1;   // gyro OK
        buf[2] = 1;   // acc OK
        buf[3] = g_fc.att.mag_healthy ? 1 : 0;   // M9: compass
        buf[4] = g_fc.baro.healthy    ? 1 : 0;   // M9: baro
        for (uint8_t i = 5; i < 11; ++i) buf[i] = 0;
        s_serial->reply(cmd, buf, 11);
        return true;
    }
    case MSP_MIXER_CONFIG: {
        // Setup 页 initModel() 用 mixerList[mixer - 1].model 加载 3D cube 模型.
        // 若 mixer=0 → mixerList[-1].model → TypeError 异常 → Setup 页 init 中断 → 菜单卡死.
        // 必须 >= 1. BF 4.3 mixerList: 3=QuadX, 8=Flying Wing.
        #ifdef FRAME_PLANE
            buf[0] = 8;   // Flying Wing
        #else
            buf[0] = 3;   // QuadX
        #endif
        buf[1] = 0;       // reverseMotorDir
        s_serial->reply(cmd, buf, 2);
        return true;
    }
    case MSP_RAW_IMU: {
        // 3×2B acc + 3×2B gyro + 3×2B mag = 18B
        // Betaflight 期望: acc 为 raw int16 (±8g → ±4096 LSB), gyro 为 dps*4
        put16(buf + 0,  (int16_t)(g_fc.att.accel_g[0] * 4096.0f));
        put16(buf + 2,  (int16_t)(g_fc.att.accel_g[1] * 4096.0f));
        put16(buf + 4,  (int16_t)(g_fc.att.accel_g[2] * 4096.0f));
        put16(buf + 6,  (int16_t)(g_fc.att.gyro_dps[0] * 4));
        put16(buf + 8,  (int16_t)(g_fc.att.gyro_dps[1] * 4));
        put16(buf + 10, (int16_t)(g_fc.att.gyro_dps[2] * 4));
        // M9: QMC5883L body-frame 读数. QMC ±8G 下 raw ~3000 LSB/G, 直接截 int16
        // (地球磁场 ~0.5G → raw ~1500, 不溢出). 若 mag_healthy=false, mag_body 全 0.
        put16(buf + 12, (int16_t)g_fc.att.mag_body[0]);
        put16(buf + 14, (int16_t)g_fc.att.mag_body[1]);
        put16(buf + 16, (int16_t)g_fc.att.mag_body[2]);
        s_serial->reply(cmd, buf, 18);
        return true;
    }
    case MSP_ATTITUDE: {
        // roll (2B, 0.1°, -1800..1800), pitch (2B, 0.1°, -900..900), yaw (2B, °)
        // M8+: pitch 符号翻, 实测 "抬头 板子 → Configurator 低头" 对不上 (内部 ENU 惯例
        // pitch 机头上 +, BTFL Configurator Setup 立方体渲染反向). 只在 MSP 出口翻,
        // 不动 g_fc.att.pitch_deg 以保持 Mahony/PID 符号链路一致.
        // M8+: yaw 同样翻 (实测板子左转 Configurator 右转), 且 yaw_deg 内部 0..360
        // 翻完后要归到 ±180 (BTFL MSP_ATTITUDE 期望 int16 degree).
        int16_t yaw_bf = (int16_t)(-g_fc.att.yaw_deg);
        if (yaw_bf >  180) yaw_bf -= 360;
        if (yaw_bf < -180) yaw_bf += 360;
        put16(buf + 0, (int16_t)( g_fc.att.roll_deg  * 10));
        put16(buf + 2, (int16_t)(-g_fc.att.pitch_deg * 10));
        put16(buf + 4, yaw_bf);
        s_serial->reply(cmd, buf, 6);
        return true;
    }
    case MSP_ANALOG: {
        // BF 4.3 Configurator 期望 9B:
        // voltage u8 (0.1V legacy) + mAhdrawn u16 + rssi u16 (0-1023) +
        // amperage s16 (0.01A) + voltage u16 (0.01V, 新字段)
        buf[0] = (uint8_t)(g_fc.vbat_mv / 100);          // 0.1V legacy
        put16(buf + 1, 0);                                // mAhdrawn
        put16(buf + 3, 0);                                // rssi 0..1023
        put16(buf + 5, 0);                                // amperage 0.01A
        put16(buf + 7, (int16_t)(g_fc.vbat_mv / 10));    // voltage 0.01V (new)
        s_serial->reply(cmd, buf, 9);
        return true;
    }
    case MSP_RC: {
        // 8 ch × 2B, 1000..2000
        // roll pitch yaw throttle aux1..4
        auto chMap = [](int16_t v) -> int16_t {
            int32_t x = 1500 + (int32_t)v * 5;
            if (x < 1000) x = 1000;
            if (x > 2000) x = 2000;
            return (int16_t)x;
        };
        put16(buf + 0, chMap(g_fc.rx.roll));
        put16(buf + 2, chMap(g_fc.rx.pitch));
        put16(buf + 4, chMap(g_fc.rx.yaw));
        // throttle: 0..1000 → 1000..2000
        int32_t t = 1000 + g_fc.rx.throttle_pct;
        if (t > 2000) t = 2000;
        put16(buf + 6, (int16_t)t);
        put16(buf + 8,  g_fc.rx.btnA ? 2000 : 1000);
        put16(buf + 10, g_fc.rx.btnB ? 2000 : 1000);
        put16(buf + 12, 1500);
        put16(buf + 14, 1500);
        s_serial->reply(cmd, buf, 16);
        return true;
    }
    case MSP_MOTOR: {
        // 8 motors × 2B
        memset(buf, 0, 16);
        for (uint8_t i = 0; i < 4; ++i) {
            put16(buf + i * 2, g_fc.motor_pwm[i]);
        }
        s_serial->reply(cmd, buf, 16);
        return true;
    }

    // ─── BOX 名字 / ID ────────────────────────────────
    case MSP_BOXNAMES: {
        const char* s = MSP_BOXNAMES_STR;
        uint8_t len = (uint8_t)strlen(s);
        if (len > sizeof(buf)) len = sizeof(buf);
        memcpy(buf, s, len);
        s_serial->reply(cmd, buf, len);
        return true;
    }
    case MSP_BOXIDS: {
        memcpy(buf, MSP_BOXIDS_BYTES, MSP_BOXIDS_LEN);
        s_serial->reply(cmd, buf, MSP_BOXIDS_LEN);
        return true;
    }

    // ─── 占位: 空回复 (让 Configurator 不卡住) ────────
    case MSP_PID: {
        // 10 slots × 3 bytes = 30B, BF display values
        memcpy(buf, g_params.pid, 30);
        s_serial->reply(cmd, buf, 30);
        return true;
    }
    case MSP_RC_TUNING: {
        // BF 4.3 (API 1.44) 完整 23B RC_TUNING. 透传 g_params.rc_tuning raw buffer,
        // 字节字段顺序由 BF Configurator JS 的 crunch/parse 定义 — 见 params.h 注释.
        // SET_RC_TUNING 存什么, GET_RC_TUNING 原样回, Save → UI 保持新值 (非 reset).
        memcpy(buf, g_params.rc_tuning, 23);
        s_serial->reply(cmd, buf, 23);
        return true;
    }
    case MSP_SERVO:
        memset(buf, 0, 32);
        s_serial->reply(cmd, buf, 0);
        return true;
    case MSP_ALTITUDE: {
        // 6B: altitude i32 (cm) + vario i16 (cm/s)
        // M9: 从 g_fc.baro 读. 失联时都归 0.
        // vario: BMP180 对 altitude_cm 一阶 LPF 微分 τ≈300ms, Configurator Sensors 页第二条曲线
        int32_t alt  = g_fc.baro.healthy ? g_fc.baro.altitude_cm : 0;
        int16_t vari = g_fc.baro.healthy ? g_fc.baro.vario_cm_s  : 0;
        put32(buf + 0, (uint32_t)alt);
        put16(buf + 4, (uint16_t)vari);
        s_serial->reply(cmd, buf, 6);
        return true;
    }

    // ─── BF 4.3 PID Tuning 页加载链 (全 0 占位, Configurator 不 crash) ──
    // pid_tuning.js 顺序: PID_CONTROLLER → PIDNAMES → PID → PID_ADVANCED →
    //   RC_TUNING → FILTER_CONFIG → RC_DEADBAND → MOTOR_CONFIG → (API≥1.44)
    //   SIMPLIFIED_TUNING → ADVANCED_CONFIG → MIXER_CONFIG → populate UI.
    // 任何一环 payload 长度不匹配 → Configurator JS readU16() 越界 →
    // populate 中断 → PID 页顶部格子全空. 这里按 BF 4.3 (API 1.44) 的 parser
    // 字节数回正确长度的 0 payload. 字段值 BF 用默认填, 不影响 K3 读改保存流程.
    case MSP_PID_CONTROLLER: {    // 59 → 1B PID controller index (0=BF default)
        buf[0] = 0;
        s_serial->reply(cmd, buf, 1);
        return true;
    }
    case MSP_PIDNAMES: {          // 117 → BF 10 组标准名字 (';' 分隔)
        static const char kPidNames[] = "ROLL;PITCH;YAW;ALT;Pos;PosR;NavR;LEVEL;MAG;VEL;";
        s_serial->reply(cmd, (const uint8_t*)kPidNames, sizeof(kPidNames) - 1);
        return true;
    }
    case MSP_PID_ADVANCED: {      // 94 → 57B (API 1.44, 顶部 D Max/FF 来源)
        memset(buf, 0, 57);
        s_serial->reply(cmd, buf, 57);
        return true;
    }
    case MSP_FILTER_CONFIG: {     // 92 → 46B (API 1.44)
        memset(buf, 0, 46);
        s_serial->reply(cmd, buf, 46);
        return true;
    }
    case MSP_RC_DEADBAND: {       // 125 → 5B (3×U8 + U16)
        memset(buf, 0, 5);
        s_serial->reply(cmd, buf, 5);
        return true;
    }
    case MSP_MOTOR_CONFIG: {      // 131 → 10B (3×U16 + 4×U8 since API 1.42)
        put16(buf + 0, 1070);     // minthrottle (BF 默认)
        put16(buf + 2, 2000);     // maxthrottle
        put16(buf + 4, 1000);     // mincommand
        buf[6] = 4;               // motor_count (quad)
        buf[7] = 14;              // motor_poles (占位)
        buf[8] = 0;               // use_dshot_telemetry
        buf[9] = 0;               // use_esc_sensor
        s_serial->reply(cmd, buf, 10);
        return true;
    }
    case MSP_SIMPLIFIED_TUNING: { // 140 → 17 + 18 + 18 = 53B
        memset(buf, 0, 53);
        s_serial->reply(cmd, buf, 53);
        return true;
    }
    case MSP_ADVANCED_CONFIG: {   // 90 → 9 (base) + 11 (1.42+) = 20B
        memset(buf, 0, 20);
        buf[0] = 1;               // gyro_sync_denom
        buf[1] = 1;               // pid_process_denom
        s_serial->reply(cmd, buf, 20);
        return true;
    }
    // ─── PID 设置 + 应用 ──────────────────────────────
    case MSP_SET_PID: {
        // Expect 30 bytes: 10 × (P, I, D)
        if (size == 30) {
            memcpy(g_params.pid, data, 30);
            if (s_cascade) {
                Params::applyToCascade(*s_cascade);
            }
        }
        s_serial->replyEmpty(cmd);
        return true;
    }

    // ─── RC Tuning 设置 ──────────────────────────────
    case MSP_SET_RC_TUNING: {
        // BF 4.3 Configurator 发完整 23B (API 1.44), 旧 BF 发 11B. 容忍任意长度:
        // 存 min(size, 23) 到 raw buffer, 不足字节保持上一次状态 (Save 增量)
        // → GET_RC_TUNING 原样回, UI 不会 reset.
        const uint8_t n = (size > 23) ? 23 : size;
        memcpy(g_params.rc_tuning, data, n);
        s_serial->replyEmpty(cmd);
        return true;
    }

    // ─── EEPROM 保存 ──────────────────────────────
    case MSP_EEPROM_WRITE: {
        g_storage.save();
        s_serial->replyEmpty(cmd);
        return true;
    }

    default:
        // 未知 cmd: 回 32B 全 0 payload (不是空), 这样 Configurator 握手里
        // 的 FEATURE_CONFIG / RX_CONFIG / SENSOR_CONFIG / MIXER_CONFIG 等
        // 配置查询会读到 0 字段 (合理默认值) 而不是 undefined (JS crash → 判为未收到).
        memset(buf, 0, 32);
        s_serial->reply(cmd, buf, 32);
        return true;
    }
}

} // namespace MspHandlers
