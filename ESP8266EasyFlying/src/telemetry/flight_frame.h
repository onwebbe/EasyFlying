#pragma once

#include "../core/fc_state.h"
#include "../config/params.h"

namespace FlightTelemetry {

constexpr size_t BASIC_CAPACITY = 240; // remote receive buffer is 256 bytes
constexpr uint16_t DIAGNOSTIC_PORT = 8268;
constexpr uint32_t RECORD_MAGIC = 0x32444645; // little-endian "EFD2"
constexpr uint8_t RECORD_CAPACITY = 64;      // 16KiB, 12.8 seconds at 5Hz

struct Snapshot {
    FcState fc;
    RuntimeParams params;
    uint32_t sample_ms;
    uint32_t sequence;
    uint32_t previous_tx_us;
    int rssi;
    bool pwm_running;
    uint16_t duty[4];
    bool diagnostic_sample;
};

// Fixed, naturally aligned little-endian wire format. No float formatting,
// heap allocation, or network calls when recording a flight sample.
struct Record {
    uint32_t magic, sample_ms, sequence, imu_us, attitude_us, mag_us;
    uint32_t interval_us, peak_us, late_count, base_tx_us, diag_tx_us;
    uint32_t overwritten, rx_age_ms, capture_us;
    int32_t altitude_cm;
    float attitude[3], gyro[3], accel[3], mag[3];
    float angle_sp[2], rate_sp[3], pid_out[3], pid_p[3], pid_i[3], pid_d[3];
    float offsets[2], limits[2];
    int16_t vario, throttle, rx[3], motor_mix[4];
    uint16_t duty[4];
    uint8_t mode, linked, arm_block;
    int8_t rssi;
    uint8_t mag_enabled, pwm_running, frame, reserved;
    uint8_t config[10]; // angle P, then roll/pitch/yaw P/I/D display values
    char firmware[16];
};
static_assert(sizeof(float) == 4 && sizeof(Record) == 252, "diagnostic wire layout changed");
static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "little-endian target required");

size_t formatBasic(char* buffer, size_t capacity, const Snapshot& snapshot);
void capture(Record& record, const Snapshot& snapshot, uint32_t overwritten,
             uint32_t previous_diag_tx_us);

} // namespace FlightTelemetry
