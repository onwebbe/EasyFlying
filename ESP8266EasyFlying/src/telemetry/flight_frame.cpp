#include "flight_frame.h"
#include "../config/fw_version.h"
#include "../config/default_params.h"
#include <cstdio>
#include <cstring>

namespace {
bool finiteValue(float value) {
    // Bit inspection also works with the firmware's -ffast-math option.
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    // A volatile integer load prevents LLVM/GCC from rewriting this into an
    // isfinite check and then eliminating it under finite-math assumptions.
    const volatile uint32_t raw_bits = bits;
    return (raw_bits & 0x7f800000u) != 0x7f800000u;
}
} // namespace

size_t FlightTelemetry::formatBasic(char* buffer, size_t capacity, const Snapshot& s) {
    const FcState& fc = s.fc;
    if (!finiteValue(fc.att.roll_deg) || !finiteValue(fc.att.pitch_deg)
        || !finiteValue(fc.att.yaw_deg)) {
        if (capacity) buffer[0] = '\0';
        return 0; // binary diagnostics still preserve invalid values
    }
    const int len = snprintf(buffer, capacity,
        "{\"type\":\"fc_telem\",\"data\":{"
        "\"m\":%u,\"r\":%.1f,\"p\":%.1f,\"y\":%.1f,"
        "\"a\":%ld,\"v\":%d,\"l\":%u,\"b\":%u,\"rs\":%d,\"th\":%d,"
        "\"ms\":%lu,\"seq\":%lu,\"dc\":%u}}",
        (unsigned)fc.mode, fc.att.roll_deg, fc.att.pitch_deg, fc.att.yaw_deg,
        (long)fc.baro.altitude_cm, (int)fc.baro.vario_cm_s,
        fc.rx.linked ? 1u : 0u, (unsigned)fc.arm_block, s.rssi,
        (int)fc.rx.throttle_pct, (unsigned long)s.sample_ms,
        (unsigned long)s.sequence, s.diagnostic_sample ? 1u : 0u);
    if (len <= 0 || (size_t)len >= capacity) {
        if (capacity) buffer[0] = '\0';
        return 0;
    }
    return (size_t)len;
}

void FlightTelemetry::capture(Record& r, const Snapshot& s, uint32_t overwritten,
                              uint32_t previous_diag_tx_us) {
    const FcState& fc = s.fc;
    r.magic = RECORD_MAGIC;
    r.sample_ms = s.sample_ms;
    r.sequence = s.sequence;
    r.imu_us = fc.imu_sample_us;
    r.attitude_us = fc.attitude_sample_us;
    r.mag_us = fc.mag_sample_us;
    r.interval_us = fc.loop_interval_us;
    r.peak_us = fc.loop_peak_us;
    r.late_count = fc.loop_late_count;
    r.base_tx_us = s.previous_tx_us;
    r.diag_tx_us = previous_diag_tx_us;
    r.overwritten = overwritten;
    r.rx_age_ms = s.sample_ms - fc.rx.last_rx_ms;
    r.capture_us = 0; // caller measures and fills the current capture duration
    r.altitude_cm = fc.baro.altitude_cm;
    r.attitude[0] = fc.att.roll_deg;
    r.attitude[1] = fc.att.pitch_deg;
    r.attitude[2] = fc.att.yaw_deg;
    memcpy(r.gyro, fc.att.gyro_dps, sizeof(r.gyro));
    memcpy(r.accel, fc.att.accel_g, sizeof(r.accel));
    memcpy(r.mag, fc.att.mag_body, sizeof(r.mag));
    memcpy(r.angle_sp, fc.setpoint_angle, sizeof(r.angle_sp));
    memcpy(r.rate_sp, fc.setpoint_rate, sizeof(r.rate_sp));
    memcpy(r.pid_out, fc.pid_out, sizeof(r.pid_out));
    memcpy(r.pid_p, fc.pid_p, sizeof(r.pid_p));
    memcpy(r.pid_i, fc.pid_i, sizeof(r.pid_i));
    memcpy(r.pid_d, fc.pid_d, sizeof(r.pid_d));
    r.offsets[0] = s.params.attitude_offset_roll_deg;
    r.offsets[1] = s.params.attitude_offset_pitch_deg;
    r.limits[0] = DefaultParams::RATE_I_LIMIT;
    r.limits[1] = DefaultParams::RATE_OUT_LIMIT;
    r.vario = fc.baro.vario_cm_s;
    r.throttle = fc.rx.throttle_pct;
    r.rx[0] = fc.rx.roll; r.rx[1] = fc.rx.pitch; r.rx[2] = fc.rx.yaw;
    memcpy(r.motor_mix, fc.motor_pwm, sizeof(r.motor_mix));
    memcpy(r.duty, s.duty, sizeof(r.duty));
    r.mode = (uint8_t)fc.mode;
    r.linked = fc.rx.linked;
    r.arm_block = fc.arm_block;
    r.rssi = (int8_t)s.rssi;
    r.mag_enabled = fc.att.mag_healthy;
    r.pwm_running = s.pwm_running;
#if defined(FRAME_PLANE)
    r.frame = 1;
#else
    r.frame = 0;
#endif
    r.reserved = 0;
    r.config[0] = s.params.pid[7][0];
    memcpy(r.config + 1, s.params.pid, 9);
    static_assert(sizeof(FW_VERSION) <= sizeof(r.firmware), "firmware string too long");
    memset(r.firmware, 0, sizeof(r.firmware));
    memcpy(r.firmware, FW_VERSION, sizeof(FW_VERSION));
}
