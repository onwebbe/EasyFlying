#include <cassert>
#include <cstdio>
#include <cstring>
#include "control/pid.h"
#include "hal/motor_pwm.h"
#include "telemetry/flight_frame.h"
#include "control/cascade.h"
#include "wifi/tx_telem.h"

FcState g_fc;
RuntimeParams g_params;
MotorPwm g_motor;
Cascade g_pid;

static void checkFlightBuffer() {
    TxTelem telemetry;
    telemetry.begin(8266);
    g_fc.mode = FlightMode::ARMED;
    TestUdp::packets.clear();
    // 14 seconds of flight: 70 samples, newest 64 fit the ring.
    for (unsigned i = 0; i < 140; ++i) {
        testNowUs += 100000;
        telemetry.tick();
        telemetry.drainDiagnostics();
    }
    assert(TestUdp::packets.size() == 140);
    for (const auto& packet : TestUdp::packets) {
        assert(packet.port == 8266 && packet.bytes.size() < 240);
    }
    for (const auto mode : {FlightMode::ARMING, FlightMode::FAILSAFE}) {
        g_fc.mode = mode;
        testNowUs += 50000;
        telemetry.drainDiagnostics();
        assert(TestUdp::packets.size() == 140);
    }
    g_fc.mode = FlightMode::DISARMED;
    TestUdp::packets.clear();
    TestUdp::succeed = false;
    testNowUs += 50000;
    telemetry.drainDiagnostics(); // failed send must not consume the record
    TestUdp::succeed = true;
    for (unsigned i = 0; i < 64; ++i) {
        testNowUs += 50000;
        telemetry.drainDiagnostics();
        telemetry.drainDiagnostics(); // rate limit prevents a second send
    }
    assert(TestUdp::packets.size() == 64);
    for (unsigned i = 0; i < 64; ++i) {
        const auto& packet = TestUdp::packets[i];
        assert(packet.port == 8268 && packet.bytes.size() == 252);
        FlightTelemetry::Record record;
        memcpy(&record, packet.bytes.data(), sizeof(record));
        assert(record.sequence == 12 + i * 2);
        assert(record.mode == (uint8_t)FlightMode::ARMED); // original sample state
        if (i == 63) assert(record.overwritten == 6);
    }
}

static void checkPidTerms() {
    Pid pid;
    pid.setGains(0.1f, 0.2f, 0.01f);
    pid.setLimits(0.12f, 0.35f);
    const float first = pid.update(2, 0, 0.01f);
    assert(fabsf(first - 0.204f) < 0.00001f);
    assert(fabsf(first - pid.getProportional() - pid.getIntegral()
                 - pid.getDerivative()) < 0.00001f);
    const float clipped = pid.update(2, 1, 0.01f);
    assert(fabsf(clipped + 0.35f) < 0.00001f);
    assert(fabsf(pid.getProportional() - 0.1f) < 0.00001f);
    assert(fabsf(pid.getIntegral() - 0.006f) < 0.00001f);
    assert(fabsf(pid.getDerivative() + 1.0f) < 0.00001f);
    pid.reset();
    assert(pid.getProportional() == 0 && pid.getIntegral() == 0
           && pid.getDerivative() == 0);
}

static void checkMotorDuty() {
    MotorPwm motor;
    motor.begin();
    motor.startPwm();
    const float values[4] = {0, 0.25f, 0.5f, 1};
    const uint16_t expected[4] = {205, 409, 614, 1023};
    motor.write(values);
    for (uint8_t i = 0; i < 4; ++i) {
        assert(motor.duty(i) == expected[i]);
        assert(motor.duty(i) == testPinDuty[12 + i]);
    }
    motor.allOff();
    for (uint8_t i = 0; i < 4; ++i) assert(motor.duty(i) == 0);
    motor.write(values);
    motor.stopPwm();
    motor.write(values); // stopped PWM must not report a phantom command
    assert(!motor.isPwmRunning());
    for (uint8_t i = 0; i < 4; ++i) {
        assert(motor.duty(i) == 0 && testPinDuty[12 + i] == 0);
    }
}

static void emitRecord(const FlightTelemetry::Snapshot& snapshot) {
    FlightTelemetry::Record record;
    FlightTelemetry::capture(record, snapshot, 3, 250);
    const auto* bytes = (const uint8_t*)&record;
    std::printf("EFD2:");
    for (size_t i = 0; i < sizeof(record); ++i) std::printf("%02x", bytes[i]);
    std::puts("");
}

int main() {
    checkPidTerms();
    checkMotorDuty();
    checkFlightBuffer();
    FlightTelemetry::Snapshot s{};
    s.sequence = 42;
    s.sample_ms = 10000;
    s.fc.mode = FlightMode::ARMED;
    s.fc.rx.throttle_pct = 515;
    s.fc.rx.last_rx_ms = 9980;
    s.fc.att.roll_deg = 3;
    s.fc.att.pitch_deg = 7;
    s.fc.att.yaw_deg = 130;
    s.fc.att.gyro_dps[2] = 42.3f;
    s.fc.att.accel_g[1] = -0.12f;
    s.fc.att.accel_g[2] = 0.98f;
    s.fc.att.mag_body[2] = -890;
    s.fc.pid_i[2] = -0.12f;
    s.fc.pid_out[2] = -0.35f;
    s.fc.motor_pwm[0] = 1000;
    s.fc.motor_pwm[1] = 1500;
    s.fc.motor_pwm[2] = 2000;
    s.fc.motor_pwm[3] = 1250;
    s.duty[0] = 205;
    s.duty[1] = 614;
    s.duty[2] = 1023;
    s.duty[3] = 409;
    s.params.pid[7][0] = 18;
    s.params.attitude_offset_pitch_deg = -1.23f;
    s.diagnostic_sample = true;
    char buffer[FlightTelemetry::BASIC_CAPACITY];
    size_t len = FlightTelemetry::formatBasic(buffer, sizeof(buffer), s);
    assert(len > 0 && len < 240 && len == strlen(buffer));
    std::puts(buffer);
    emitRecord(s);
    assert(FlightTelemetry::formatBasic(buffer, len, s) == 0);
    assert(buffer[0] == '\0');
    assert(FlightTelemetry::formatBasic(buffer, len + 1, s) == len);
    char canary = 'x';
    assert(FlightTelemetry::formatBasic(&canary, 0, s) == 0);
    assert(canary == 'x');

    // Large but bounded source values, including timestamp wrap boundaries.
    s.sequence = s.sample_ms = UINT32_MAX;
    s.fc.baro.altitude_cm = INT32_MIN;
    s.fc.baro.vario_cm_s = INT16_MIN;
    s.fc.att.roll_deg = -180;
    s.fc.att.pitch_deg = -90;
    s.fc.att.yaw_deg = 359.9f;
    s.rssi = -127;
    s.fc.rx.throttle_pct = 1000;
    s.fc.imu_sample_us = s.fc.attitude_sample_us = UINT32_MAX;
    s.fc.mag_sample_us = s.fc.loop_peak_us = UINT32_MAX;
    s.fc.loop_interval_us = s.fc.loop_late_count = UINT32_MAX;
    s.previous_tx_us = UINT32_MAX;
    for (unsigned axis = 0; axis < 3; ++axis) {
        s.fc.att.gyro_dps[axis] = -2048;
        s.fc.att.accel_g[axis] = -8;
        s.fc.att.mag_body[axis] = -32768;
        s.fc.pid_d[axis] = -1000;
        s.fc.setpoint_rate[axis] = -180;
    }
    assert(FlightTelemetry::formatBasic(buffer, sizeof(buffer), s) > 0);
    std::puts(buffer);
    emitRecord(s);

    // Firmware uses fast-math. Invalid floats must still produce valid JSON.
    const uint32_t nan_bits = 0x7fc12345u;
    memcpy(&s.fc.att.gyro_dps[0], &nan_bits, sizeof(nan_bits));
    memcpy(&s.fc.att.roll_deg, &nan_bits, sizeof(nan_bits));
    assert(FlightTelemetry::formatBasic(buffer, sizeof(buffer), s) == 0);
    emitRecord(s);
    std::fprintf(stderr, "PASS: PID terms, PWM, basic overflow and 252-byte binary records\n");
}
