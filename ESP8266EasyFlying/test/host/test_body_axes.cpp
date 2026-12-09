#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <EEPROM.h>
#include <MPU6050.h>
#include "config/params.h"
#include "control/cascade.h"
#include "estimation/attitude.h"
#include "estimation/mahony_ahrs.h"
#include "hal/storage.h"
#include "mixer/mixer.h"
#include "rx/rx_mapping.h"
#include "sensors/imu_mpu6050.h"

// X forward, Y left, Z up. Upward rotor thrust gives torque r x F.
// Positions M1..M4: front-right, front-left, rear-left, rear-right.
static float torque(const float motors[4], unsigned axis) {
    const float x[4] = {1, 1, -1, -1};
    const float y[4] = {-1, 1, 1, -1};
    const float reaction[4] = {-1, 1, -1, 1}; // CCW, CW, CCW, CW rotors
    float result = 0;
    for (unsigned motor = 0; motor < 4; ++motor) {
        result += motors[motor] * (axis == 0 ? y[motor]
                                   : axis == 1 ? -x[motor] : reaction[motor]);
    }
    return result;
}

static void checkTilt(unsigned axis, float direction) {
    ImuMpu6050 imu;
    assert(imu.begin());
    assert(imu.type() == ImuMpu6050::Type::MPU6050);
    MahonyAHRS ahrs;
    ahrs.setGains(5.0f, 0.01f);
    float roll = 0, pitch = 0, yaw = 0;
    // Rotate 20 degrees in 0.2s, then hold for 1s. Sensor-register input
    // exercises the real driver mapping, not a duplicate conversion.
    for (unsigned step = 1; step <= 600; ++step) {
        const float degrees = direction * (step <= 100 ? step * 0.2f : 20.0f);
        const float radians = degrees * 0.0174532925f;
        for (auto& value : TestImu::raw) value = 0;
        TestImu::raw[axis == 0 ? 1 : 0] = (int16_t)std::lround(
            (axis == 0 ? 1 : -1) * std::sin(radians) * 4096);
        TestImu::raw[2] = (int16_t)std::lround(std::cos(radians) * 4096);
        TestImu::raw[3 + axis] = step <= 100 ? (int16_t)(direction * 1640) : 0;
        float gyro[3], accel[3], q[4];
        imu.read(gyro, accel);
        ahrs.updateIMU(gyro[0], gyro[1], gyro[2],
                       accel[0], accel[1], accel[2], 0.002f);
        ahrs.getQuat(q);
        Attitude::quatToEuler(q, roll, pitch, yaw);
        if (step == 100 || step == 600) {
            const float measured = axis == 0 ? roll : pitch;
            assert(std::fabs(measured - direction * 20) < 0.3f);
        }
    }

    // Neutral sticks must restore the held tilt: physical torque opposes it.
    Cascade control;
    control.begin();
    Params::applyToCascade(control);
    const float angleSp[2] = {0, 0};
    const float measured[2] = {roll, pitch};
    const float gyro[3] = {0, 0, 0};
    float rateSp[3] = {0, 0, 0}, output[3], motors[4];
    control.updateAngle(angleSp, measured, rateSp, 0.01f);
    control.updateRate(rateSp, gyro, output, 0.002f);
    Mixer::mix(0.5f, output[0], output[1], output[2], motors);
    assert(torque(motors, axis) * direction < 0);
}

static void checkRateDamping() {
    for (unsigned axis = 0; axis < 3; ++axis) {
        for (float direction : {-1.0f, 1.0f}) {
            Cascade control;
            control.begin();
            Params::applyToCascade(control);
            const float rateSp[3] = {0, 0, 0};
            float gyro[3] = {0, 0, 0}, output[3], motors[4];
            gyro[axis] = direction * 30;
            control.updateRate(rateSp, gyro, output, 0.002f);
            Mixer::mix(0.5f, output[0], output[1], output[2], motors);
            assert(torque(motors, axis) * gyro[axis] < 0);
        }
    }
}

static void checkRxDirections() {
    RxState rx;
    rx.roll = 100; rx.pitch = 100; rx.yaw = 100;
    rx.throttle_pct = 500;
    float angleSp[2], yawRate, throttle;
    RxMapping::map(rx, angleSp, yawRate, throttle);
    assert(std::fabs(angleSp[0] - 30) < 0.001f); // stick right -> right bank
    assert(std::fabs(angleSp[1] - 30) < 0.001f); // stick forward -> nose down
    assert(std::fabs(yawRate + 180) < 0.001f);   // stick right -> clockwise
    assert(std::fabs(throttle - 0.5f) < 0.001f);
}

static void checkMigration() {
    PersistBlock legacy{};
    legacy.magic = 0x8266;
    legacy.version = 6;
    legacy.pid[0][0] = 41; // preserve user tuning, not just defaults
    legacy.pid[7][0] = 19;
    legacy.rc_tuning[0] = 90;
    legacy.attitude_offset_roll_deg = 2.0f;
    legacy.attitude_offset_pitch_deg = -3.0f;
    legacy.crc = Storage::crc16((const uint8_t*)&legacy, offsetof(PersistBlock, crc));
    EEPROM.put(0, legacy);
    Storage storage;
    storage.begin();
    assert(storage.loadedFromEeprom());
    assert(std::memcmp(g_params.pid, legacy.pid, sizeof(legacy.pid)) == 0);
    assert(std::memcmp(g_params.rc_tuning, legacy.rc_tuning, sizeof(legacy.rc_tuning)) == 0);
    assert(g_params.attitude_offset_roll_deg == 2.0f);
    assert(g_params.attitude_offset_pitch_deg == 3.0f);
    PersistBlock saved;
    EEPROM.get(0, saved);
    assert(saved.version == 7);
    const unsigned commits = EEPROM.commits;
    Storage reboot;
    reboot.begin();
    assert(reboot.loadedFromEeprom());
    assert(g_params.attitude_offset_pitch_deg == 3.0f); // do not invert twice
    assert(EEPROM.commits == commits);

    // Older V3..V5 retain their existing reset-to-default PID policy,
    // but their old pitch calibration must also change sign exactly once.
    for (uint8_t version = 3; version <= 5; ++version) {
        legacy.version = version;
        legacy.crc = Storage::crc16((const uint8_t*)&legacy, offsetof(PersistBlock, crc));
        EEPROM.put(0, legacy);
        Storage upgrade;
        upgrade.begin();
        assert(upgrade.loadedFromEeprom());
        assert(g_params.pid[0][0] == 38);
        assert(g_params.attitude_offset_roll_deg == 2.0f);
        assert(g_params.attitude_offset_pitch_deg == 3.0f);
    }
}

int main() {
    Params::loadDefaults();
    for (unsigned axis = 0; axis < 2; ++axis) {
        checkTilt(axis, 1);
        checkTilt(axis, -1);
    }
    checkRateDamping();
    checkRxDirections();
    checkMigration();
    std::puts("PASS: IMU tilt/hold, restoring torque, rate damping, RX, EEPROM migration");
}
