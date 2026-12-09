#include "tx_telem.h"
#include "../core/fc_state.h"
#include "../hal/motor_pwm.h"
#include "../control/cascade.h"
#include "../telemetry/flight_frame.h"
#include <ESP8266WiFi.h>

TxTelem g_tx_telem;
extern MotorPwm g_motor;
extern Cascade g_pid;

void TxTelem::begin(uint16_t remotePort) {
    _remotePort = remotePort;
    // 不预先 begin() 本地端口, 发送时隐式分配 (和 TxStatus 一致)
}

void TxTelem::tick() {
    if (WiFi.status() != WL_CONNECTED) return;

    // 采用子网广播 (192.168.4.255): 遥控器与电脑地面站可同时监听 8266 端口收包
    IPAddress target = WiFi.broadcastIP();
    if (target == IPAddress(0, 0, 0, 0)) {
        target = WiFi.gatewayIP();
    }
    if (target == IPAddress(0, 0, 0, 0)) return;

    const uint32_t start_us = micros();
    // 两个端口使用同一不可变快照; 不在 500Hz 控制任务中格式化/发送 UDP.
    const bool capture_due = (_sequence % 2 == 0); // 10Hz basic, 5Hz diagnostics
    FlightTelemetry::Snapshot snapshot = {
        g_fc, g_params, millis(), _sequence++, _previousTxUs,
        WiFi.RSSI(), g_motor.isPwmRunning(),
        {g_motor.duty(0), g_motor.duty(1), g_motor.duty(2), g_motor.duty(3)}, capture_due
    };
    if (capture_due) {
        const uint32_t capture_start = micros();
        for (uint8_t axis = 0; axis < 3; ++axis) {
            const auto& pid = g_pid.rateAxis(axis);
            snapshot.fc.pid_p[axis] = pid.getProportional();
            snapshot.fc.pid_i[axis] = pid.getIntegral();
            snapshot.fc.pid_d[axis] = pid.getDerivative();
            snapshot.fc.pid_out[axis] = pid.getOutput();
        }
        if (_count == FlightTelemetry::RECORD_CAPACITY) {
            _head = (_head + 1) % FlightTelemetry::RECORD_CAPACITY;
            --_count;
            ++_overwritten;
        }
        auto& record = _records[(_head + _count) % FlightTelemetry::RECORD_CAPACITY];
        FlightTelemetry::capture(record, snapshot, _overwritten, _previousDiagTxUs);
        ++_count;
        record.capture_us = micros() - capture_start;
        g_fc.loop_peak_us = 0; // peak covers the entire 5Hz diagnostic window
    }
    char buf[FlightTelemetry::BASIC_CAPACITY];
    const size_t len = FlightTelemetry::formatBasic(buf, sizeof(buf), snapshot);
    if (len && _udp.beginPacket(target, _remotePort)) {
        _udp.write((const uint8_t*)buf, len);
        _udp.endPacket();
    }
    _previousTxUs = micros() - start_us;
}

void TxTelem::drainDiagnostics() {
    // This guard precedes all WiFi work: no additional diagnostic networking
    // while motors can run. At most one 252-byte packet per 50ms after disarm.
    if (g_fc.mode != FlightMode::DISARMED || !_count) return;
    const uint32_t now = millis();
    if (now - _lastDrainMs < 50) return;
    _lastDrainMs = now;
    if (WiFi.status() != WL_CONNECTED) return;
    IPAddress target = WiFi.broadcastIP();
    if (target == IPAddress(0, 0, 0, 0)) target = WiFi.gatewayIP();
    if (target == IPAddress(0, 0, 0, 0)) return;
    const uint32_t start = micros();
    bool sent = false;
    if (_udp.beginPacket(target, FlightTelemetry::DIAGNOSTIC_PORT)) {
        const size_t written = _udp.write((const uint8_t*)&_records[_head], sizeof(_records[0]));
        sent = _udp.endPacket() && written == sizeof(_records[0]);
    }
    _previousDiagTxUs = micros() - start;
    if (sent) {
        _head = (_head + 1) % FlightTelemetry::RECORD_CAPACITY;
        --_count;
    }
}
