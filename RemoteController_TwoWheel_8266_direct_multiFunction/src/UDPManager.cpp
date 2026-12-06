#include "UDPManager.h"
#include "DeviceRegistry.h"
#include <ArduinoJson.h>

UDPManager::UDPManager()
    : _carConnected(false),
      _carIP(0, 0, 0, 0),
      _lastStatusTime(0),
      _carLeftSpeed(0.0f),
      _carRightSpeed(0.0f),
      _carRSSI(0),
      _registry(nullptr),
      _rxLogCounter(0),
      _txLogCounter(0) {}

void UDPManager::begin() {
    _udp.begin(Settings::UDP_LOCAL_PORT);
    Serial.printf("[UDP] Listening on port %d\n", Settings::UDP_LOCAL_PORT);
}

void UDPManager::setRegistry(DeviceRegistry* registry) {
    _registry = registry;
}

void UDPManager::update() {
    // 即使这一轮马上收到恢复包, 也必须记住之前发生过超时.
    if (_carConnected && !isCarDataFresh()) _carLinkLost = true;
    // 有上限地清理积压包, 避免旧遥测逐帧刷新出虚假的在线状态.
    for (uint8_t i = 0; i < 8; i++) {
        int packetSize = _udp.parsePacket();
        if (packetSize <= 0) break;
        char buf[256];
        int len = _udp.read(buf, sizeof(buf) - 1);
        if (len > 0 && len == packetSize) {
            buf[len] = '\0';
            IPAddress remoteIP = _udp.remoteIP();
            _parseStatusPacket(buf, remoteIP);
        }
    }

    // ---------- 超时断线检测 ----------
    if (_carConnected) {
        if (millis() - _lastStatusTime > Settings::CAR_TIMEOUT) {
            _carConnected = false;
            _carIP = IPAddress(0, 0, 0, 0);
            Serial.println("[UDP] Car disconnected (timeout)");
        }
    }
}

void UDPManager::sendControl(int16_t leftSpeed, int16_t rightSpeed, int16_t throttleAlt,
                             int16_t roll, int16_t pitch, int16_t yaw,
                             bool btnA, bool btnB, bool btnC) {
    if (!_carConnected) return;

    char buf[256];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"control\",\"timestamp\":%lu,"
             "\"data\":{\"leftSpeed\":%d,\"rightSpeed\":%d,\"throttle\":%d,"
             "\"roll\":%d,\"pitch\":%d,\"yaw\":%d,"
             "\"btnA\":%s,\"btnB\":%s,\"btnC\":%s}}",
             (unsigned long)millis(), (int)leftSpeed, (int)rightSpeed, (int)throttleAlt,
             (int)roll, (int)pitch, (int)yaw,
             btnA ? "true" : "false", btnB ? "true" : "false",
             btnC ? "true" : "false");

    _udp.beginPacket(_carIP, Settings::UDP_REMOTE_PORT);
    _udp.write(buf);
    _udp.endPacket();

    _txLogCounter++;
    if (_txLogCounter >= 100) {
        _txLogCounter = 0;
        Serial.printf("[UDP] TX: L=%d R=%d T=%d R=%d P=%d Y=%d A=%d B=%d C=%d\n",
                      (int)leftSpeed, (int)rightSpeed, (int)throttleAlt,
                      (int)roll, (int)pitch, (int)yaw, (int)btnA, (int)btnB, (int)btnC);
    }
}

void UDPManager::sendPidConfig(uint8_t angleP, uint8_t rateP, uint8_t rateI, uint8_t rateD) {
    _pidAckReceived = false;
    _pidAckOk       = false;
    _pidAckArmed    = false;
    char buf[128];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"set_pid\",\"data\":{\"ap\":%u,\"rp\":%u,\"ri\":%u,\"rd\":%u}}",
             (unsigned)angleP, (unsigned)rateP, (unsigned)rateI, (unsigned)rateD);

    // 广播到 AP 子网 192.168.4.255:8267, 保证处于 SETTING 模式也能直接发送飞控
    _udp.beginPacket(IPAddress(192, 168, 4, 255), Settings::UDP_REMOTE_PORT);
    _udp.write(buf);
    _udp.endPacket();
    Serial.printf("[UDP] Sent PID to FC: AngleP=%u RateP=%u RateI=%u RateD=%u\n",
                  angleP, rateP, rateI, rateD);
}

void UDPManager::queryPidConfig() {
    char buf[64] = "{\"type\":\"get_pid\"}";
    _udp.beginPacket(IPAddress(192, 168, 4, 255), Settings::UDP_REMOTE_PORT);
    _udp.write(buf);
    _udp.endPacket();
    Serial.println("[UDP] Sent get_pid query to FC");
}

void UDPManager::clearCarData() {
    _carLinkLost    = true;
    _carConnected   = false;
    _carIP          = IPAddress(0, 0, 0, 0);
    _lastStatusTime = 0;
    _carLeftSpeed   = 0.0f;
    _carRightSpeed  = 0.0f;
    _carRSSI        = 0;
    _carUsesThrottle = false;
    _rxLogCounter   = 0;
    _txLogCounter   = 0;
    Serial.println("[UDP] Car data cleared (entered SETTING mode)");
}

void UDPManager::_parseStatusPacket(const char* buf, IPAddress remoteIP) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, buf);
    if (err) return;

    const char* type = doc["type"];
    if (!type) return;

    if (strcmp(type, "status") == 0) {
        // 只有当前小车的有效状态包才能延长安全计时器.
        JsonObject data = doc["data"];
        if (data.isNull() || !data["leftRPM"].is<float>() || !data["rightRPM"].is<float>()) return;
        if (_carConnected && remoteIP != _carIP) return;

        _carLeftSpeed  = data["leftRPM"].as<float>();
        _carRightSpeed = data["rightRPM"].as<float>();
        _carRSSI       = data["rssi"] | 0;
        // 仅舵机车需要把左手油门纳入停车保护, 两轮/飞控保持原字段映射.
        const char* drive = data["drive"] | "";
        _carUsesThrottle = (strcmp(drive, "servo") == 0);
        _lastStatusTime = millis();

        if (!_carConnected) {
            _carConnected = true;
            _carIP = remoteIP;
            Serial.printf("[UDP] Car connected: %s\n", remoteIP.toString().c_str());
            if (_registry) {
                _registry->autoRegister("chassis-auto", "chassis", remoteIP, Settings::UDP_REMOTE_PORT);
            }
        } else {
            if (_registry) {
                _registry->touchByIP(remoteIP);
            }
        }

        _rxLogCounter++;
        if (_rxLogCounter >= 100) {
            _rxLogCounter = 0;
            Serial.print("[UDP] RX Status: L=");
            Serial.print(_carLeftSpeed, 1);
            Serial.print(" R=");
            Serial.println(_carRightSpeed, 1);
        }
    }
    else if (strcmp(type, "fc_telem") == 0) {
        // ── 飞控遥测分支: 纯读, 绝不触发 car 注册 ──
        // 关键隔离: 不写 _carConnected / _carIP / _registry — 否则 sendControl()
        // 会把 control 包发给飞控而非小车
        JsonObject d = doc["data"];
        if (d.isNull()) return;

        _fcMode          = d["m"] | 0;
        _fcRoll          = d["r"] | 0.0f;
        _fcPitch         = d["p"] | 0.0f;
        _fcYaw           = d["y"] | 0.0f;
        _fcAltitudeCm    = d["a"] | 0;
        _fcVarioCms      = d["v"] | 0;
        _fcLink          = (d["l"] | 0) != 0;
        _fcArmBlock      = d["b"] | 0;
        _fcRssi          = (int8_t)(d["rs"] | 0);   // M13: 旧 FC 无 rs 字段 → 0, Page 5 识别后不画
        _lastFcTelemTime = millis();
    }
    else if (strcmp(type, "pid_ack") == 0) {
        // ── 飞控在线 PID 修改确认回复 ──
        JsonObject d = doc["data"];
        if (d.isNull()) return;
        int ok = d["ok"] | 0;
        _pidAckOk       = (ok != 0);
        _pidAckArmed    = ((d["arm"] | 0) != 0);
        _pidAckReceived = true;
        _ackAngleP = d["ap"] | 0;
        _ackRateP  = d["rp"] | 0;
        _ackRateI  = d["ri"] | 0;
        _ackRateD  = d["rd"] | 0;
        if (_pidAckOk) {
            _fcLiveAngleP  = _ackAngleP;
            _fcLiveRateP   = _ackRateP;
            _fcLiveRateI   = _ackRateI;
            _fcLiveRateD   = _ackRateD;
            _fcLiveArmed   = false;
            _fcPidSynced   = true;
            _lastFcPidTime = millis();
        }
        Serial.printf("[UDP] Received PID ACK from FC: ok=%d ap=%u rp=%u ri=%u rd=%u arm=%d\n",
                      ok, _ackAngleP, _ackRateP, _ackRateI, _ackRateD, (int)_pidAckArmed);
    }
    else if (strcmp(type, "pid_data") == 0) {
        // ── 飞控板载真实 PID 查询响应 ──
        JsonObject d = doc["data"];
        if (d.isNull()) return;
        _fcLiveAngleP  = d["ap"] | 0;
        _fcLiveRateP   = d["rp"] | 0;
        _fcLiveRateI   = d["ri"] | 0;
        _fcLiveRateD   = d["rd"] | 0;
        _fcLiveArmed   = ((d["arm"] | 0) != 0);
        _fcPidSynced   = true;
        _lastFcPidTime = millis();
        Serial.printf("[UDP] Received PID DATA from FC: ap=%u rp=%u ri=%u rd=%u arm=%d\n",
                      _fcLiveAngleP, _fcLiveRateP, _fcLiveRateI, _fcLiveRateD, (int)_fcLiveArmed);
    }
    // 其他 type 静默丢弃
}
