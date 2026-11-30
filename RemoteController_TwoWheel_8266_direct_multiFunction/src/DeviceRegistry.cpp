#include "DeviceRegistry.h"
#include <ArduinoJson.h>

DeviceRegistry::DeviceRegistry()
    : _nextId(1), _lastTimeoutCheck(0) {
    memset(_devices, 0, sizeof(_devices));
}

void DeviceRegistry::begin() {
    _udp.begin(Settings::UDP_REGISTRY_PORT);
    Serial.printf("[Registry] Listening on port %d\n", Settings::UDP_REGISTRY_PORT);
}

void DeviceRegistry::update() {
    int packetSize = _udp.parsePacket();
    if (packetSize > 0) {
        char buf[384];
        int len = _udp.read(buf, sizeof(buf) - 1);
        if (len > 0) {
            buf[len] = '\0';
            _handlePacket(buf, len, _udp.remoteIP(), _udp.remotePort());
        }
    }

    uint32_t now = millis();
    if (now - _lastTimeoutCheck >= 1000) {
        _lastTimeoutCheck = now;
        _checkTimeouts();
    }
}

int8_t DeviceRegistry::autoRegister(const char* name, const char* role, IPAddress ip, uint16_t port) {
    int8_t existing = _findByIP(ip);
    if (existing >= 0) {
        _devices[existing].lastSeen = millis();
        return _devices[existing].id;
    }
    return _registerDevice(name, role, ip, port, nullptr, 0, true);
}

void DeviceRegistry::touchByIP(IPAddress ip) {
    int8_t idx = _findByIP(ip);
    if (idx >= 0) {
        _devices[idx].lastSeen = millis();
    }
}

uint8_t DeviceRegistry::getActiveCount() const {
    uint8_t count = 0;
    for (uint8_t i = 0; i < 8; i++) {
        if (_devices[i].active) count++;
    }
    return count;
}

const DeviceEntry* DeviceRegistry::findByRole(const char* role) const {
    for (uint8_t i = 0; i < 8; i++) {
        if (_devices[i].active && strcmp(_devices[i].role, role) == 0) {
            return &_devices[i];
        }
    }
    return nullptr;
}

const DeviceEntry* DeviceRegistry::findById(uint8_t id) const {
    for (uint8_t i = 0; i < 8; i++) {
        if (_devices[i].active && _devices[i].id == id) {
            return &_devices[i];
        }
    }
    return nullptr;
}

int8_t DeviceRegistry::_findSlot() {
    for (uint8_t i = 0; i < 8; i++) {
        if (!_devices[i].active) return i;
    }
    return -1;
}

int8_t DeviceRegistry::_findByIP(IPAddress ip) {
    for (uint8_t i = 0; i < 8; i++) {
        if (_devices[i].active && _devices[i].ip == ip) return i;
    }
    return -1;
}

int8_t DeviceRegistry::_registerDevice(const char* name, const char* role, IPAddress ip, uint16_t port,
                                       const char* caps[], uint8_t capCount, bool autoReg) {
    int8_t slot = _findSlot();
    if (slot < 0) return -1;

    DeviceEntry& dev = _devices[slot];
    dev.active = true;
    dev.id = _nextId++;
    strncpy(dev.name, name, 16);
    dev.name[16] = '\0';
    strncpy(dev.role, role, 11);
    dev.role[11] = '\0';
    dev.ip = ip;
    dev.port = port;
    dev.capCount = (capCount > 4) ? 4 : capCount;
    for (uint8_t i = 0; i < dev.capCount; i++) {
        strncpy(dev.caps[i], caps[i], 12);
        dev.caps[i][12] = '\0';
    }
    dev.lastSeen = millis();
    dev.autoRegistered = autoReg;

    Serial.printf("[Registry] Device registered: id=%d name=%s role=%s ip=%s port=%d auto=%d\n",
                  dev.id, dev.name, dev.role, ip.toString().c_str(), port, autoReg);
    // Only broadcast for explicitly registered devices (not auto-registered from UDP rx context,
    // which can crash ESP8266 lwIP when sending a UDP packet inside another UDP receive callback)
    if (!autoReg) {
        _broadcastEvent("joined", dev);
    }
    return dev.id;
}

void DeviceRegistry::_handlePacket(const char* buf, int len, IPAddress remoteIP, uint16_t remotePort) {
    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, buf);
    if (err) {
        Serial.printf("[Registry] JSON parse error: %s\n", err.c_str());
        return;
    }

    const char* type = doc["type"];
    if (!type) return;

    if (strcmp(type, "reg") == 0) {
        _handleReg(buf, remoteIP, remotePort);
    } else if (strcmp(type, "hb") == 0) {
        _handleHeartbeat(buf);
    } else if (strcmp(type, "query") == 0) {
        _handleQuery(buf, remoteIP, remotePort);
    } else if (strcmp(type, "dereg") == 0) {
        _handleDereg(buf);
    }
}

void DeviceRegistry::_handleReg(const char* buf, IPAddress remoteIP, uint16_t remotePort) {
    JsonDocument doc;
    deserializeJson(doc, buf);

    uint16_t seq = doc["seq"] | 0;
    JsonObject data = doc["data"];
    if (data.isNull()) {
        _sendRegError(remoteIP, remotePort, seq, "missing_data");
        return;
    }

    const char* name = data["name"] | "unnamed";
    const char* role = data["role"] | "unknown";
    uint16_t port = data["port"] | 0;

    int8_t existing = _findByIP(remoteIP);
    if (existing >= 0) {
        DeviceEntry& dev = _devices[existing];
        strncpy(dev.name, name, 16);
        dev.name[16] = '\0';
        strncpy(dev.role, role, 11);
        dev.role[11] = '\0';
        dev.port = port;
        dev.lastSeen = millis();
        dev.autoRegistered = false;

        JsonArray capsArr = data["caps"];
        dev.capCount = 0;
        if (!capsArr.isNull()) {
            for (JsonVariant cap : capsArr) {
                if (dev.capCount >= 4) break;
                strncpy(dev.caps[dev.capCount], cap.as<const char*>(), 12);
                dev.caps[dev.capCount][12] = '\0';
                dev.capCount++;
            }
        }

        Serial.printf("[Registry] Device re-registered: id=%d name=%s role=%s\n", dev.id, dev.name, dev.role);
        _sendRegAck(remoteIP, remotePort, seq, dev.id);
        return;
    }

    const char* capsArray[4] = {};
    uint8_t capCount = 0;
    JsonArray capsArr = data["caps"];
    if (!capsArr.isNull()) {
        for (JsonVariant cap : capsArr) {
            if (capCount >= 4) break;
            capsArray[capCount] = cap.as<const char*>();
            capCount++;
        }
    }

    int8_t id = _registerDevice(name, role, remoteIP, port, capsArray, capCount, false);
    if (id < 0) {
        _sendRegError(remoteIP, remotePort, seq, "registry_full");
        return;
    }

    _sendRegAck(remoteIP, remotePort, seq, (uint8_t)id);
}

void DeviceRegistry::_handleHeartbeat(const char* buf) {
    JsonDocument doc;
    deserializeJson(doc, buf);

    uint8_t id = doc["data"]["id"] | 0;
    if (id == 0) return;

    const DeviceEntry* dev = findById(id);
    if (dev) {
        const_cast<DeviceEntry*>(dev)->lastSeen = millis();
    }
}

void DeviceRegistry::_handleQuery(const char* buf, IPAddress remoteIP, uint16_t remotePort) {
    JsonDocument doc;
    deserializeJson(doc, buf);

    uint16_t seq = doc["seq"] | 0;
    const char* role = doc["data"]["role"] | (const char*)nullptr;

    if (role) {
        _sendQueryResponse(remoteIP, remotePort, seq, role);
    }
}

void DeviceRegistry::_handleDereg(const char* buf) {
    JsonDocument doc;
    deserializeJson(doc, buf);

    uint8_t id = doc["data"]["id"] | 0;
    if (id == 0) return;

    for (uint8_t i = 0; i < 8; i++) {
        if (_devices[i].active && _devices[i].id == id) {
            Serial.printf("[Registry] Device deregistered: id=%d name=%s\n", _devices[i].id, _devices[i].name);
            _broadcastEvent("left", _devices[i]);
            memset(&_devices[i], 0, sizeof(DeviceEntry));
            break;
        }
    }
}

void DeviceRegistry::_sendRegAck(IPAddress ip, uint16_t port, uint16_t seq, uint8_t assignedId) {
    char buf[128];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"reg-ack\",\"seq\":%u,\"data\":{\"status\":\"ok\",\"id\":%u,\"hb_interval\":%lu}}",
             seq, assignedId, (unsigned long)Settings::DEVICE_HEARTBEAT_INTERVAL);

    _udp.beginPacket(ip, Settings::UDP_REGISTRY_PORT);
    _udp.write(buf);
    _udp.endPacket();
    Serial.printf("[Registry] Sent reg-ack to %s id=%d\n", ip.toString().c_str(), assignedId);
}

void DeviceRegistry::_sendRegError(IPAddress ip, uint16_t port, uint16_t seq, const char* reason) {
    char buf[128];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"reg-ack\",\"seq\":%u,\"data\":{\"status\":\"error\",\"reason\":\"%s\"}}",
             seq, reason);

    _udp.beginPacket(ip, Settings::UDP_REGISTRY_PORT);
    _udp.write(buf);
    _udp.endPacket();
    Serial.printf("[Registry] Sent reg-error to %s: %s\n", ip.toString().c_str(), reason);
}

void DeviceRegistry::_sendQueryResponse(IPAddress ip, uint16_t port, uint16_t seq, const char* role) {
    char buf[512];
    int offset = 0;

    if (strcmp(role, "*") == 0) {
        offset += snprintf(buf + offset, sizeof(buf) - offset,
                           "{\"type\":\"query-resp\",\"seq\":%u,\"data\":{\"found\":true,\"devices\":[", seq);
        bool first = true;
        for (uint8_t i = 0; i < 8; i++) {
            if (!_devices[i].active) continue;
            if (!first) offset += snprintf(buf + offset, sizeof(buf) - offset, ",");
            offset += snprintf(buf + offset, sizeof(buf) - offset,
                               "{\"id\":%u,\"name\":\"%s\",\"role\":\"%s\",\"ip\":\"%s\",\"port\":%u}",
                               _devices[i].id, _devices[i].name, _devices[i].role,
                               _devices[i].ip.toString().c_str(), _devices[i].port);
            first = false;
        }
        offset += snprintf(buf + offset, sizeof(buf) - offset, "]}}");
    } else {
        bool found = false;
        offset += snprintf(buf + offset, sizeof(buf) - offset,
                           "{\"type\":\"query-resp\",\"seq\":%u,\"data\":{", seq);

        char devsBuf[256] = "";
        int devsOffset = 0;
        bool first = true;
        for (uint8_t i = 0; i < 8; i++) {
            if (!_devices[i].active) continue;
            if (strcmp(_devices[i].role, role) != 0) continue;
            found = true;
            if (!first) devsOffset += snprintf(devsBuf + devsOffset, sizeof(devsBuf) - devsOffset, ",");
            devsOffset += snprintf(devsBuf + devsOffset, sizeof(devsBuf) - devsOffset,
                                   "{\"id\":%u,\"name\":\"%s\",\"role\":\"%s\",\"ip\":\"%s\",\"port\":%u}",
                                   _devices[i].id, _devices[i].name, _devices[i].role,
                                   _devices[i].ip.toString().c_str(), _devices[i].port);
            first = false;
        }

        if (found) {
            offset += snprintf(buf + offset, sizeof(buf) - offset,
                               "\"found\":true,\"devices\":[%s]}}", devsBuf);
        } else {
            offset += snprintf(buf + offset, sizeof(buf) - offset,
                               "\"found\":false,\"role\":\"%s\"}}", role);
        }
    }

    _udp.beginPacket(ip, Settings::UDP_REGISTRY_PORT);
    _udp.write(buf);
    _udp.endPacket();
}

void DeviceRegistry::_broadcastEvent(const char* event, const DeviceEntry& dev) {
    char buf[192];
    snprintf(buf, sizeof(buf),
             "{\"type\":\"reg-event\",\"data\":{\"event\":\"%s\",\"id\":%u,\"name\":\"%s\",\"role\":\"%s\",\"ip\":\"%s\",\"port\":%u}}",
             event, dev.id, dev.name, dev.role, dev.ip.toString().c_str(), dev.port);

    IPAddress broadcast(192, 168, 1, 255);
    _udp.beginPacket(broadcast, Settings::UDP_REGISTRY_PORT);
    _udp.write(buf);
    _udp.endPacket();
}

void DeviceRegistry::_checkTimeouts() {
    uint32_t now = millis();
    for (uint8_t i = 0; i < 8; i++) {
        if (!_devices[i].active) continue;
        if (now - _devices[i].lastSeen > Settings::DEVICE_TIMEOUT) {
            Serial.printf("[Registry] Device timeout: id=%d name=%s role=%s\n",
                          _devices[i].id, _devices[i].name, _devices[i].role);
            _broadcastEvent("left", _devices[i]);
            memset(&_devices[i], 0, sizeof(DeviceEntry));
        }
    }
}
