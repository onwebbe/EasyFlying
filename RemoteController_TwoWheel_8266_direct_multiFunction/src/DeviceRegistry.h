#ifndef DEVICE_REGISTRY_H
#define DEVICE_REGISTRY_H

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <WiFiUdp.h>
#include <IPAddress.h>
#include "Settings.h"

struct DeviceEntry {
    bool      active;
    uint8_t   id;
    char      name[17];
    char      role[12];
    IPAddress ip;
    uint16_t  port;
    char      caps[4][13];
    uint8_t   capCount;
    uint32_t  lastSeen;
    bool      autoRegistered;
};

class DeviceRegistry {
public:
    DeviceRegistry();

    void begin();
    void update();

    int8_t autoRegister(const char* name, const char* role, IPAddress ip, uint16_t port);
    void touchByIP(IPAddress ip);

    const DeviceEntry* getDevices() const { return _devices; }
    uint8_t getActiveCount() const;
    const DeviceEntry* findByRole(const char* role) const;
    const DeviceEntry* findById(uint8_t id) const;

private:
    DeviceEntry _devices[8];
    uint8_t _nextId;
    WiFiUDP _udp;
    uint32_t _lastTimeoutCheck;

    int8_t _findSlot();
    int8_t _findByIP(IPAddress ip);
    int8_t _registerDevice(const char* name, const char* role, IPAddress ip, uint16_t port,
                           const char* caps[], uint8_t capCount, bool autoReg);
    void _handlePacket(const char* buf, int len, IPAddress remoteIP, uint16_t remotePort);
    void _handleReg(const char* buf, IPAddress remoteIP, uint16_t remotePort);
    void _handleHeartbeat(const char* buf);
    void _handleQuery(const char* buf, IPAddress remoteIP, uint16_t remotePort);
    void _handleDereg(const char* buf);
    void _sendRegAck(IPAddress ip, uint16_t port, uint16_t seq, uint8_t assignedId);
    void _sendRegError(IPAddress ip, uint16_t port, uint16_t seq, const char* reason);
    void _sendQueryResponse(IPAddress ip, uint16_t port, uint16_t seq, const char* role);
    void _broadcastEvent(const char* event, const DeviceEntry& dev);
    void _checkTimeouts();
};

#endif // DEVICE_REGISTRY_H
