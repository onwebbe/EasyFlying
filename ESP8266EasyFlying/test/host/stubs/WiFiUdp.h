#pragma once
#include <cstdint>
#include <cstring>
#include <vector>

struct IPAddress {
    uint8_t octets[4];
    IPAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d) : octets{a, b, c, d} {}
    bool operator==(const IPAddress& other) const {
        return memcmp(octets, other.octets, sizeof(octets)) == 0;
    }
};

namespace TestUdp {
struct Packet { uint16_t port; std::vector<uint8_t> bytes; };
inline std::vector<Packet> packets;
inline bool succeed = true;
}

class WiFiUDP {
public:
    int beginPacket(IPAddress, uint16_t port) {
        _packet.port = port;
        _packet.bytes.clear();
        return 1;
    }
    size_t write(const uint8_t* bytes, size_t length) {
        _packet.bytes.insert(_packet.bytes.end(), bytes, bytes + length);
        return length;
    }
    int endPacket() {
        if (!TestUdp::succeed) return 0;
        TestUdp::packets.push_back(_packet);
        return 1;
    }
private:
    TestUdp::Packet _packet;
};
