#pragma once
#include <array>
#include <cstdint>
#include <cstring>

struct TestEeprom {
    std::array<uint8_t, 128> bytes{};
    unsigned commits = 0;
    void begin(unsigned) {}
    uint8_t read(unsigned offset) { return bytes.at(offset); }
    template<typename T> void get(unsigned offset, T& value) {
        std::memcpy(&value, bytes.data() + offset, sizeof(T));
    }
    template<typename T> void put(unsigned offset, const T& value) {
        std::memcpy(bytes.data() + offset, &value, sizeof(T));
    }
    void commit() { ++commits; }
};
inline TestEeprom EEPROM;
