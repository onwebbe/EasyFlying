#ifndef MSP_SERIAL_H
#define MSP_SERIAL_H

#include <Arduino.h>

/**
 * MSP V1 帧格式:
 *   $  M  <    size  cmd   data...   crc
 *   24 4D 3C  <size> <cmd> <size B>  <xor(size, cmd, data...)>
 *
 * 方向:
 *   '<' 从 GCS 到 FC (请求)
 *   '>' 从 FC 到 GCS (回复)
 *   '!' 错误
 */
class MspSerial {
public:
    using HandlerFn = bool(*)(uint8_t cmd, const uint8_t* data, uint8_t size);

    void begin(unsigned long baud);  // 1s 延迟后才启 TX, 避开 esptool reset
    void setHandler(HandlerFn fn)    { _handler = fn; }
    void poll();                     // 100Hz 调, 内部拉干 Serial.available()

    // 由 handler 调用, 向 GCS 回复 data
    void reply(uint8_t cmd, const uint8_t* data, uint8_t size);
    void replyEmpty(uint8_t cmd) { reply(cmd, nullptr, 0); }
    void error(uint8_t cmd);

private:
    enum class State : uint8_t {
        IDLE, GOT_DOLLAR, GOT_M, GOT_DIR,
        GOT_SIZE, GOT_CMD, READ_DATA, CHECK_CRC
    };
    State    _state = State::IDLE;
    uint8_t  _size = 0, _cmd = 0, _crc = 0, _idx = 0;
    uint8_t  _buf[64];
    uint32_t _bootMs = 0;
    bool     _txReady = false;
    HandlerFn _handler = nullptr;

    void _dispatch();
    void _writeFrame(char dir, uint8_t cmd, const uint8_t* data, uint8_t size);
};

#endif // MSP_SERIAL_H
