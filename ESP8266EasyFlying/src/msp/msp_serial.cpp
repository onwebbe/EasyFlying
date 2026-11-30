#include "msp_serial.h"
#include "../telemetry/debug_udp.h"

void MspSerial::begin(unsigned long baud) {
    Serial.begin(baud);
    _bootMs = millis();
    _txReady = false;
    _state = State::IDLE;
}

void MspSerial::poll() {
    // 开机 1s 内屏蔽 TX, 让 esptool reset 字节自然流过
    if (!_txReady && (millis() - _bootMs > 1000)) {
        _txReady = true;
        // 清空 esptool reset 期间进 RX 的噪声
        while (Serial.available()) Serial.read();
    }
    if (!_txReady) {
        while (Serial.available()) Serial.read();
        return;
    }

    while (Serial.available()) {
        uint8_t b = Serial.read();
        switch (_state) {
            case State::IDLE:
                if (b == '$') _state = State::GOT_DOLLAR;
                break;
            case State::GOT_DOLLAR:
                _state = (b == 'M') ? State::GOT_M : State::IDLE;
                break;
            case State::GOT_M:
                // 只响应方向 '<' (GCS→FC)
                _state = (b == '<') ? State::GOT_DIR : State::IDLE;
                break;
            case State::GOT_DIR:
                _size = b;
                _crc  = b;
                if (_size > sizeof(_buf)) { _state = State::IDLE; break; }
                _state = State::GOT_SIZE;
                break;
            case State::GOT_SIZE:
                _cmd  = b;
                _crc ^= b;
                _idx  = 0;
                _state = (_size == 0) ? State::CHECK_CRC : State::READ_DATA;
                break;
            case State::READ_DATA:
                _buf[_idx++] = b;
                _crc ^= b;
                if (_idx >= _size) _state = State::CHECK_CRC;
                break;
            case State::CHECK_CRC:
                if (b == _crc) {
                    _dispatch();
                } else {
                    error(_cmd);
                }
                _state = State::IDLE;
                break;
            case State::GOT_CMD:   // 未使用, 保留
                _state = State::IDLE;
                break;
        }
    }
}

void MspSerial::_dispatch() {
    DBG_PRINTF("[MSP] cmd=%u size=%u\n", (unsigned)_cmd, (unsigned)_size);
    if (_handler == nullptr) {
        error(_cmd);
        return;
    }
    if (!_handler(_cmd, _buf, _size)) {
        DBG_PRINTF("[MSP] cmd=%u ! handler false\n", (unsigned)_cmd);
        error(_cmd);
    }
}

void MspSerial::_writeFrame(char dir, uint8_t cmd, const uint8_t* data, uint8_t size) {
    if (!_txReady) return;
    uint8_t crc = size ^ cmd;
    Serial.write('$'); Serial.write('M'); Serial.write((uint8_t)dir);
    Serial.write(size); Serial.write(cmd);
    for (uint8_t i = 0; i < size; ++i) {
        Serial.write(data[i]);
        crc ^= data[i];
    }
    Serial.write(crc);
}

void MspSerial::reply(uint8_t cmd, const uint8_t* data, uint8_t size) {
    _writeFrame('>', cmd, data, size);
}

void MspSerial::error(uint8_t cmd) {
    _writeFrame('!', cmd, nullptr, 0);
}
