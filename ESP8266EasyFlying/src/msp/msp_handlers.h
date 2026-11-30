#ifndef MSP_HANDLERS_H
#define MSP_HANDLERS_H

#include <Arduino.h>

class MspSerial;
class Cascade;

namespace MspHandlers {
    void setSerial(MspSerial* s);
    void setCascade(Cascade* c);
    // handler: 返回 true 已回复或已 ack, false → 由 MspSerial 发送 error
    bool handle(uint8_t cmd, const uint8_t* data, uint8_t size);
}

#endif // MSP_HANDLERS_H
