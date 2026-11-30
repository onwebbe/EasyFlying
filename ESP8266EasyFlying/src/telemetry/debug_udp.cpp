#include "debug_udp.h"

#if defined(FC_DEBUG_SERIAL) && FC_DEBUG_SERIAL

#include <stdarg.h>

void dbg_init(uint16_t) {
    // Serial 已在 main.cpp setup() 里 begin, 这里不重复
}

void dbg_printf(const char* fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    Serial.write((const uint8_t*)buf, (size_t)n);
}

#elif defined(DEBUG_UDP) && DEBUG_UDP

#include <WiFiUdp.h>
#include <stdarg.h>

static WiFiUDP s_dbgUdp;
static uint16_t s_port = 14550;

void dbg_init(uint16_t port) {
    s_port = port;
}

void dbg_printf(const char* fmt, ...) {
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;

    s_dbgUdp.beginPacket(IPAddress(255, 255, 255, 255), s_port);
    s_dbgUdp.write((const uint8_t*)buf, (size_t)n);
    s_dbgUdp.endPacket();
}

#endif
