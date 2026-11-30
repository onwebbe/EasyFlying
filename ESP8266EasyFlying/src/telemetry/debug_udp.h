#ifndef DEBUG_UDP_H
#define DEBUG_UDP_H

#include <Arduino.h>

/**
 * Debug 日志通道:
 *   - DEBUG_UDP=1   → 广播到 255.255.255.255:14550 (需 macOS 和飞控同网段)
 *   - FC_DEBUG_SERIAL=1 → 直接 Serial (UART0) printf, MSP 不启动, pio device monitor 看
 *     用途: 遥控器 AP 子网不通, 或 nc broadcast 抓不到时的 fallback
 *   - 都没定义 → DBG_PRINTF 宏消元, 零开销 (release 版默认)
 */

#if defined(FC_DEBUG_SERIAL) && FC_DEBUG_SERIAL
    void dbg_init(uint16_t port);
    void dbg_printf(const char* fmt, ...);
    #define DBG_PRINTF(...) dbg_printf(__VA_ARGS__)
#elif defined(DEBUG_UDP) && DEBUG_UDP
    void dbg_init(uint16_t port);
    void dbg_printf(const char* fmt, ...);
    #define DBG_PRINTF(...) dbg_printf(__VA_ARGS__)
#else
    inline void dbg_init(uint16_t) {}
    #define DBG_PRINTF(...) ((void)0)
#endif

#endif // DEBUG_UDP_H
