#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include <Arduino.h>

/**
 * ESP8266EasyFlying 板级 GPIO 定义
 * 参考 documents/HW-01-方案设计.md §4
 */
namespace Pins {
    // I2C (MPU6050 + QMC5883L)
    constexpr uint8_t I2C_SDA     = 4;   // GPIO4
    constexpr uint8_t I2C_SCL     = 5;   // GPIO5
    constexpr uint32_t I2C_HZ     = 400000UL;   // MPU6050 datasheet 上限. M3+ 实测 setClock(800k) 被 Wire 静默夹到 400k; 加速靠 board_build.f_cpu=160MHz 直接把 CPU 翻倍 (I2C bit-bang 耗时 884→422μs).

    // 电机 PWM (M1~M4)
    constexpr uint8_t MOTOR_1     = 12;  // GPIO12
    constexpr uint8_t MOTOR_2     = 13;  // GPIO13
    constexpr uint8_t MOTOR_3     = 14;  // GPIO14
    constexpr uint8_t MOTOR_4     = 15;  // GPIO15

    // 状态灯 (板载 LED 条 MOS)
    constexpr uint8_t LIGHT_MOS   = 2;   // GPIO2

    // 蜂鸣器 (M8..M11): 有源蜂鸣器通过 NPN 高有效驱动, GPIO16 digitalWrite HIGH=响.
    // M12+: PCB 上不再焊 S8050/R_BUZ/有源蜂鸣器 (-1.2g), FC 走 motor-as-speaker (M1 复用).
    //       此常量仅 env:dev / env:dev_serial (BUZZER_BACKEND_GPIO) 回滚路径使用,
    //       flight env (env:quad / env:plane / 等 BUZZER_BACKEND_MOTOR_TONE) 下不引用.
    // 历史: GPIO16 原设计作 MPU_INT, 但 ESP8266 GPIO16 不能 attachInterrupt (RTC 域),
    //       IMU 一直走 500Hz I2C 轮询, 中断脚全程未用, M8 回收给蜂鸣器, M12 再次 unused.
    constexpr uint8_t BUZZER      = 16;  // GPIO16, 高有效 (HIGH=响), legacy / env:dev only
}

#endif // BOARD_PINS_H
