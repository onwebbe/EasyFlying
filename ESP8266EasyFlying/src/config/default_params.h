#ifndef DEFAULT_PARAMS_H
#define DEFAULT_PARAMS_H

#include <Arduino.h>

/**
 * M3 默认 PID / 混控 / 状态机参数。
 * 保守值，先保证能稳定悬停不炸，之后 Configurator 现场调。
 *
 * 轴顺序: [0]=ROLL, [1]=PITCH, [2]=YAW
 *
 * 单位约定:
 *   Rate PID 输入:  gyro_dps (°/s), setpoint_dps (°/s), 输出 ±1.0 归一化
 *   Angle PID 输入: euler_deg (°),  setpoint_deg (°),  输出 setpoint_dps (°/s)
 */
namespace DefaultParams {

// ─── Rate 内环 (500Hz) ────────────────────────────────
// 单位 kp: (归一化out) / (dps error)
// 典型小四轴 Betaflight 等效: P≈60, I≈80, D≈30 (适度加大 P 提升响应速度)
constexpr float RATE_KP[3] = { 0.00333f, 0.00333f, 0.0042f };
constexpr float RATE_KI[3] = { 0.03f,   0.03f,   0.03f  };
constexpr float RATE_KD[3] = { 0.00008f, 0.00008f, 0.0f };

// Rate PID 的 D 项低通截止 Hz (gyro 已有 42Hz DLPF)
constexpr float RATE_D_LPF_HZ = 80.0f;

// Rate PID 积分抗饱和: |integral| <= limit
constexpr float RATE_I_LIMIT = 0.3f;

// 单路归一化输出钳位 (过 mixer 前)
constexpr float RATE_OUT_LIMIT = 0.5f;

// ─── Angle 外环 (100Hz) ────────────────────────────────
// 单位: dps_setpoint / deg_error, roll/pitch 共用, yaw 不走 angle 环
// 典型 self-level: 5.5~7.0 dps/deg (提速自平衡)
constexpr float ANGLE_KP[2] = { 5.85f, 5.85f };   // [roll, pitch]
constexpr float ANGLE_KI[2] = { 0.0f, 0.0f };
constexpr float ANGLE_KD[2] = { 0.0f, 0.0f };
constexpr float ANGLE_I_LIMIT = 100.0f;         // dps

// ─── 遥控器映射 (RX → setpoint) ───────────────────────
// 摇杆 ±100 → angle 外环目标角度 (°)
constexpr float RX_ROLL_MAX_DEG  = 30.0f;
constexpr float RX_PITCH_MAX_DEG = 30.0f;
// yaw 不走 angle, 直接映射到 rate (°/s)
constexpr float RX_YAW_MAX_DPS   = 180.0f;

// ─── 状态机 ──────────────────────────────────────────
constexpr uint16_t ARM_BTNA_HOLD_MS   = 1000;  // btnA 长按进 ARMING
constexpr uint16_t ARMING_TIMEOUT_MS  = 10000; // ARMING 10s 没确认退回 DISARMED
constexpr uint16_t ARM_SAFE_THR_PCT   = 50;    // ARM 前 throttle < 5%
constexpr uint16_t FAILSAFE_RECOVER_MS = 500;  // 恢复 linked 后再等 500ms 回 DISARMED
// M3+ (2026-10-31): ARMED→FAILSAFE 累计失联容忍, 避免 WiFi 瞬时抖动误触 FAILSAFE
// (ARMED 下 CPU 从 45%→80%, UDP 真实丢包窗口超 200ms, 和 ARMING 500ms 对齐; 真掉链 500ms 才切 FAILSAFE)
constexpr uint16_t ARMED_LINK_LOSS_MS  = 500;
// M3+ (2026-10-31): FAILSAFE→DISARMED 恢复要求 link 持续稳定 N ms (对称于失联判定)
constexpr uint16_t FAILSAFE_LINK_STABLE_MS = 300;

// FAILSAFE 油门下降: 1.5s 从当前线性降 0 (quad)
constexpr uint16_t FAILSAFE_DECAY_MS = 1500;

// M14+: Joy1 button 长按 3s 触发 level calibration (DISARMED only).
//   典型 ARM_BTNA_HOLD_MS=1s, 这里取 3s 防误触. 过长影响体验.
constexpr uint16_t LEVEL_CAL_HOLD_MS  = 3000;

// ─── BF Configurator 显示 ↔ 运行时 PID 转换 (M4) ────
constexpr float RATE_P_SCALE  = 0.0025f  / 45.0f;
constexpr float RATE_I_SCALE  = 0.03f    / 80.0f;
constexpr float RATE_D_SCALE  = 0.00008f / 30.0f;
constexpr float ANGLE_P_SCALE = 4.5f     / 50.0f;

// Configurator PID Tuning 页"显示值"的默认 (U8 0..255)
constexpr uint8_t RATE_P_DISP[3] = { 60, 60, 75 };
constexpr uint8_t RATE_I_DISP[3] = { 80, 80, 80 };
constexpr uint8_t RATE_D_DISP[3] = { 30, 30,  0 };
constexpr uint8_t ANGLE_P_DISP   = 65;

// RC Tuning 默认 (Configurator "Rates" 页)
constexpr uint8_t RC_RATE_DEFAULT        = 100;
constexpr uint8_t RC_EXPO_DEFAULT        = 0;
constexpr uint8_t ROLL_PITCH_RATE_DEFAULT = 0;
constexpr uint8_t YAW_RATE_DEFAULT       = 0;

} // namespace DefaultParams

#endif // DEFAULT_PARAMS_H
