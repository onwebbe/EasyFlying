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
// 针对 52.8g 底挂电池重载机身调优: P 调至柔顺 (38), I 调软防荡 (60), 增强 D 项刹车阻尼 (48)
constexpr float RATE_KP[3] = { 0.0021f, 0.0021f, 0.0036f };
constexpr float RATE_KI[3] = { 0.0225f, 0.0225f, 0.030f  };
constexpr float RATE_KD[3] = { 0.000128f, 0.000128f, 0.0f };

// Rate PID 的 D 项低通截止 Hz (gyro 已有 42Hz DLPF)
constexpr float RATE_D_LPF_HZ = 80.0f;

// Rate PID 积分抗饱和: 严格限制到 0.12 (防止积分项吃掉 30% 油门导致电机单边停转产生极限环震荡)
constexpr float RATE_I_LIMIT = 0.12f;

// 单路归一化输出钳位 (防止单轴输出过大吃光油门)
constexpr float RATE_OUT_LIMIT = 0.35f;

// ─── Angle 外环 (100Hz) ────────────────────────────────
// 单位: dps_setpoint / deg_error, roll/pitch 共用, yaw 不走 angle 环
// 柔化至 1.62 dps/deg (disp=18, 彻底消除底挂电池 1.5Hz 钟摆式大摆动与猛冲失控)
constexpr float ANGLE_KP[2] = { 1.62f, 1.62f };   // [roll, pitch]
constexpr float ANGLE_KI[2] = { 0.0f, 0.0f };
constexpr float ANGLE_KD[2] = { 0.0f, 0.0f };
constexpr float ANGLE_I_LIMIT = 100.0f;         // dps

// ─── 遥控器映射 (RX → setpoint) ───────────────────────
// 摇杆 ±100 → angle 外环目标角度 (°)
constexpr float RX_ROLL_MAX_DEG  = 30.0f;
constexpr float RX_PITCH_MAX_DEG = 30.0f;
// yaw 不走 angle, 直接映射到 rate (°/s)
constexpr float RX_YAW_MAX_DPS   = 180.0f;

// 基础油门上限: 100% (1.00) 满行程直通
constexpr float THROTTLE_MAX_NORM = 1.0f;

// ─── 状态机 ──────────────────────────────────────────
constexpr uint16_t ARM_BTNA_HOLD_MS   = 1000;  // btnA 长按进 ARMING
constexpr uint16_t ARMING_TIMEOUT_MS  = 10000; // ARMING 10s 没确认退回 DISARMED
constexpr uint16_t ARM_SAFE_THR_PCT   = 50;    // ARM 前 throttle < 5%
constexpr uint16_t FAILSAFE_RECOVER_MS = 500;  // 恢复 linked 后再等 500ms 回 DISARMED
// 微型室内机安全: 掉链 150ms (3 个包) 即判定失联, 立即断电 (Drop 模式)
constexpr uint16_t ARMED_LINK_LOSS_MS  = 150;
constexpr uint16_t FAILSAFE_LINK_STABLE_MS = 300;

// FAILSAFE 油门下降: 0ms 瞬间切断停机 (quad 零延迟断电, 绝不地上磨桨堵转)
constexpr uint16_t FAILSAFE_DECAY_MS = 0;

// M14+: Joy1 button 长按 3s 触发 level calibration (DISARMED only).
//   典型 ARM_BTNA_HOLD_MS=1s, 这里取 3s 防误触. 过长影响体验.
constexpr uint16_t LEVEL_CAL_HOLD_MS  = 3000;

// ─── BF Configurator 显示 ↔ 运行时 PID 转换 (M4) ────
constexpr float RATE_P_SCALE  = 0.0025f  / 45.0f;
constexpr float RATE_I_SCALE  = 0.03f    / 80.0f;
constexpr float RATE_D_SCALE  = 0.00008f / 30.0f;
constexpr float ANGLE_P_SCALE = 4.5f     / 50.0f;

// Configurator PID Tuning 页"显示值"的默认 (U8 0..255)
constexpr uint8_t RATE_P_DISP[3] = { 38, 38, 65 };
constexpr uint8_t RATE_I_DISP[3] = { 60, 60, 80 };
constexpr uint8_t RATE_D_DISP[3] = { 48, 48,  0 };
constexpr uint8_t ANGLE_P_DISP   = 18;

// RC Tuning 默认 (Configurator "Rates" 页)
constexpr uint8_t RC_RATE_DEFAULT        = 100;
constexpr uint8_t RC_EXPO_DEFAULT        = 0;
constexpr uint8_t ROLL_PITCH_RATE_DEFAULT = 0;
constexpr uint8_t YAW_RATE_DEFAULT       = 0;

} // namespace DefaultParams

#endif // DEFAULT_PARAMS_H
