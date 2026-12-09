#ifndef FC_STATE_H
#define FC_STATE_H

#include <Arduino.h>

enum class FlightMode : uint8_t { DISARMED, ARMING, ARMED, FAILSAFE };

struct AttitudeState {
    // FLU: X 前、Y 左、Z 上; roll+ 右倾, pitch+ 下俯, yaw+ 俯视逆时针.
    float q0 = 1, q1 = 0, q2 = 0, q3 = 0;
    float roll_deg = 0, pitch_deg = 0, yaw_deg = 0;
    float gyro_dps[3]  = {0, 0, 0};
    float accel_g[3]   = {0, 0, 0};
    // M9: 磁力计 body-frame 读数 (零偏已扣, 未归一化). 若硬件无磁或驱动失败 → 保持 0.
    float mag_body[3]  = {0, 0, 0};
    bool  mag_healthy  = false;
};

// M9: BMP180 气压计状态 (GY-87 板上 0x77). 若硬件无 BMP 或驱动失败 → 保持 0 + healthy=false.
struct BaroState {
    int32_t pressure_pa    = 0;        // 当前压强, Pa
    int16_t temperature_cC = 0;        // 温度, 0.01 °C
    int32_t altitude_cm    = 0;        // 相对海平面高度, cm (需调用方校准地面海压)
    int16_t vario_cm_s     = 0;        // 垂直爬升率, cm/s (对 altitude LPF 微分 τ≈300ms)
    bool    healthy        = false;
};

struct RxState {
    int16_t throttle_pct = 0;   // 0..1000, M1 向正方向推油门，反向视为 0
    int16_t roll         = 0;   // ±500
    int16_t pitch        = 0;
    int16_t yaw          = 0;
    bool    btnA         = false;
    bool    btnB         = false;
    bool    btnC         = false;   // M14+: RC Joy1 按入 → DISARMED 长按 3s 触发 level cal
    uint32_t last_rx_ms  = 0;
    bool    linked       = false;
};

struct FcState {
    FlightMode mode = FlightMode::DISARMED;
    AttitudeState att;
    BaroState baro;
    RxState rx;
    float setpoint_rate[3]  = {0, 0, 0};
    float setpoint_angle[3] = {0, 0, 0};
    float pid_out[3]        = {0, 0, 0};
    // 只在 5Hz 诊断快照副本中填入, 避免 500Hz 控制环每帧复制分项.
    float pid_p[3]          = {0, 0, 0};
    float pid_i[3]          = {0, 0, 0};
    float pid_d[3]          = {0, 0, 0};
    int16_t motor_pwm[4]    = {0, 0, 0, 0};
    uint16_t loop_time_us   = 0;
    uint32_t imu_sample_us  = 0;
    uint32_t attitude_sample_us = 0;
    uint32_t mag_sample_us  = 0;
    uint32_t loop_interval_us = 0;   // 真实间隔, 未经 dt>20ms 的兜底截断
    uint32_t loop_peak_us   = 0;     // 自上次遥测以来最大间隔
    uint32_t loop_late_count = 0;   // 累计间隔 >4ms 次数 (名义周期 2ms)
    uint16_t vbat_mv        = 0;   // M5: 保留 0. 当前 HW 没 VBAT ADC 分压 (HW-04:131),
                                   // 需 HW 加 100k/47k 分压到 A0 之后才能实装.
                                   // 占位让 MSP_ANALOG / BF Configurator 不报错.
    uint32_t arm_time_ms    = 0;

    // M9+: ARM 前置条件掩码 (低 4 bit), 由 task_state_machine_100hz 从 g_sm 透传.
    //   bit0 btnAHeld / bit1 thrSafe / bit2 imu / bit3 link, 0x0F = 全满足.
    // tx_telem 读这个发给遥控器 Page 5. 不直接 extern g_sm 因 StateMachine 是 static.
    uint8_t  arm_block      = 0x00;
};

extern FcState g_fc;

#endif // FC_STATE_H
