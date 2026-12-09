// ESP8266EasyFlying — M3
// 骨架 + IMU/Mahony + MSP + Cascade PID + Mixer + ARM 状态机
// 验收: 四旋翼稳 2-3 秒; btnB 可随时 DISARM

#include <Arduino.h>
#include <ESP8266WiFi.h>

#include "config/board_pins.h"
#include "config/fw_version.h"
#include "config/params.h"
#include "core/fc_state.h"
#include "core/scheduler.h"
#include "core/state_machine.h"
#include "hal/motor_pwm.h"
#include "hal/led_strip.h"
#include "hal/buzzer.h"
#include "hal/i2c_bus.h"
#include "hal/storage.h"
#include "sensors/imu_mpu6050.h"
#include "sensors/mag_qmc5883l.h"
#include "sensors/baro_bmp180.h"
#include "estimation/mahony_ahrs.h"
#include "estimation/attitude.h"
#include "control/cascade.h"
#include "mixer/mixer.h"
#include "rx/rx_udp.h"
#include "rx/rx_mapping.h"
#include "wifi/wifi_boot.h"
#include "wifi/tx_status.h"
#include "wifi/tx_telem.h"
#include "msp/msp_serial.h"
#include "msp/msp_handlers.h"
#include "telemetry/debug_udp.h"

static Scheduler    g_sched;
MotorPwm            g_motor;    // 非 static: buzzer.cpp (motor-tone backend) extern 访问 isPwmRunning()
static LedStrip     g_led;
static Buzzer       g_buz;
static RxUdp        g_rx;
static TxStatus     g_tx;
static ImuMpu6050   g_imu;
static MahonyAHRS   g_ahrs;
static MspSerial    g_msp;
Cascade             g_pid;      // 非 static: rx_udp 接收遥控器在线调参时应用到 cascade
static StateMachine g_sm;

static constexpr uint16_t REMOTE_STATUS_PORT = 8266;

// ─── 控制链共享变量 (单核无需锁) ──────────────────────
// RX / Angle 环写, Rate 环读
static float s_sp_rate[3]    = { 0, 0, 0 };   // dps 内环目标 (roll, pitch, yaw)
static float s_throttle_norm = 0;             // 0..1
// Angle 外环写入
static float s_sp_angle_rp[2] = { 0, 0 };     // deg (roll, pitch) 用于外环
// 500Hz 内环: dt 用 micros() 差分补偿
static uint32_t s_lastImuUs    = 0;
// 100Hz 外环: 同样用 micros() 补偿
static uint32_t s_lastAttUs    = 0;

// M9: 100Hz 读磁场缓存给 500Hz MARG 用; mag.read() 自带 QMC5883L I2C 事务, 慢, 不放 500Hz 内环.
static float s_mag_body[3]  = { 0, 0, 0 };
static bool  s_mag_healthy  = false;

// ─── 任务 ────────────────────────────────────────────────────

// 500Hz: IMU 采样 + Mahony + Rate 内环 PID + 混控 + 电机输出
// 把混控放这儿 (而不是单独的 100Hz 任务) 让输出跟上内环节奏, 响应更快
//
// M3+ CPU profile 埋点: 单帧内每段用时 μs, 500 帧 (~1s) 平均一次写入 s_prof_avg_us.
// 由 tx_status 任务读取并打印. 嫌疑: analogWrite 高频 PWM / Mahony sqrt / PID.
static uint32_t s_prof_sum_us[4] = {0, 0, 0, 0};   // 0=imu 1=ahrs 2=pid 3=motor
static uint16_t s_prof_count     = 0;
static uint16_t s_prof_avg_us[4] = {0, 0, 0, 0};
static uint16_t s_prof_max_us[4] = {0, 0, 0, 0};
static uint16_t s_prof_max_cur[4] = {0, 0, 0, 0};  // 周期内 max, 和 avg 一起 flush

static void task_imu_rate_pid_500hz() {
    uint32_t t_seg = micros();

    float gyro[3], accel[3];
    g_imu.read(gyro, accel);

    uint32_t t_after_imu = micros();
    uint32_t dur_imu = t_after_imu - t_seg;

    uint32_t now = t_after_imu;
    const uint32_t interval_us = (s_lastImuUs == 0) ? 2000 : now - s_lastImuUs;
    g_fc.imu_sample_us = now;
    g_fc.loop_interval_us = interval_us;
    if (interval_us > g_fc.loop_peak_us) g_fc.loop_peak_us = interval_us;
    if (interval_us > 4000) ++g_fc.loop_late_count;
    float dt = (s_lastImuUs == 0) ? 0.002f : (now - s_lastImuUs) * 1e-6f;
    s_lastImuUs = now;
    if (dt > 0.02f) dt = 0.002f;   // 异常长 dt 兜底

    // M9: 磁力计健康时走 MARG (yaw 绝对对齐), 否则 IMU-only (yaw 慢漂).
    // mag_body 由 100Hz 任务缓存. MARG 比 IMU 多 ~70μs/帧 @ 160MHz, 冷启时省掉.
    if (s_mag_healthy) {
        g_ahrs.updateMARG(gyro[0], gyro[1], gyro[2],
                          accel[0], accel[1], accel[2],
                          s_mag_body[0], s_mag_body[1], s_mag_body[2], dt);
    } else {
        g_ahrs.updateIMU(gyro[0], gyro[1], gyro[2],
                         accel[0], accel[1], accel[2], dt);
    }

    uint32_t t_after_ahrs = micros();
    uint32_t dur_ahrs = t_after_ahrs - t_after_imu;

    // 快速写入状态供姿态/遥测用
    g_fc.att.gyro_dps[0] = gyro[0];
    g_fc.att.gyro_dps[1] = gyro[1];
    g_fc.att.gyro_dps[2] = gyro[2];
    g_fc.att.accel_g[0]  = accel[0];
    g_fc.att.accel_g[1]  = accel[1];
    g_fc.att.accel_g[2]  = accel[2];
    g_fc.loop_time_us    = (uint16_t)(dt * 1e6f);

    // Rate 内环 PID (消 gyro)
    float pid_out[3] = { 0, 0, 0 };
    g_pid.updateRate(s_sp_rate, gyro, pid_out, dt);
    g_fc.pid_out[0] = pid_out[0];
    g_fc.pid_out[1] = pid_out[1];
    g_fc.pid_out[2] = pid_out[2];
    g_fc.setpoint_rate[0] = s_sp_rate[0];
    g_fc.setpoint_rate[1] = s_sp_rate[1];
    g_fc.setpoint_rate[2] = s_sp_rate[2];

    uint32_t t_after_pid = micros();
    uint32_t dur_pid = t_after_pid - t_after_ahrs;

    // 混控 + 电机输出 (严格按状态机)
    float motor_in[4];
    if (g_sm.pidShouldRun()) {
#if !defined(FRAME_PLANE)
        if (s_throttle_norm <= 0.02f) {
            // 油门摇杆归零 (地面待机/未推油门): 强制电机完全停转
            // ★ 防离地暴翻 (Anti-Windup): 地面待机时每帧清空 PID 积分与历史误差!
            // 杜绝待机期间微小倾角误差导致 I 项积分饱和打顶, 确保推油门离地瞬间从零平稳起步!
            g_pid.reset();
            g_motor.allOff();
            motor_in[0] = motor_in[1] = motor_in[2] = motor_in[3] = 0.0f;
        } else {
            // 飞行中 (油门已推起): 正常混控, 电机最低保持在 DUTY_MIN 怠速, 绝不停转
            Mixer::mix(s_throttle_norm, pid_out[0], pid_out[1], pid_out[2], motor_in);
            g_motor.write(motor_in);
        }
#else
        // Plane 正常混控
        Mixer::mix(s_throttle_norm, pid_out[0], pid_out[1], pid_out[2], motor_in);
        g_motor.write(motor_in);
#endif
    } else if (g_fc.mode == FlightMode::FAILSAFE) {
#if defined(FRAME_PLANE)
        // Plane FAILSAFE: 失联时固定翼电机全停会直接摔机. 策略: throttle 保 25%
        // (够靠惯性滑行), 舵面居中 (保持直线), 不加 PID 修正 (姿态在失控下不可信).
        // 挂绳试飞时验证: 失联后板子应保持直飞 2s 以上, 然后再 allOff.
        // 2s 后强制 allOff (舵面回中, 电机怠速), 等用户手动恢复或自然落地.
        const float scale = g_sm.failsafeThrottleScale();
        if (scale <= 0.001f) {
            // 2s 衰减窗口过了: 电机怠速, 舵机中位 (allOff 已经做了)
            g_motor.allOff();
            motor_in[0] = 0.0f;
            motor_in[1] = motor_in[2] = motor_in[3] = 0.5f;   // 舵机中位用 0.5 记录
        } else {
            // FAILSAFE 窗口内: throttle 25% 固定, 舵面居中, 不走 PID
            motor_in[0] = 0.25f;
            motor_in[1] = motor_in[2] = motor_in[3] = 0.5f;
            g_motor.write(motor_in);
        }
#else
        // Quad FAILSAFE: 微型四轴失联立即彻底切断 (Drop 模式), 绝不在地面空转/堵转
        g_motor.allOff();
        motor_in[0] = motor_in[1] = motor_in[2] = motor_in[3] = 0.0f;
#endif
    } else {
        // DISARMED / ARMING:
        //   quad DISARMED/ARMING : 全停 (电机 duty 0). ARMING 下 _running==false allOff 自动 no-op.
        //   plane DISARMED       : M12 用户决策 — 舵机跟随摇杆 (地面调试刚需 BF 风格),
        //                          电机 M1 怠速 (DUTY_MIN = 1ms, ESC 保持心跳). 不走 PID, 纯直通.
        //   plane ARMING         : motor_pwm 在 stopPwm 中 (边沿让 TIM1 给 buzzer chirp),
        //                          isPwmRunning()==false, allOff 内部 guard 自动 no-op, 舵面瞬时瘫
        //                          ~500ms, chirp 完 recovery / →ARMED edge 再 startPwm 恢复.
#if defined(FRAME_PLANE)
        if (g_fc.mode == FlightMode::DISARMED && g_motor.isPwmRunning()) {
            // rx 归一化 (-100..100 → -1..1) 直接送 mixer, 油门 0 → M1 DUTY_MIN 怠速
            const float rx_roll  = g_fc.rx.roll  / 100.0f;
            const float rx_pitch = g_fc.rx.pitch / 100.0f;
            const float rx_yaw   = g_fc.rx.yaw   / 100.0f;
            Mixer::mix(0.0f, rx_roll, rx_pitch, rx_yaw, motor_in);
            g_motor.write(motor_in);
        } else {
            // plane ARMING (stopPwm 中) 或任何意外态: allOff guard 自动 no-op
            g_motor.allOff();
            motor_in[0] = 0.0f;                                   // 电机怠速
            motor_in[1] = motor_in[2] = motor_in[3] = 0.5f;       // 舵机中位 (telemetry 记录)
        }
#else
        g_motor.allOff();
        motor_in[0] = motor_in[1] = motor_in[2] = motor_in[3] = 0.0f;
#endif
    }

    // 记录 motor pwm 给 MSP_MOTOR 读 (BF 约定 1000..2000)
    for (uint8_t i = 0; i < 4; ++i) {
        g_fc.motor_pwm[i] = (int16_t)(1000 + motor_in[i] * 1000.0f);
    }

    uint32_t t_end = micros();
    uint32_t dur_motor = t_end - t_after_pid;

    // 累加 + 500 次 flush (1 秒). 顺便记录 max.
    const uint32_t durs[4] = { dur_imu, dur_ahrs, dur_pid, dur_motor };
    for (uint8_t i = 0; i < 4; ++i) {
        s_prof_sum_us[i] += durs[i];
        if (durs[i] > s_prof_max_cur[i]) s_prof_max_cur[i] = (uint16_t)durs[i];
    }
    if (++s_prof_count >= 500) {
        for (uint8_t i = 0; i < 4; ++i) {
            s_prof_avg_us[i] = (uint16_t)(s_prof_sum_us[i] / 500);
            s_prof_max_us[i] = s_prof_max_cur[i];
            s_prof_sum_us[i] = 0;
            s_prof_max_cur[i] = 0;
        }
        s_prof_count = 0;
    }
}

// 100Hz: 欧拉角 + Angle 外环 PID (roll/pitch)
static void task_attitude_angle_100hz() {
    float q[4];
    g_ahrs.getQuat(q);
    g_fc.att.q0 = q[0]; g_fc.att.q1 = q[1]; g_fc.att.q2 = q[2]; g_fc.att.q3 = q[3];
    Attitude::quatToEuler(q, g_fc.att.roll_deg, g_fc.att.pitch_deg, g_fc.att.yaw_deg);

    // M14+: IMU 水平安装偏移补偿. Joy1 长按 3s 标定后存 EEPROM, 每帧这里扣一下.
    //   原理: Mahony 认定 "IMU 静止读数 = 水平", 若 IMU 装歪, 机体真实水平时
    //   Euler 读到 (roll_offset, pitch_offset). Angle PID 用的 meas_rp 从这个减偏移后
    //   = "机体真实水平 → 0°", PID setpoint=0 时就能稳到机体水平而不是 IMU 水平.
    //   小角度近似 (< 10°) 对 Euler 直接减法等效于姿态旋转, 对 PID 和遥测都正确.
    //   yaw 不补偿 (安装歪的 yaw 会被磁力计/航向控制吸收).
    g_fc.att.roll_deg  -= g_params.attitude_offset_roll_deg;
    g_fc.att.pitch_deg -= g_params.attitude_offset_pitch_deg;

    uint32_t now = micros();
    float dt = (s_lastAttUs == 0) ? 0.01f : (now - s_lastAttUs) * 1e-6f;
    g_fc.attitude_sample_us = now;
    s_lastAttUs = now;
    if (dt > 0.05f) dt = 0.01f;

    // Angle 外环: deg → dps setpoint
    const float meas_rp[2] = { g_fc.att.roll_deg, g_fc.att.pitch_deg };
    float out_rate_rp[2];
    g_pid.updateAngle(s_sp_angle_rp, meas_rp, out_rate_rp, dt);

    // 装配三轴 rate setpoint: roll/pitch 来自 angle 环, yaw 来自 RX 直通
    // 注意: s_sp_rate[2] (yaw) 由 rx task 更新, 这里只覆盖 roll/pitch
    s_sp_rate[0] = out_rate_rp[0];
    s_sp_rate[1] = out_rate_rp[1];

    g_fc.setpoint_angle[0] = s_sp_angle_rp[0];
    g_fc.setpoint_angle[1] = s_sp_angle_rp[1];
}

static void task_rx_poll_100hz() {
    g_rx.poll();
    g_fc.rx = g_rx.snapshot();

    // RX → setpoint 映射
    float sp_rate_yaw = 0;
    RxMapping::map(g_fc.rx, s_sp_angle_rp, sp_rate_yaw, s_throttle_norm);
    s_sp_rate[2] = sp_rate_yaw;    // yaw rate 直通
}

static void task_wifi_loop_100hz() {
    WifiBoot::loop();
}

// 100Hz: 状态机 + PID 复位控制
static void runLevelCalibration();   // M14+: fwd decl, body below (after buz_play_blocking)

static void task_state_machine_100hz() {
    const FlightMode prev = g_fc.mode;
    g_fc.mode = g_sm.tick(g_fc.rx, g_imu.healthy());

    // 翻车/摔倒大角度自动停机保护 (Crash / Flip Protection)
    // 若机身倾角绝对值 > 65° 持续超过 200ms, 判定为摔倒, 立即强制 DISARM (瞬间切断电机, 防止堵转烧管)
    static uint32_t s_crashStartMs = 0;
    if (g_fc.mode == FlightMode::ARMED) {
        if (fabsf(g_fc.att.roll_deg) > 65.0f || fabsf(g_fc.att.pitch_deg) > 65.0f) {
            if (s_crashStartMs == 0) s_crashStartMs = millis();
            else if (millis() - s_crashStartMs > 200) {
                g_sm.forceDisarm();
                g_fc.mode = FlightMode::DISARMED;
                s_crashStartMs = 0;
            }
        } else {
            s_crashStartMs = 0;
        }
    } else {
        s_crashStartMs = 0;
    }

    // 透传 arm_block 给 tx_telem (g_sm 是 static, tx_telem 不能 extern)
    g_fc.arm_block = g_sm.getLastArmBlock();

    // M12 边沿: ARM/DISARM 瞬间 stopPwm 让 TIM1 给 buzzer (motor-tone backend) chirp,
    //          chirp 完边沿 (→ARMED) 或 recovery 路径 (DISARMED idle) 再 startPwm.
    //          GPIO backend 下 stop/startPwm 仍执行 (电机静止 ~500ms), 对物理蜂鸣器无影响.

    // 刚进 ARMING (DISARMED→ARMING edge): chirp 开始 + 停 PWM.
    // 用户决策: ARM 期间 (long-press btnA 的 ~1s 窗口) 舵机停工, →ARMED 边再 startPwm.
    if (g_fc.mode == FlightMode::ARMING && prev != FlightMode::ARMING) {
        g_motor.stopPwm();                                    // 释放 TIM1, plane 舵面瞬时瘫
        g_buz.event(BuzzerEvent::ARMED);                      // "pi-pii" motors-live chirp (600ms)
    }
    // 刚进 ARMED: 复位 PID (清积分), 记录 arm 时间, 恢复 PWM.
    if (g_fc.mode == FlightMode::ARMED && prev != FlightMode::ARMED) {
        g_pid.reset();
        g_fc.arm_time_ms = millis();
        g_motor.startPwm();                                   // 恢复 PWM (若 chirp 残留 noTone 自动被覆盖)
    }
    // 回到 DISARMED 时也复位, 下次 ARM 从零开始. 停 PWM 让 chirp.
    if (g_fc.mode == FlightMode::DISARMED && prev != FlightMode::DISARMED) {
        g_pid.reset();
        g_motor.stopPwm();                                    // 让 TIM1 给 chirp, recovery 自动 startPwm
        if (prev == FlightMode::FAILSAFE) {
            g_buz.setFailsafe(false);                         // 停 SOS (motor-tone noop)
            g_buz.event(BuzzerEvent::FAILSAFE_RECOVER);       // "pii-pii-pii" (motor-tone 过滤)
        } else {
            g_buz.event(BuzzerEvent::DISARMED);               // "pii" 解除音
        }
    }
    // 刚进 FAILSAFE: motor 必须 running (PID 油门衰减); 防御 startPwm.
    // setFailsafe(true): GPIO backend 启持续 SOS; motor-tone backend noop (OLED FS 大字 + LED 替代).
    if (g_fc.mode == FlightMode::FAILSAFE && prev != FlightMode::FAILSAFE) {
        g_motor.startPwm();                                   // 防御: 上一轮 chirp 残留 stopped 状态
        g_buz.setFailsafe(true);
    }

    // M12 recovery: DISARMED 态下 chirp 播完后 startPwm 恢复 PWM —
    //   plane: 舵机重新跟随摇杆; quad: idle duty=0 (hold pin LOW, 防 MOS 栅极泄漏).
    // 只处理 DISARMED: ARMING 保持停 (用户决策), ARMED/FAILSAFE 在 edge 已 startPwm.
    if (g_fc.mode == FlightMode::DISARMED
        && !g_motor.isPwmRunning()
        && g_buz.isIdle()) {
        g_motor.startPwm();
    }

    // M14+: Level calibration — 在这里消费 g_sm 的 flag (而不是另开 task) 因为:
    //   - state machine 已 100Hz 跑, flag 置位后 ≤10ms 就能看到
    //   - runLevelCalibration() 阻塞 ~2s, 放在 100Hz task 里会错过几帧
    //     但 DISARMED 下 500Hz/100Hz task 都是 no-op, 阻塞无害 (motor 一直 allOff)
    //   - DISARMED 保证: state_machine.cpp 自己 guard 过, flag 只有 DISARMED 下会置位
    if (g_sm.consumeLevelCalRequest()) {
        runLevelCalibration();
    }
}

static void task_msp_poll_100hz() {
    g_msp.poll();
}

static void task_led_10hz() {
    g_led.setMode(g_fc.mode);
    g_led.update();
}

// 10Hz: 蜂鸣器节拍推进 (BOOT/ARMED/DISARMED 一次性 + FAILSAFE 持续 SOS)
static void task_buzzer_10hz() {
    g_buz.update();
}

// 10Hz: 飞控姿态/高度/vario 遥测 → 遥控器 OLED Page 5.
// snprintf + UDP write 一包 ~800μs, 占 FC CPU ~0.8%. 不碰 500Hz 内环.
static void task_telem_tx_10hz() {
    g_tx_telem.tick();
}

// 100Hz: 磁力计读数 (QMC5883L I2C ~200μs). 不放 500Hz 内环以免抢 PID 带宽.
// 若 mag.begin() 失败, s_mag_healthy=false, 这里什么也不做 (开销 ~0).
static void task_mag_100hz() {
    if (s_mag_healthy) {
        g_mag.readBody(s_mag_body);
        g_fc.mag_sample_us = micros();
        // 透传到 g_fc 给 MSP_RAW_IMU 读 (Configurator Setup 页磁针)
        g_fc.att.mag_body[0] = s_mag_body[0];
        g_fc.att.mag_body[1] = s_mag_body[1];
        g_fc.att.mag_body[2] = s_mag_body[2];
    }
}

// 25Hz: BMP180 气压计状态机. BMP180 不支持连续读, 必须 "发指令 → wait → 读 → 发下一指令" 分步.
// update() 内部一次推进一步: IDLE→WAIT_T→WAIT_P→IDLE 共 3 格 ~24ms (OSS=1), 25Hz 周期 40ms 正好覆盖.
// 失败分支内部 noop, 开销 ~0.
static void task_baro_25hz() {
    if (!g_fc.baro.healthy) return;
    g_baro.update();
    // 透传最新值 (update 可能这一拍没出新数据, 读到的还是上一帧 — 可接受)
    g_fc.baro.pressure_pa    = g_baro.pressure_pa();
    g_fc.baro.temperature_cC = g_baro.temperature_cC();
    g_fc.baro.altitude_cm    = g_baro.altitude_cm();
    g_fc.baro.vario_cm_s     = g_baro.vario_cm_s();
}

// setup() 内启动期使用: scheduler 还没跑, 手动推 buzzer 节拍到 pattern 播完
// GYRO_CAL_START 必须用这个阻塞版 — 否则蜂鸣器自振震动会污染陀螺零偏采样
static void buz_play_blocking(BuzzerEvent e, uint8_t ticks) {
    g_buz.event(e);
    for (uint8_t i = 0; i < ticks; ++i) {
        g_buz.update();
        delay(100);                 // 10Hz tick 周期
    }
}

// M14+: Level calibration — Joy1 长按 3s 触发. 必须 DISARMED 且基本静止.
//   - 1s 采样期间 LED 快闪 (50ms on/off), 完成后 3 次 200ms 闪烁确认
//   - 采样 200 次 (5ms × 200 = 1s, 不阻塞过久避免 WiFi 断链)
//   - 期间 PID 任务其实还在跑, 但 DISARMED 下只 allOff 没副作用; 为了精准
//     不动 scheduler, 在当前 task_state_machine 调用上下文直接阻塞
//   - 简单安全检测: 采样期间任何一次 |gyro| > 5°/s 判定为动了, abort 不存
static void runLevelCalibration() {
    // ---- 阶段 1: 1s 快闪提示进入标定, 给用户机会放平 ----
    for (uint8_t i = 0; i < 10; ++i) {
        digitalWrite(Pins::LIGHT_MOS, (i & 1) ? HIGH : LOW);
        delay(100);
    }
    digitalWrite(Pins::LIGHT_MOS, LOW);

    // ---- 阶段 2: 采样 200 次, ~5ms/次 → 1s ----
    double ax_sum = 0, ay_sum = 0, az_sum = 0;
    bool   moved  = false;
    const uint16_t N = 200;
    for (uint16_t i = 0; i < N; ++i) {
        float gyro[3], accel[3];
        g_imu.read(gyro, accel);
        ax_sum += accel[0];
        ay_sum += accel[1];
        az_sum += accel[2];
        // 静止检测: 任何一轴 > 5 °/s 认为用户没放稳
        if (fabsf(gyro[0]) > 5.0f || fabsf(gyro[1]) > 5.0f || fabsf(gyro[2]) > 5.0f) {
            moved = true;
        }
        delay(5);
    }

    if (moved) {
        // 没放稳: LED 慢速长闪 5 次表示失败, 不改 EEPROM
        for (uint8_t i = 0; i < 10; ++i) {
            digitalWrite(Pins::LIGHT_MOS, (i & 1) ? HIGH : LOW);
            delay(300);
        }
        digitalWrite(Pins::LIGHT_MOS, LOW);
        return;
    }

    // ---- 阶段 3: 算偏移 + 存 EEPROM ----
    const float ax = (float)(ax_sum / N);
    const float ay = (float)(ay_sum / N);
    const float az = (float)(az_sum / N);
    const float roll_rad  = atan2f(ay, az);
    const float pitch_rad = atan2f(-ax, sqrtf(ay * ay + az * az));
    constexpr float RAD2DEG = 57.29577951f;
    g_params.attitude_offset_roll_deg  = roll_rad  * RAD2DEG;
    g_params.attitude_offset_pitch_deg = pitch_rad * RAD2DEG;

    g_storage.save();

    // ---- 改进 2: 顺带重新校准陀螺仪零偏 + 重置姿态解算器 ----
    // 用户此时已将飞机平稳静止放置在地上，借此机会一键彻底消除陀螺仪漂移与历史姿态误差
    g_imu.calibrateGyro(1000);
    g_ahrs.reset();

    // ---- 阶段 4: 完成反馈. 3 次短闪 ----
    for (uint8_t i = 0; i < 6; ++i) {
        digitalWrite(Pins::LIGHT_MOS, (i & 1) ? HIGH : LOW);
        delay(100);
    }
    digitalWrite(Pins::LIGHT_MOS, LOW);
}

static void task_tx_status_1hz() {
    g_tx.tick();

#if (defined(DEBUG_UDP) && DEBUG_UDP) || (defined(FC_DEBUG_SERIAL) && FC_DEBUG_SERIAL)
    // M5: 加 btnA/btnB/btnAms(_btnADownMs 相对当前的持续时间) 便于 J3 定位 ARM 流程
    // M5+: 加 arm_block=0xX 掩码 (4 bit, 0=缺): bit0 btnAHeld / bit1 thrSafe / bit2 imu / bit3 link
    //      0x0F = 全满足 (应已进 ARMING); 其他值位 0 的 bit 就是卡住点
    const uint32_t now_ms = millis();
    const uint32_t downMs = g_sm.getBtnADownMs();
    const uint32_t btnAms = (downMs == 0) ? 0 : (now_ms - downMs);
    // M5+ 诊断: 加 raw accel/gyro — 板子平放时 accel 应 ≈ (0,0,±1g), 偏差说明芯片安装方向错.
    // M3+ CPU profile: prof_avg = 500 帧均值 μs; prof_max = 同窗口单帧 max μs. 分 4 段 imu/ahrs/pid/motor.
    // M9: mag=X/Y/Z (QMC5883L body-frame, raw LSB; 0,0,0 → mag 失联); 板子水平转一圈 X/Y 画圆.
    // M9: baro=p/t/alt — BMP180 Pa / 0.01°C / cm (相对默认 1 atm 海压, 需调用方校准)
    DBG_PRINTF("[FC %s/%s] imu=%s mag=%d baro=%d link=%d mode=%d arm=0x%X btnAms=%lu roll=%.1f pitch=%.1f yaw=%.1f ax=%.2f ay=%.2f az=%.2f gx=%.1f gy=%.1f gz=%.1f mx=%.0f my=%.0f mz=%.0f p=%ld t=%d alt=%ld var=%d cpu=%d%% jit=%luus prof_avg=%u/%u/%u/%u prof_max=%u/%u/%u/%u\n",
               FW_VERSION, FRAME_NAME,
               g_imu.name(),
               (int)g_fc.att.mag_healthy,
               (int)g_fc.baro.healthy,
               (int)g_fc.rx.linked, (int)g_fc.mode,
               (unsigned)g_sm.getLastArmBlock(),
               (unsigned long)btnAms,
               g_fc.att.roll_deg, g_fc.att.pitch_deg, g_fc.att.yaw_deg,
               g_fc.att.accel_g[0], g_fc.att.accel_g[1], g_fc.att.accel_g[2],
               g_fc.att.gyro_dps[0], g_fc.att.gyro_dps[1], g_fc.att.gyro_dps[2],
               g_fc.att.mag_body[0], g_fc.att.mag_body[1], g_fc.att.mag_body[2],
               (long)g_fc.baro.pressure_pa, (int)g_fc.baro.temperature_cC, (long)g_fc.baro.altitude_cm,
               (int)g_fc.baro.vario_cm_s,
               (int)g_sched.getCpuLoadPct(),
               (unsigned long)g_sched.getLastJitterUs(),
               s_prof_avg_us[0], s_prof_avg_us[1], s_prof_avg_us[2], s_prof_avg_us[3],
               s_prof_max_us[0], s_prof_max_us[1], s_prof_max_us[2], s_prof_max_us[3]);
#endif
}

// ─── setup / loop ───────────────────────────────────────────
void setup() {
    // 第一要务: 关灯条
    pinMode(Pins::LIGHT_MOS, OUTPUT);
    digitalWrite(Pins::LIGHT_MOS, LOW);

#if defined(FC_DEBUG_SERIAL) && FC_DEBUG_SERIAL
    // dev_serial 诊断模式: Serial 独占 UART0, MSP 不启动.
    // 用于 nc UDP 抓不到日志时的 fallback — pio device monitor 直接看
    Serial.begin(115200);
    delay(100);
    Serial.println();
    Serial.println("[FC boot] FC_DEBUG_SERIAL mode (MSP disabled)");
#else
    // UART0 立即由 MSP 接管. 1s 内屏蔽 TX, 让 esptool reset 噪声流过
    g_msp.begin(BAUD_MSP);
    g_msp.setHandler(MspHandlers::handle);
    MspHandlers::setSerial(&g_msp);
#endif

    // 电机 PWM 初始化, 立即 all-off
    g_motor.begin();
    g_led.begin();
    g_buz.begin();
    buz_play_blocking(BuzzerEvent::BOOT, 2);     // "pi" 开机确认 (~200ms)

    // Storage: 加载 EEPROM 参数或默认值
    g_storage.begin();
    if (!g_storage.loadedFromEeprom()) {
        buz_play_blocking(BuzzerEvent::STORAGE_RESET, 5);   // "pi-pi" 走了默认值
    }

    // I2C + MPU6050
    I2cBus::begin();

#if (defined(DEBUG_UDP) && DEBUG_UDP) || (defined(FC_DEBUG_SERIAL) && FC_DEBUG_SERIAL)
    // M9 诊断: 启动期全扫 I2C 总线 0x08..0x77, 列出活跃地址, 并对已知磁力计/IMU 候选地址标名.
    // 便于一眼看出 "QMC5883L 丢了"/"买成 HMC5883L"/"MPU6050 也掉线" 等常见故障.
    {
        uint8_t found[16];
        uint8_t n = I2cBus::scan(found);
        DBG_PRINTF("[I2C scan] %u device(s):\n", (unsigned)n);
        // 完整列表 (hex)
        for (uint8_t a = 0x08; a <= 0x77; ++a) {
            if (found[a >> 3] & (1u << (a & 0x07))) {
                DBG_PRINTF("  0x%02X\n", a);
            }
        }
        // 已知磁力计候选 — 按地址标名字, 一眼定位买到哪种芯片
        struct Candidate { uint8_t addr; const char* name; };
        static const Candidate kMagList[] = {
            { 0x0C, "AK8963/AK09916 (MPU9250/ICM-20948 内置磁)" },
            { 0x0D, "QMC5883L (GY-271 QMC 变体, 当前驱动目标)" },
            { 0x13, "IST8310" },
            { 0x1C, "LIS3MDL alt / MMC5983" },
            { 0x1D, "LIS3MDL / MMC5603" },
            { 0x1E, "HMC5883L (Honeywell 原版 GY-271) / LSM303" },
            { 0x30, "MMC5603 alt" },
        };
        DBG_PRINTF("[I2C mag probe]\n");
        for (uint8_t i = 0; i < sizeof(kMagList)/sizeof(kMagList[0]); ++i) {
            const uint8_t a = kMagList[i].addr;
            const bool ok = (found[a >> 3] & (1u << (a & 0x07))) != 0;
            DBG_PRINTF("  0x%02X %s %s\n", a, ok ? "[FOUND]" : "[    -]", kMagList[i].name);
        }
        // IMU 候选, 顺便看看 MPU6050 是否也掉了
        DBG_PRINTF("[I2C imu probe]\n");
        DBG_PRINTF("  0x68 %s MPU6050/MPU9250 (AD0=GND)\n",
                   (found[0x68 >> 3] & (1u << (0x68 & 0x07))) ? "[FOUND]" : "[    -]");
        DBG_PRINTF("  0x69 %s MPU6050/MPU9250 (AD0=VCC)\n",
                   (found[0x69 >> 3] & (1u << (0x69 & 0x07))) ? "[FOUND]" : "[    -]");
    }
#endif

    bool imuOk = g_imu.begin();
    if (!imuOk) {
        buz_play_blocking(BuzzerEvent::IMU_FAIL, 11);       // "piiiii" 1s 长鸣
    }
    if (imuOk) {
        // ---- 改进 1: 开机自动静止检测 (Stillness Detection) ----
        // 允许用户从容插拔电池、整理导线并放平在起飞位置.
        // 持续检测三轴角速度波动, 只有在桌面上连续平稳 ~800ms (波动 < 1.8°/s), 才触发校准.
        digitalWrite(Pins::LIGHT_MOS, HIGH); // LED 常亮提示: "等待放平静止中..."

        uint32_t waitStart = millis();
        uint16_t calmTicks = 0;
        constexpr uint16_t REQUIRED_CALM_TICKS = 16; // 16 * 50ms = 800ms 持续静止
        constexpr float STILL_THRESH_DPS = 1.8f;      // 静止容差阈值 (远大于传感器 0.2~0.5°/s 白噪声, 远小于人手晃动)

        while (calmTicks < REQUIRED_CALM_TICKS && (millis() - waitStart < 15000)) {
            float g_min[3] = { 9999.0f,  9999.0f,  9999.0f};
            float g_max[3] = {-9999.0f, -9999.0f, -9999.0f};

            for (int k = 0; k < 5; ++k) {
                float g[3], a[3];
                g_imu.read(g, a);
                for (int ax = 0; ax < 3; ++ax) {
                    if (g[ax] < g_min[ax]) g_min[ax] = g[ax];
                    if (g[ax] > g_max[ax]) g_max[ax] = g[ax];
                }
                delay(10);
            }

            bool isStill = ((g_max[0] - g_min[0]) < STILL_THRESH_DPS) &&
                           ((g_max[1] - g_min[1]) < STILL_THRESH_DPS) &&
                           ((g_max[2] - g_min[2]) < STILL_THRESH_DPS);

            if (isStill) {
                calmTicks++;
            } else {
                calmTicks = 0; // 手在动或震动中, 重置计数重新等待
            }
        }

        // 检测到连续静止, 执行陀螺仪零偏采样 (2000 次, ~1s)
        buz_play_blocking(BuzzerEvent::GYRO_CAL_START, 7);
        g_imu.calibrateGyro(2000);
        buz_play_blocking(BuzzerEvent::GYRO_CAL_DONE, 2);

        // LED 快速短闪 3 次确认校准成功并熄灭
        for (int i = 0; i < 6; ++i) {
            digitalWrite(Pins::LIGHT_MOS, (i & 1) ? HIGH : LOW);
            delay(80);
        }
        digitalWrite(Pins::LIGHT_MOS, LOW);
    }

    // M9: QMC5883L 磁力计 (可选). begin() 失败 → s_mag_healthy=false → Mahony 走 IMU-only.
    // 不发声提示 (未来可加 MAG_FAIL event); 日志里 mag_healthy=0 即诊断.
    //
    // GY-87 10-DOF 板: MPU6050(0x68) + HMC5883L/QMC5883L(AUX, 0x1E/0x0D) + BMP180(0x77).
    // 磁力计挂在 MPU6050 的 AUX I2C 上, 必须先开 bypass 让 AUX 直通主 I2C 总线, 否则 scan 看不见.
    if (imuOk) {
        g_imu.enableMagBypass();
    }
    s_mag_healthy = g_mag.begin();
    g_fc.att.mag_healthy = s_mag_healthy;

    // M9: BMP180 气压计 (GY-87 板上 0x77). begin() 失败 → healthy=false, update() 内部 noop.
    g_fc.baro.healthy = g_baro.begin();

    // 地面校准: 开机时板子就在当地地面, 用当前读数反算 _sea_pa 让 altitude_cm 显示 100 cm (1m).
    // BMP180 一次完整读周期 ~13ms (温 5ms + 压 8ms), 需要跑完至少一轮状态机 _p_pa 才有效.
    // 跑 10 轮 (~130ms + delay 余量) 既保证读数稳, 又不显著拉长启动时间.
    if (g_fc.baro.healthy) {
        for (uint8_t i = 0; i < 10; ++i) {
            g_baro.update();
            delay(15);                    // 15ms × 10 = 150ms, 足够 ~10 次压力更新
        }
        if (g_baro.calibrateToAltitudeCm(100)) {
            DBG_PRINTF("[baro] ground calib done: p=%ld sea_pa=%ld (target 1m)\n",
                       (long)g_baro.pressure_pa(), (long)g_baro.seaLevelPa());
        } else {
            DBG_PRINTF("[baro] ground calib skipped: no valid pressure yet\n");
        }
    }

    // Mahony 增益: Kp=5 (时间常数 ~200ms, 瞬时响应快), Ki=0.01 慢修正 bias
    g_ahrs.setGains(5.0f, 0.01f);

    // Cold-boot warm-up: 开机瞬间姿态必须快速对齐 accel 测得的重力方向,
    // 否则 Mahony 初始 q=(1,0,0,0) 在 Kp=5 下还要 ~1s 才收敛. 这里用超高
    // Kp=20 跑 500ms (@ 500Hz 共 ~250 次 updateIMU) 让 q 立即 settle, 之后恢复 Kp=5.
    if (imuOk) {
        g_ahrs.setGains(20.0f, 0.0f);     // 冷启: 无 Ki 积分避免误累积
        uint32_t coldStart = micros();
        uint32_t lastUs    = coldStart;
        while ((micros() - coldStart) < 500000UL) {
            float gyro[3], accel[3];
            g_imu.read(gyro, accel);
            uint32_t now = micros();
            float dt = (now - lastUs) * 1e-6f;
            lastUs = now;
            if (dt > 0.01f) dt = 0.002f;
            g_ahrs.updateIMU(gyro[0], gyro[1], gyro[2],
                             accel[0], accel[1], accel[2], dt);
            delayMicroseconds(1800);       // 补足到 ~2ms (500Hz)
        }
        g_ahrs.setGains(5.0f, 0.01f);      // 恢复飞行用增益
    }

    g_pid.begin();

    // Apply loaded PID parameters to cascade
    Params::applyToCascade(g_pid);

    g_sm.begin();

    // M12: Motor PWM 正式启动. 此前 begin() 只 pinMode LOW, TIM1 空闲让给 BOOT chirp + GYRO_CAL.
    //   plane: 舵机 50Hz 弹到中位 (M2/M3/M4 DUTY_CENTER = 1.5ms), M1 电机 DUTY_MIN = 1ms 怠速
    //   quad : 16kHz 全 0 duty, 电机静止 (必须 — digitalWrite LOW 一次性不够 hold GPIO15,
    //          MOS 栅极泄漏会让 M4 部分导通; PWM 持续写 0% duty 等效于连续 LOW drive)
    // ARM/DISARM 边沿会 stopPwm 让 TIM1 给 buzzer (motor-tone backend) chirp.
    g_motor.startPwm();

    // WiFi STA 连遥控器
    WifiBoot::begin();
    g_rx.begin(RX_UDP_PORT);
    g_tx.begin(REMOTE_STATUS_PORT);
    g_tx_telem.begin(REMOTE_STATUS_PORT);
    dbg_init(TELEM_UDP_PORT);

    // MSP 相关: 设置 serial 和 cascade 指针给 handler
    MspHandlers::setCascade(&g_pid);

    // 任务注册
    g_sched.addTask(task_imu_rate_pid_500hz,     2000UL,    "imu+rate");
    g_sched.addTask(task_attitude_angle_100hz,  10000UL,    "att+ang");
    g_sched.addTask(task_rx_poll_100hz,         10000UL,    "rx");
    g_sched.addTask(task_wifi_loop_100hz,       10000UL,    "wifi");
    g_sched.addTask(task_state_machine_100hz,   10000UL,    "sm");
#if !(defined(FC_DEBUG_SERIAL) && FC_DEBUG_SERIAL)
    g_sched.addTask(task_msp_poll_100hz,        10000UL,    "msp");
#endif
    g_sched.addTask(task_led_10hz,             100000UL,    "led");
    g_sched.addTask(task_buzzer_10hz,          100000UL,    "buz");
    // M9: 磁力计 100Hz 刷新 (begin 失败也挂上, 内部 noop 开销 ~0)
    g_sched.addTask(task_mag_100hz,             10000UL,    "mag");
    // M9: 气压计 25Hz 推进 (begin 失败也挂上, 内部 noop; 40ms 周期覆盖 BMP180 3 步状态机)
    g_sched.addTask(task_baro_25hz,             40000UL,    "baro");
    // Telemetry: 10Hz 向遥控器 OLED Page 5 发姿态/高度/vario (占用最后一个 slot: 12/12)
    g_sched.addTask(task_telem_tx_10hz,        100000UL,    "telem");
#if (defined(DEBUG_UDP) && DEBUG_UDP) || (defined(FC_DEBUG_SERIAL) && FC_DEBUG_SERIAL)
    // M5+: dev 版临时 5Hz (200ms) 诊断 ARM 卡住的前置条件; release 版维持 1Hz
    g_sched.addTask(task_tx_status_1hz,        200000UL,    "tx");
#else
    g_sched.addTask(task_tx_status_1hz,       1000000UL,    "tx");
#endif

    (void)imuOk;  // M3 不中止启动; MSP_STATUS 会反映 sensor flag
}

void loop() {
    g_sched.tick();
    g_tx_telem.drainDiagnostics(); // immediately returns unless DISARMED
}
