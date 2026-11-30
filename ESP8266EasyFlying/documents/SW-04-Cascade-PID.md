# SW-04 Cascade PID (Angle 外环 + Rate 内环)

> 两级串联 PID: Angle 100Hz 产生 rate 目标 → Rate 500Hz 消 gyro 误差 → 混控电机. 文件 `src/control/pid.cpp` + `cascade.cpp`.

## 1. 为什么要串联

单独 Rate PID: 遥控器摇杆直接给角速度目标. 松杆→角速度=0, 但姿态可能已经倾斜 30°, 不会回正. 适合 "ACRO" 特技模式.

单独 Angle PID: 遥控器摇杆给角度目标. 松杆→目标 0°, 板子回水平. 但角度环直接到电机响应慢, 高频姿态扰动跟不上.

Cascade: 外环 Angle 给目标角度 (松杆回水平) → 外环输出 rate 目标送给内环 → 内环 Rate 高频消 gyro. 两者优点兼得, Betaflight / INAV / PX4 都这么做.

## 2. 结构

```
摇杆 roll/pitch (°)
      │
      ▼
┌──────────────┐     out = rate_sp (dps)      ┌─────────────┐
│ Angle PID    │ ────────────────────────────► │ Rate PID    │ ──► out[-1..1] ──► Mixer
│ 100Hz        │                                │ 500Hz       │
│ Kp Kᵢ Kd      │                                │ Kp Kᵢ Kd     │
└──────────────┘                                └──────▲──────┘
      ▲                                                │
      │ meas = euler_roll (°)                           │ meas = gyro_dps
      └──────────── Mahony ─────────────────────────────┘

摇杆 yaw (°/s)
      │
      │ (yaw 不走 Angle 环, 直接给 Rate 目标)
      ▼
┌─────────────────┐
│ Rate YAW 500Hz  │
└─────────────────┘
```

## 3. 单路 Pid (`control/pid.cpp`)

```
err  = sp - meas
P    = Kp · err
I   += Ki · err · dt     (限幅 ±_i_limit, 抗饱和)
D    = Kd · d_filt       (d_filt = EMA(d_raw), cutoff from setDerivLpf)
out  = P + I + D         (限幅 ±_out_limit)
```

**关键细节**:
- **D on measurement (默认开)**: `d_raw = -(meas - prev_meas) / dt`, 不是 `d(err)/dt`. 原因: setpoint 阶跃 (遥控器瞬间推杆) 会产生无穷大 D 冲击, 用 d(meas) 规避
- **I 项抗饱和**: 梯形积分 + 硬限幅, 不用 back-calculation (ESP8266 FLOPS 省 1 次乘)
- **D LPF 单极 EMA**: `α = dt / (RC + dt)`, RC = `1/(2π fc)`. Rate PID D 项截止 80Hz (gyro 已经做了 42Hz DLPF, 这里是叠加二阶降噪)
- **reset()**: 清 I + D 历史, DISARM 和 ARM 瞬间都调

## 4. 默认增益 (`config/default_params.h`)

### Rate 内环 (500Hz)
```cpp
RATE_KP[3] = { 0.0025, 0.0025, 0.004  };   // roll, pitch, yaw
RATE_KI[3] = { 0.03,   0.03,   0.03   };
RATE_KD[3] = { 0.00008,0.00008, 0.0   };   // yaw 不加 D
RATE_D_LPF_HZ = 80.0;
RATE_I_LIMIT  = 0.3;        // 归一化
RATE_OUT_LIMIT= 0.5;        // 单路最终 ±0.5 (留油门和其他轴空间)
```

**量纲**: 输入 dps error, 输出归一化 ±1.0. `0.0025 / dps` 相当于 Betaflight 显示值 **P=45** (BF 转换系数 `0.0025 / 45`).

**保守值, 挂绳可直接飞**. Betaflight 常用 P=45 / I=80 / D=30 (小四轴 2-3 寸). 实飞后可能需要 P→30, D→20.

### Angle 外环 (100Hz)
```cpp
ANGLE_KP[2] = { 4.5, 4.5 };   // roll, pitch (yaw 不走 angle 环)
ANGLE_KI[2] = { 0.0, 0.0 };
ANGLE_KD[2] = { 0.0, 0.0 };
ANGLE_I_LIMIT = 100.0;        // dps
```

**量纲**: 输入 deg error, 输出 rate_sp (dps). `4.5 dps/deg` 相当于 self-level 比例, 板子倾斜 10° 要求回正率 45°/s. BF 显示值 **P=50** (系数 `4.5 / 50`).

I 和 D 关 (self-level 环加 I 容易 wind-up, 加 D 容易放大 Mahony 噪声).

## 5. 外环 → 内环交接 (`main.cpp`)

```cpp
// 100Hz task:
float sp_rate_rp[2];
Cascade.updateAngle(sp_angle_rp, meas_rp, sp_rate_rp, dt);
s_sp_rate[0] = sp_rate_rp[0];       // 覆盖 roll rate 目标
s_sp_rate[1] = sp_rate_rp[1];       // 覆盖 pitch rate 目标
// s_sp_rate[2] (yaw) 由 rx task 直接从摇杆写入, 不覆盖
```

Rate 内环每轮都从 `s_sp_rate` 读. 100Hz 更新一次, 500Hz 使用 5 次, 自然满足 "外环慢内环快" 的 cascading 稳定性条件 (外环带宽 << 内环带宽).

## 6. 调参流程

见 [SW-09](SW-09-调参与标定流程.md). 简要:
1. 挂绳, DISARM → MotorPwm.allOff(), 挂绳不转
2. ARM, throttle 10%, 板子悬浮
3. 推 roll 10°, 看回正是否稳 (无振荡): 不稳 → Rate P 太大, 下调
4. Rate P 调好后试 D (消高频): 听电机声音, 刺耳就太大
5. Angle P 调快到接近振荡再回退一点 (Ziegler-Nichols-ish)

## 7. 已知待优化

| 项 | 现状 | 优化方向 |
|---|---|---|
| 积分 wind-up 保护 | 硬限幅 ±0.3 | back-calculation (output 饱和时冻结 I) |
| D 项噪声 | 80Hz LPF | DBoost (sp 变化时临时降 Kd) — BF 用, 本工程未实装 |
| TPA (throttle PID attenuation) | 无 | 高油门时 PID 减, 防共振 — Future |
| Setpoint smoothing | 无 | 摇杆推到底的瞬间, cascade 跟不上 — Future |
| Angle 环 I 项 | 关 | 若长时间歪一边 (如风扰), 开 Ki 可修 — Future |

## 8. 相关
- 单路 PID: `src/control/pid.cpp`
- Cascade: `src/control/cascade.cpp`
- MSP PID 读写 → [SW-06 §PID 槽映射](SW-06-MSP-协议实现.md)
- 调参流程 → [SW-09](SW-09-调参与标定流程.md)
