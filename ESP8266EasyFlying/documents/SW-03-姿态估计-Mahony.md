# SW-03 姿态估计 — Mahony AHRS

> 手写 Mahony IMU 滤波器 (`estimation/mahony_ahrs.cpp`), ~60 行. 本文给公式、调参和典型故障。

## 1. 为什么选 Mahony 不是 Kalman

| | Mahony | EKF | Complementary |
|---|---|---|---|
| 代码量 | 60 行 | 300+ 行 | 30 行 |
| CPU (ESP8266) | ~80 µs | ~500 µs | ~30 µs |
| 稳态偏差 | 低 (有 I 项消陀螺零漂) | 低 | 中 (无 I 项) |
| 调参 | 2 个数 (Kp/Ki) | 协方差矩阵 (难) | 1 个 (τ) |
| 工业验证 | Betaflight / INAV 都用 | PX4 用 | Arduino 入门用 |

ESP8266 浮点 ~2M FLOPS, Mahony 刚好能跑 500Hz, Kalman 跑不动. 选 Mahony.

## 2. 数学 (IMU-only 模式)

状态: 四元数 `q = [q0, q1, q2, q3]`, 单位 1.

### 2.1 加速度校正

把加速度向量和 "当前姿态估计出的重力方向" 做叉积, 作为陀螺读数的误差修正量:

```
v = R(q) · [0, 0, 1]ᵀ        # 当前姿态的重力方向 (机体系)
e = a × v                    # a 和 v 都在机体系
```

展开后:
```
vx = 2(q1·q3 - q0·q2)
vy = 2(q0·q1 + q2·q3)
vz = q0²-q1²-q2²+q3²

ex = ay·vz - az·vy
ey = az·vx - ax·vz
ez = ax·vy - ay·vx
```

### 2.2 PI 修正

```
ωₓ = gₓ + Kp·ex + Ki·∫ex dt
ωᵧ = gᵧ + Kp·ey + Ki·∫ey dt
ωᵤ = gᵤ + Kp·ez + Ki·∫ez dt
```

- **Kp**: 比例, 快速把姿态拉向加速度观测值. 太大 → 高频抖动; 太小 → 姿态跟不上剧烈动作.
- **Ki**: 积分, 消陀螺零漂. 太大 → 过冲 + 风场动态零偏跟不上; 太小 → 长期 yaw 慢慢飘.

### 2.3 四元数积分

```
q̇ = 0.5 · q ⊗ [0, ωₓ, ωᵧ, ωᵤ]ᵀ
q(t+dt) = q(t) + q̇·dt
q(t+dt) /= ‖q(t+dt)‖         # 归一化, 防数值漂
```

## 3. 本固件实现 (`mahony_ahrs.cpp`)

- 陀螺输入单位 **°/s**, 内部转 rad/s (`DEG_TO_RAD_F = 0.0174532925`)
- 加速度向量范数 < 0.01 时跳过加速度校正, 只走陀螺积分 (保护除零)
- Ki = 0 时不启用积分, 节省 3 次 FLOPS × 500Hz = 1500 FLOPS
- 500Hz 调一次, dt 从 `micros()` 差分算 (非固定 2ms)

## 4. 默认增益 (`main.cpp setup()`)

```cpp
g_ahrs.setGains(2.0f, 0.005f);    // Kp=2.0, Ki=0.005
```

来源: Betaflight 默认, 实验验证过 MPU6050 噪声水平下稳定.

## 5. 陀螺零偏校准

`ImuMpu6050.calibrateGyro(samples)` 在 `setup()` 里跑一次 (板子平放):

```
for i in 0..1000:
    读 raw gyro
    累加
avg = sum / samples
存到 _bias[3]
```

之后 `read()` 返回 `raw - bias`. 启动后 ~2s 完成.

**误区与解决方案 (2026-12 升级)**: 
- 过去若手持插电池理线在动，会把手部晃动误采为零偏，起飞后机身疯狂打转与自侧翻。
- **开机自动静止检测**: `setup()` 中检测角速度波动 $<1.8^\circ/\text{s}$ 连续平稳 0.8s 才启动校准，避免人手插线误采。
- **动态重置 `reset()`**: 提供 `g_ahrs.reset()` 接口，在遥控器 Joy1 键触发一键校准时，瞬间将四元数重置为水平 (`_q0=1.0, _q1=0, _q2=0, _q3=0`) 并清零误差积分 (`_exInt=_eyInt=_ezInt=0`)，彻底消除历史漂移。

## 6. 调参建议

| 症状 | 原因 | 调法 |
|---|---|---|
| 姿态跟不上快速翻滚, 立方体慢半拍 | Kp 太小 | Kp 2.0 → 3.0 → 5.0 逐步加 |
| 立方体轻微抖动, 板子不动时也晃 | Kp 太大 | Kp 2.0 → 1.5 → 1.0 |
| 板子静置 5 分钟, yaw 转了 30° | 陀螺零偏漂移, Ki 太小 | Ki 0.005 → 0.01 → 0.02 |
| ARM 后 pitch 一直偏 2°, 松杆了也不回 | Ki 积了错误值 | 重启 (`_exInt=_eyInt=_ezInt=0`), 或 reset() |
| 加速度剧烈 (飞机猛拉) 时姿态翻掉 | 加速度 ≠ 重力 (高 G) | 加 "a-g 阈值, 超过时暂停 Kp 校正" (未实现) |

## 7. 快速自检

Betaflight Configurator **Setup 页** 右侧立方体:
- 板子平放 → 立方体水平
- 板子倾斜 30° → 立方体同向同角度
- 板子快速 180° 翻 → 立方体 1s 内跟上
- 板子静置 1 分钟 → 立方体不漂 (yaw 允许 <1°/min)

## 8. 相关
- Mahony 论文: Mahony et al., "Nonlinear Complementary Filters on the Special Orthogonal Group", IEEE TAC 2008
- 本工程: `src/estimation/mahony_ahrs.cpp`
- 调参 → [SW-09 调参流程](SW-09-调参与标定流程.md)
