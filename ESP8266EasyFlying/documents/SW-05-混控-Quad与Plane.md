# SW-05 混控 — Quad X 构型 与 Plane 舵面映射

> `src/mixer/mixer.h` 定义公共接口 `Mixer::mix(throttle, roll, pitch, yaw, out[4])`.
> `mixer_quad.cpp` 和 `mixer_plane.cpp` 按 `FRAME_*` 宏二选一编译.

## 1. 公共接口

```cpp
namespace Mixer {
    // 输入: throttle 0..1,  roll/pitch/yaw ±0.5 (Rate PID 的 _out_limit)
    // 输出: out[4] 0..1 归一化, 由 motor_pwm.cpp 映射到硬件 duty
    void mix(float throttle, float roll, float pitch, float yaw, float out[4]);
}
```

## 2. Quad X 构型 (`mixer_quad.cpp`)

### 2.1 电机布局

```
        机头 ↑
   M2 (前左 CW)       M1 (前右 CCW)
             ╲       ╱
              ╳
             ╱       ╲
   M3 (后左 CCW)      M4 (后右 CW)

(CW = 顺时针, CCW = 逆时针, 俯视)
```

### 2.2 混控矩阵

| 控制 | 几何意义 | 对电机的作用 |
|---|---|---|
| throttle | 整体升力 | 四个都加 |
| roll (+) | 右滚 (右翼下沉) | 左侧 M2, M3 加, 右侧 M1, M4 减 |
| pitch (+) | 前俯 (机头下沉) | 后面 M3, M4 加 (后面抬起), 前面 M1, M2 减 |
| yaw (+) | 机头顺时针 (俯视) | CW 电机 (M2, M4) 加 → 反扭使机身 CCW... 等等 |

**yaw 反扭矩方向**: CW 电机加 → 电机对机身施加 **CCW** 反扭矩 (牛三)... 但 Betaflight 定义 yaw(+) 是机头 CW. 所以:
- yaw(+) → 需要机身 CW 旋转 → 需要 CCW 反扭矩? 不, 相反, **CCW 电机加**才会给机身 CW 反扭.

**代码**:
```cpp
out[0] = throttle - roll + pitch - yaw;   // M1 前右 CCW
out[1] = throttle + roll + pitch + yaw;   // M2 前左 CW
out[2] = throttle + roll - pitch - yaw;   // M3 后左 CCW
out[3] = throttle - roll - pitch + yaw;   // M4 后右 CW
```

yaw(+) 的作用: M1 (CCW) 减, M2 (CW) 加, M3 (CCW) 减, M4 (CW) 加 → CW 加 CCW 减, 机身受 **CCW 反扭矩** → 机身 CW 转.

嗯确认: 代码里 M1/M3 (CCW) 配 `-yaw`, M2/M4 (CW) 配 `+yaw`. yaw(+) → CW 加 → CCW 反扭矩 → 机身 CW. 对的.

### 2.3 动态防削顶与饱和保护 (AirMode Dynamic Shift)

**高油门姿态失控痛点 (2026-12 实测)**:
若简单使用 `clamp(0, 1)`，当油门打到 100%（`throttle = 1.0`）时，需要加速调平的电机无法超过 1.0 被死死削顶（无法加速），飞控只能把另一侧电机单边减速。这导致：
1. 姿态差动调平力矩损失 50%（单边削顶失控）；
2. 另一侧电机减速导致整机总升力瞬间暴跌，飞机掉高触地并剧烈翻滚。

**解决方案**:
1. **AirMode 动态平移 (`mixer_quad.cpp`)**:
   混控计算后寻找 4 电机的最高输出 `max_val`。若 `max_val > 1.0`，整体等比下拉基础油门（`out[i] -= (max_val - 1.0)`）。
   **效果**: 100% 保全各电机间的姿态差动扭矩（姿态优先），彻底杜绝满油门打顶失控翻车！
2. **基础油门上限保护 (`THROTTLE_MAX_NORM = 0.90`)**:
   在 `rx_mapping.cpp` 中将遥控器映射出的基础油门上限压在 90%，强制为飞控姿态纠偏预留 10% 动力余量，同时避免 4 个 720 电机在 100% 满负荷下抽走 8A 大电流导致 1S 电池发生雪崩压降。
3. **输出下限截断**: 每路负值截断到 0.0，映射到 `motor_pwm.cpp` 的 `DUTY_MIN` 死区。

### 2.4 实飞矫正

**不插桨, Motors 页 M1/M2/M3/M4 挨个推**, 看物理电机对应哪个 GPIO. 若映射错 (M1 推杆转的是 M3):
- 方式 A: 改 `board_pins.h` 的 `PIN_M1..M4` 常量
- 方式 B: 改 `mixer_quad.cpp` 的 `out[i]` 下标

推荐方式 A, 对硬件接线语义更明确.

**电机转向错 (CW/CCW 搞反)**: 换两根相线即可, 不改固件.

## 3. Plane 固定翼 (`mixer_plane.cpp`)

### 3.1 通道定义

```
M1 (GPIO12) → ESC 电机             50Hz, 1-2ms 脉冲
M2 (GPIO13) → 升降舵 (elevator)    50Hz, 1-2ms, 中位 1.5ms
M3 (GPIO14) → 副翼   (aileron)     50Hz, 1-2ms, 中位 1.5ms
M4 (GPIO15) → 方向舵 (rudder)      50Hz, 1-2ms, 中位 1.5ms
```

### 3.2 混控

```cpp
out[0] = throttle;                              // 电机直通
out[1] = 0.5 + pitch × ELEV_SIGN × 0.5;         // 升降
out[2] = 0.5 + roll  × AILE_SIGN × 0.5;         // 副翼
out[3] = 0.5 + yaw   × RUDD_SIGN × 0.5;         // 方向
```

**0.5 偏置** = 舵机中位. Rate PID 输出 ±0.5 (RATE_OUT_LIMIT), 刚好让舵机能左右各偏 0.5 单位 → 对应 duty 51..102 = 1ms..2ms 全行程.

**clamp [0, 1]** 兜底: 若 PID 过冲导致 out[i] = 1.2, clamp 到 1.0 (2ms), 避免舵机打到物理极限撞齿轮.

### 3.3 方向翻转 build flags

**不改代码**, 在 `platformio.ini env:plane` 的 build_flags 加:
- `-DPLANE_ELEV_FLIP` — 升降舵反
- `-DPLANE_AILE_FLIP` — 副翼反
- `-DPLANE_RUDD_FLIP` — 方向舵反

**首飞前 LED 验证法**: 不接电机不接舵, 把 M2/M3/M4 (GPIO13/14/15) 分别接 LED+330Ω 到 GND. 板上接电, 手持板子:
- 向前俯 → M2 (升降) LED 应该变亮 (PID 要求舵机 "抬")
- 向右倒 → M3 (副翼) LED 应该... 等等, 反的 → M3 变暗
- 向右偏 → M4 (方向) LED 应该变暗 (PID 要求舵机左)

若和实物不符, 加对应 flip flag 重烧. 这个方法比上天测试安全得多.

## 4. motor_pwm 层如何处理这些差异

见 `src/hal/motor_pwm.cpp`:

```cpp
#if defined(FRAME_PLANE)
    PWM_FREQ_HZ = 50;            // 全局 analogWriteFreq 50Hz
    DUTY_MIN    = 51;            // 1ms
    DUTY_CENTER = 77;            // 1.5ms (舵机中位)
    DUTY_MAX    = 102;           // 2ms
#else // FRAME_QUAD
    PWM_FREQ_HZ = 16000;         // 16kHz 高频, 电机线性度好
    DUTY_MIN    = 205;           // 20% 死区下沿
    DUTY_MAX    = 970;           // 95% 顶端余量
#endif
```

**ESP8266 的 `analogWriteFreq()` 是全局的**, 四路 PWM 共享频率. 所以不能运行时切换 quad/plane. 必须编译期二选一, 这是 `FRAME_*` 存在的根本原因.

**write() 的 plane 分支**: M1 走 `mapOne()` (电机 ESC 1-2ms 直通), M2/M3/M4 走 `mapServo()` (舵机 1-2ms, 中位 1.5ms, 行为上和 mapOne 相同, 但语义不同以便将来分开优化).

**allOff() 的 plane 分支**: M1 → DUTY_MIN (电机怠速 1ms), M2/M3/M4 → **DUTY_CENTER** (1.5ms 中位). **关键**: 若 allOff 写 DUTY_MIN 到舵机, 舵机会立刻打到 -90° 极限, 可能撞齿轮或扭断舵机.

## 5. 相关
- 公共接口: `src/mixer/mixer.h`
- Quad X: `src/mixer/mixer_quad.cpp`
- Plane: `src/mixer/mixer_plane.cpp`
- PWM 硬件层: `src/hal/motor_pwm.cpp`
- 调速和频率: [HW-04 调速与固件参数.md](HW-04-调速与固件参数.md)
