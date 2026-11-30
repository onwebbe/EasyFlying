# SW-07 遥控器 UDP RX

> 飞控作为 STA 连遥控器 AP, 监听 UDP 8267 收 JSON. 遥控器端项目: `RemoteController_TwoWheel_8266_direct_multiFunction`.

## 1. WiFi 拓扑

```
┌──────────────┐  WiFi AP ("RemoteController-xxxx")  ┌──────────────┐
│  遥控器 ESP   │ ◄──── 192.168.4.1 ──── STA ───────► │  飞控 ESP     │
│  (AP mode)   │                                     │  (STA mode)  │
│              │                                     │              │
│ UDP 发 8267  │ ──── JSON "control" 20Hz ─────────► │ UDP 收 8267  │
│ UDP 收 8266  │ ◄─── JSON "status"  1Hz ──────────  │ UDP 发 8266  │
└──────────────┘                                     └──────────────┘
```

- 遥控器开 AP (SSID 固定前缀), 固定 IP `192.168.4.1`
- 飞控 STA 连上后拿 DHCP IP (通常 192.168.4.2), 不用 mDNS
- 控制方向用 UDP 8267, 状态回路 8266
- 失联判定: 飞控 300ms 没收到 `control` 包 → `linked = false`

## 2. 控制包 JSON Schema

**遥控器 → 飞控** (UDP 8267, 20Hz):

```json
{
  "type": "control",
  "timestamp": 123456,
  "data": {
    "leftSpeed":  0,
    "rightSpeed": 0,
    "throttle": 65,
    "roll":  12,
    "pitch": -5,
    "yaw":   0,
    "btnA": false,
    "btnB": true
  }
}
```

| 字段 | 范围 | 含义 | 飞控怎么用 |
|---|---|---|---|
| `type` | `"control"` | 包类型, 忽略其他 | 必须相等, 否则丢弃 |
| `leftSpeed/rightSpeed` | ±99 | 差速车专用, 飞控**忽略** | — |
| `throttle` | **-99..+99** | 遥控器端已做死区 ±0.05V, 中位精确 0 | 中位→0 油门, 推一端 → 0..1000, 反方向视为 0 |
| `roll` | -100..100 | 右倾 → + | 映射 ±30° angle setpoint |
| `pitch` | -100..100 | 前俯 → + | 映射 ±30° angle setpoint |
| `yaw` | -100..100 | 右偏 → + | 映射 ±180°/s rate setpoint (yaw 不走 angle 环) |
| `btnA` | bool | 长按 1s → ARM | 状态机消费 |
| `btnB` | bool | 短按 → DISARM | 状态机消费 |

### 2.1 throttle 单边映射

遥控器 `getJoy1UD()` 已完成 ADC → 电压 → **± 死区 → clamp(-99, +99)**:
- 中位 1.0V ± 0.05V 内返回 **精确 0**
- 一端 1.9V → +99
- 另一端 0.0V → -99

**飞控端只做方向判定, 不加死区** (`rx_udp.cpp:40-47`):
```cpp
int16_t rx_throttle = d["throttle"] | 0;      // -99..+99
#ifdef THROTTLE_INVERT
    rx_throttle = -rx_throttle;               // 硬件接线反了
#endif
int16_t throttle_pct = (rx_throttle > 0)
                       ? (int32_t)rx_throttle * 1000 / 99     // → 0..1000
                       : 0;                                    // 反方向视为 0
```

**单边**的原因: 飞控油门推杆是单向推上去, 不该出负值 (负 throttle 要么硬件反, 要么是物理极限动作, 都不符合飞行语义).

**物理方向反**: 推上去读到负值 → `-DTHROTTLE_INVERT` 翻转. 这个在 M1 实测时确定.

### 2.2 roll/pitch/yaw/btnA/btnB

JSON 直接取 (-100..100 for 轴, bool for btn). 遥控器端已死区.

### 2.3 兼容性

**老差速车接收端** (`CarController_8266_direct_multiFunction`) 用 `data["leftSpeed"] | 0` 精确键访问, ArduinoJson 忽略未知键 → 遥控器加了 5 个新字段也零影响. **向后兼容**.

**新字段默认值**: 遥控器端 `UDPManager::sendControl()` 若调时没传 throttle/roll/..., 字段默认 0 / false. 飞控读到 0 → `throttle_pct = 0, roll = 0, ...` → 不会误触发任何动作.

## 3. RX → setpoint 映射 (`rx/rx_mapping.cpp`)

```cpp
constexpr float RX_ROLL_MAX_DEG  = 30.0f;    // ±100 → ±30°
constexpr float RX_PITCH_MAX_DEG = 30.0f;
constexpr float RX_YAW_MAX_DPS   = 180.0f;   // ±100 → ±180°/s

RxMapping::map(rx, sp_angle_rp, sp_rate_yaw, throttle_norm);
    sp_angle_rp[0] = rx.roll  × 0.3f;         // deg (roll)
    sp_angle_rp[1] = rx.pitch × 0.3f;         // deg (pitch)
    sp_rate_yaw    = rx.yaw   × 1.8f;         // dps
    throttle_norm  = rx.throttle_pct / 1000.0f;   // 0..1
```

- roll/pitch 送 Angle 外环 → Angle 产生 rate_sp → Rate 内环消 gyro
- yaw 直接送 Rate 内环 (不走 Angle)
- throttle 送 Mixer

## 4. 失联判定 (`rx_udp.cpp`)

```cpp
constexpr uint32_t LINK_TIMEOUT_MS = 300;

refreshLinkStatus() {
    _rx.linked = (last_rx_ms != 0) && (millis() - last_rx_ms < 300);
}
```

每 100Hz poll 刷新一次. `linked = false` → 状态机 ARMED → FAILSAFE.

**300ms 阈值选择**:
- WiFi 典型 ping 1-10ms, 包间隔 50ms (20Hz)
- 允许丢 5 个包 (300ms / 50ms)
- 比 ExpressLRS (10ms) 慢, 但 ESP8266 WiFi + UDP 这个水平是上限

## 5. 状态回路 (飞控 → 遥控器)

飞控向遥控器反向发两种 UDP 包, **都发到遥控器 8266 端口**, 遥控器 `UDPManager::_parseStatusPacket` 用 `type` 字段分发:

### 5.1 `tx_status` — 1Hz 心跳 (`wifi/tx_status.cpp`)

```json
{"type":"status","timestamp":123456,"data":{"leftRPM":0,"rightRPM":0,"rssi":-55}}
```

**历史遗留**: `type:"status"` 本是小车格式 (遥控器两轮车场景). 飞控借壳发送 `leftRPM/rightRPM=0 + rssi`, 让遥控器现有小车 Page 1-3 的 "connected" 状态和 RSSI 信号条有东西显示, 不单独开新 UI 分支. 代价是**同时接小车和飞控时, 遥控器会把先到的那个注册为 `chassis-auto`** — 实用上无害 (RSSI 显示会跳), 后续若需清理可把 FC 侧改为 `type:"fc_heartbeat"` 独立类型.

### 5.2 `tx_telem` — 10Hz 姿态遥测 (`wifi/tx_telem.cpp`, M9+)

**遥控器 Page 5 "Run - Fly" 显示用的数据源**, 高频 (10Hz) 保证地平线仪跟得上手感:

```json
{"type":"fc_telem","data":{
  "m":2,"r":12.3,"p":-5.1,"y":85.2,
  "a":120,"v":80,"l":1,"b":15
}}
```

| key | 含义 | 范围/符号 |
|---|---|---|
| `m`   | `FlightMode` | 0=DISARMED 1=ARMING 2=ARMED 3=FAILSAFE |
| `r/p/y` | roll/pitch/yaw (°) | **原始 FC 符号 (非 MSP_ATTITUDE 翻转)**, roll+ = 右翼下沉, pitch+ = 机头上仰 |
| `a` | altitude_cm (int32) | 相对 BMP180 校准点 |
| `v` | vario_cm_s (int16) | 对 altitude 做 LPF 微分, τ≈300ms |
| `l` | rx.linked (bool) | FC 看到遥控器链路状态 |
| `b` | arm_block mask | 低 4bit: bit0 btnAHeld / bit1 thrSafe / bit2 imu / bit3 link, `0x0F`=满足可 ARM |

**可扩展**: 新字段只加不删, 旧遥控器用 `d["新字段"] | default` 零影响. 已规划 `vb` (vbat_mv), `g` (ground_speed), `s` (sat_count).

**端口共享**: 和 `tx_status` 共用遥控器 8266 端口, 不新开 socket. 协议分发完全由 `type` 字段决定, 两分支代码路径隔离 (fc_telem 绝不写 `_carIP/_carConnected/_registry`, 不污染小车通道).

**调度**: `main.cpp` 注册到 `g_sched`, 周期 100000μs (10Hz). 单帧 ~800μs (snprintf + UDP write), 占 FC CPU ~0.8%. 不碰 500Hz 内环槽.

### 5.3 遥控器 Page 5 UI 布局 (128×64 OLED)

**视角**: 极简抽象. Roll 用一条随飞机 roll 旋转的横线表示, pitch 用独立垂直尺显示, 两通道完全解耦.

```
+----------------------+
|Run - Fly          DIS|
|             |T       |   ← Pitch 尺顶 = +45°
|   ●━━━●     |·  A:120|   ← Roll 横线 (两端小圆点, 中心 cx=26, 长 ±16)
|─       ─    ◀= 当前  |     水平参考: 左右端固定刻度
|             |·  V:+0 |     Pitch 尺中 = 0°, 滑动三角 ◀ = 当前 pitch
|             |B  R0 P0|     Pitch 尺底 = -45°
|L+                    |
+----------------------+
```

**关键设计**:
- **Roll 横线**: 过 `(cx,cy)=(26,36)` 的一条线段 ±16px, 两端 `fillCircle` 小圆点. Roll+ 右翼下沉 → 顺时针旋转
- **固定水平参考**: 左右端两个短竖线刻度 (cx±20), 作为"地面水平"对照
- **Pitch 尺**: 独立垂直尺 x=51, y=14..54 (40px 对应 ±45°), 滑动三角指针 `fillTriangle` 从左侧指向中轴, `py = 34 - pitch×20/45`
- **ARM/DIS 标记**: `setCursor(100, 1)` 右上角, 和标题 "Run - Fly" 留出足够间距
- **STALE 覆盖**: 若 1.5s 未收到 fc_telem 包, 中段 (x=48..127, y=20..43) 覆盖白底黑字 `STALE`, 包括 pitch 尺中段
- **符号对齐 SSD1306**: SSD1306 y 轴朝下, `+roll_rad` 旋转方向刚好对应 "右翼下沉"; pitch `py = pcy - pit_off` 让 `pitch+` 指针向上
- **符号可翻**: 若实测方向反, 在 `DisplayManager::drawRunPage5_Flight()` 翻 `ang` 或 `pit_off` 符号, **绝不动 FC 端 `g_fc.att.*`** (PID/Mahony/MSP 全都依赖原值)

## 6. 实测故障

- **wifi 刚连上 2-3s 内收不到控制包**: 遥控器 AP 启动比飞控 STA 快, 飞控 WifiBoot 还没 ready → 第一秒丢几个包. 不处理, 失联判定会自动忽略.
- **遥控器断电再上电, 飞控需要几秒重连**: `WifiBoot.loop()` 100Hz 检查 `WiFi.isConnected()`, 断了调 `WiFi.reconnect()`. 实测 2-5s 恢复.
- **FAILSAFE 恢复条件严格**: 必须 `rx.linked && 本周期内更新过 && 500ms 窗口过 && throttle<5%`. 防止抖动恢复导致电机突然响应.

## 7. 相关
- 源码: `src/rx/rx_udp.cpp`, `src/rx/rx_mapping.cpp`, `src/wifi/tx_status.cpp`, `src/wifi/tx_telem.cpp`
- 遥控器端: `/Users/I326432/Documents/PlatformIO/Projects/RemoteController_TwoWheel_8266_direct_multiFunction`
  - `UDPManager::_parseStatusPacket` — type 分发 (status + fc_telem)
  - `DisplayManager::drawRunPage5_Flight` — 人工地平线 + 数字遥测
- 状态机: [SW-08](SW-08-飞行状态机与安全.md)
- 调度器: [SW-02](SW-02-任务调度与时序.md) — telem 10Hz 任务槽
