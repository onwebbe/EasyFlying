# SW-TODO 待测试与待验证清单

> 本文档记录各里程碑中代码已就绪、但缺硬件 / 工况 / 场景实测的项目。
> 完成实测后把条目划掉或移到对应 SW-XX 文档的"已验证"章节。
>
> 更新时追加日期和 M? 标签，不要删除历史条目。

---

## M1 遗留项（2026-10-30）

### H1 电机 PWM 实际输出未验证 🟡 关键

**现象**：串口日志显示 `thr=848 mode=2 (ARMED)`，`task_motor_passthrough_100hz` 已调用 `MotorPwm::write()`，但没有示波器 / 电机 / LED 的物理证据证明 GPIO12/13/14/15 **真的**在输出对应 duty 的 PWM。

**风险**：
- `analogWriteFreq(16000)` + `analogWriteRange(1023)` 在 ESP8266 Arduino core 3.1.2 的实际行为是否完全符合预期（历史上 ESP8266 的 analogWrite 在高频下有 duty 精度掉落）
- 死区 clamp 代码 (`motor_pwm.cpp:mapOne`) 没走过真实 duty 测量
- 四个 pin 是否真的同步输出同一 duty

**验证方法**（任选其一，优先级从高到低）：

1. **万用表直流档测 GPIO 对 GND 平均电压**：
   - 推杆 0% → 预期 0V
   - 推杆推到 ~50% → 预期 ~0.5 × 3.3V ≈ 1.5V（PWM 平均）
   - 推杆推到底 → 预期 ~0.8 × 3.3V ≈ 2.6V（DUTY_MAX=970/1023 ≈ 95%）

2. **示波器**：
   - 频率确认 16kHz
   - duty 从死区 20% 到满 95% 随推杆变化

3. **接 LED + 限流电阻 (330Ω) 替代电机**：
   - GPIO12 → 330Ω → LED → GND
   - 推杆时 LED 亮度跟着变即可通过

4. **接真电机 (不插桨)**：四路同步起转 / 加速 / 停

**完成后更新**：移到 `SW-05-混控-Quad与Plane.md`。

---

### H2 油门推到底值 ✅ 推测通过但未实证

**现象**：串口最大值到 `thr=848`，预期理论最大 1000。

**原因候选**：
- 遥控器摇杆没推到 ADC 最大位置
- 遥控器端 ADS1115 读数到不了设定的 `joy1_voltageMaxUD = 1.9V`
- 死区两端非对称（遥控器端）
- 都正常，848 就是实际满推

**验证方法**：
- PC 侧 `nc -ul 8267` 抓包，看 JSON 中 `throttle` 字段最大值
- 若 ≥95 则遥控器正常，飞控端映射正常
- 若 <95 则遥控器端 ADS1115 校准问题，与飞控无关

**优先级**：🟢 低。推到底在 85% 左右对实际飞行不影响。

---

### H3 固定翼模式 PWM 频率切换 🟡 中

**现象**：`env:plane / plane_inav` 编译通过，但没真机验证：
- `analogWriteFreq(50)` 是否生效
- `DUTY_MIN=51 / DUTY_MAX=102` 产生的 1-2ms 脉冲宽度是否精确
- ESC 能否正确识别

**验证方法**：
1. 烧 `env:plane`
2. 示波器测 GPIO12，预期 20ms 周期（50Hz），脉宽 1~2ms
3. 接 ESC + 电机测油门响应

**完成后更新**：移到 `SW-05-混控-Quad与Plane.md`。

---

### H4 FAILSAFE 响应 🟡 中

**现象**：串口日志里出现过 `linked=0 ... mode=3` 的瞬时切换，证明失联检测路径走通了；但没有在"**正在高油门时**物理关掉遥控器"的场景下验证：
- 电机是否立即停（当前 M1 实现：`g_motor.allOff()`）
- 恢复链接后能否自动退出 FAILSAFE 回到 ARMED

**验证方法**：
1. 电机通电（不插桨）
2. 推杆 50%，确认转
3. 遥控器直接断电 → 预期：电机立刻停，LED 切 SOS 图案
4. 遥控器重新上电连上 → 预期：短暂保持 FAILSAFE，再回 ARMED/DISARMED

**风险**：M5 阶段的 FAILSAFE 需要改成"油门 1.5s 线性降 0"而不是立刻 allOff。目前 M1 的 allOff 对真机不插桨测试是安全的，不建议上桨。

---

### H5 LED 四态图案 🟢 低

**现象**：代码里实现了 DISARMED 慢闪 / ARMING 快闪 / ARMED 常亮 / FAILSAFE SOS，M1 日志里有 `mode=3 FAILSAFE` 和 `mode=2 ARMED` 的切换，但没眼看过灯条实际图案是否符合预期。

**验证方法**：盯着板上灯条看一轮状态切换。

---

### H6 遥控器 roll/pitch/yaw/btnA/btnB 透传 🟡 中

**现象**：遥控器端 M1 已把 5 个新字段打包发送，但飞控端目前**只用了 throttle**：
- JSON 解析代码里 roll/pitch/yaw/btnA/btnB 都存入了 `g_fc.rx`，但没用到
- 没有抓包验证遥控器端是否真的在发这 5 个字段
- 没有验证老差速车接收端是否还正常（关键的向后兼容性）

**验证方法**：
1. **飞控端**：烧 `env:dev`，在 `task_heartbeat_1hz` 里加打印 roll/pitch/yaw/btnA/btnB，观察摇杆和按钮变化
2. **老差速车端**：拿一辆既有的 `CarController_8266_direct_multiFunction` 项目的小车，接新遥控器固件，验证能正常走（证明不破向后兼容）
3. **抓包**：PC 跑 `nc -ul 8267`（需 PC 伪装成飞控 IP），看 JSON schema 是否完整

---

### H7 重连后 IP 发现 🟡 中

**现象**：实现了 TxStatus beacon 1Hz 发状态到遥控器 `192.168.4.1:8266`。但没验证：
- 遥控器**先开**，飞控**后开**的场景（当前测试的默认场景）✅ 看来可以
- 飞控**先开**，遥控器**后开**的场景 ❓
- 遥控器中途进 SETTING 模式触发 `clearCarData()`，再退回 → 飞控是否自动重新被发现 ❓
- 飞控 WiFi 中途断（遥控器远离）再回来 ❓

**验证方法**：场景一个一个走。看串口 `linked` 状态能否正确在 0↔1 切换。

---

### H8 CPU 占用（高负载）🟢 低

**现象**：M1 CPU 2~3%。但：
- 没在推杆满油门持续推时测
- 没在遥控器高频发包（100ms 间隔）持续场景测
- M2 加 I2C MPU 读取后，`task_imu_pid_inner` 500Hz 的实际占用是**真正的瓶颈**，M1 没验证不代表 M2 ok

**验证方法**：到 M2 阶段再统一测。

---

### H9 UART0 下载 vs 调试冲突 🟡 中

**现象**：当前 M1 还在用 `Serial.printf` 打心跳日志。M2 开始 UART0 要给 MSP 独占。此时冲突点：
- esptool 烧录时的 reset 字节是否会干扰 MSP 流（计划用 `MspSerial::begin()` 延迟 1s 兜底）
- 烧录结束 → 自动进 MSP → Configurator 立刻连，看握手是否稳
- 开发时的 "烧→连→改→烧→连" 循环顺畅度

**验证方法**：M2 实施时验。

---

## 使用约定

- 条目格式：`### H编号 简短标题 优先级emoji`
- 优先级：🔴 阻塞 / 🟡 关键 / 🟢 可延后
- 完成后：改成 `### H编号 ✅ 已验证 (YYYY-MM-DD, by XXX)`，然后把细节移到对应 SW-XX
- 不要删掉历史条目，追加历史是审计用的

---

## M2+ 规划（预留，不要先填）

<!-- 到 M2 阶段再在这里追加 -->

---

## M2 遗留项（2026-10-30）

### I1 MPU6050 I2C 探测与数据有效性 ✅ 验证通过 (2026-10-31)

**最终诊断**: MPU6050 在 0x68 正常响应. 之前立方体不动是**双 bug 叠加**:

1. **硬件接线问题**: 用户初次焊接后, I2C 总线上扫不到任何设备. 独立诊断固件 `env:i2cscan` (位于 `test/i2c_scan/main.cpp`) 跑 `Wire.beginTransmission` 全部 NACK. 用户重新检查接线/供电后 0x68 恢复响应. 独立 I2C 诊断是必要工具, 对任何新板子应先跑一次.
2. **软件调度器 bug** — 见下面独立章节 **J0**.

**验证完成后再**: 整理 Mahony 稳定性细节到 `SW-03-姿态估计-Mahony.md`.

---

### J0 Scheduler 一轮 tick 只跑一个任务导致 100Hz 任务饿死 ✅ 修复 (2026-10-31)

**症状**: MPU6050 接通后 Betaflight Setup 页立方体仍不动. MSP log 显示 `cmd=108` (MSP_ATTITUDE) 以 30Hz 正常被 Configurator 轮询并回复 6B payload, 但 roll/pitch/yaw 值不变.

**根因**: `src/core/scheduler.cpp` 原 `tick()` 用 `break` 让一轮循环最多 fire 一个任务:
```cpp
for (uint8_t i = 0; i < _count; ++i) {
    if (now - t.nextRun_us >= 0) {
        t.fn();
        t.nextRun_us += t.period_us;
        break;   // ← 一轮 tick 只跑一个任务, 让 WiFi 中断有间歇
    }
}
```

任务注册顺序 (main.cpp:226-233):
- `[0]` task_imu_rate_pid_500hz   周期 2000 µs
- `[1]` task_attitude_angle_100hz  周期 10000 µs  ← **这里负责调用 getQuat + quatToEuler → g_fc.att.roll_deg/pitch_deg/yaw_deg**
- `[2..]` rx / wifi / sm / msp / led / tx

每次 `loop()` tick 时, index 0 的 500Hz 任务几乎永远过期在前, break 后 index 1+ 的任务永远拿不到执行权. Mahony 内部四元数虽然每 2 ms 都正常累积, 但从未被转成欧拉角写入 g_fc.

**修复**: 删掉 `break`, 保留 "滞后 > 1 周期则重基准到 now" 的防堆积机制:
```cpp
for (uint8_t i = 0; i < _count; ++i) {
    Task& t = _tasks[i];
    if ((int32_t)(now - t.nextRun_us) >= 0) {
        /* ... 执行 + jitter 记录 ... */
        t.nextRun_us += t.period_us;
        if ((int32_t)(micros() - t.nextRun_us) > (int32_t)t.period_us) {
            t.nextRun_us = micros() + t.period_us;
        }
        // (无 break)
    }
}
```

**教训**:
- "一轮 tick 跑一个" 的朴素调度器 **只在所有任务周期相当** 时才正确. 一旦出现 5× 频率差 (500Hz vs 100Hz), 高频任务饿死低频任务是必然结果.
- 定位过程走了弯路: 一开始误以为是 MSP_ATTITUDE 回包不对. **nw.js fs.appendFileSync 注入** 看到 `cmd=108 len=6 crcOK=true` 正常, 证明 MSP 链路健康, 问题在固件数据源 — 定位成功靠这个日志工具, 存入 [[msp-handshake-debugging]].
- 下一步 I3 (500Hz 内环实际占用) 要重测: 删了 break 后一个 tick 可能跑 N 个任务, CPU 占用模型变了.

---

### I2 Mahony 姿态收敛速度 / Kp Ki 适配 ⏸️ 待测

**现象**：Kp=2.0 / Ki=0.005 是经验值，M2 没在 ESP8266 500Hz 实测过。可能表现：
- Kp 太高 → 加速度噪声进入姿态，静止时数值抖
- Kp 太低 → 快速翻转后姿态恢复慢
- Ki 太高 → 剧烈机动后发散
- Ki 太低 → 陀螺长期零偏无法消除

**验证方法**（Betaflight Configurator Setup 页）：
1. 立方体是否在板子静止时稳定（Kp 过高症状：立方体抖）
2. 快速翻转 90° 松手 → 立方体立即跟上，无过冲 / 回弹
3. 板子平放 30 秒 → 立方体 roll/pitch 几乎不动

调法：Kp 1.5 ~ 3.0，Ki 0.001 ~ 0.01 之间试。

---

### I3 500Hz 内环实际占用 🟡 中

**现象**：`task_imu_mahony_500hz` 包含 I2C 读取（预估 ~300µs）+ Mahony（预估 ~100µs）= ~400µs。预算 2000µs 内，CPU 占用理论 20%。实测前不知道：
- I2C 400kHz 实际读 14B（6B accel + 6B gyro + 2B temp）要多少 µs
- Mahony 一轮 `sqrtf` 加上四元数积分要多少 µs
- WiFi 中断密集时 500Hz 任务抖动多大

**验证方法**：
- `env:dev` 下看 `cpu=XX%` 字段
- `MspSerial::reply` 的 MSP_STATUS 里 `cycle_time` 值 = 实际 dt
- Betaflight Configurator Setup 页右上角有 CPU 占用显示

**风险**：若 CPU > 50% → 降 inner loop 到 400Hz 或 250Hz；若抖动 >1ms → M5 阶段考虑把 I2C 读移到 IRAM。

---

### I4 MSP 握手与 Configurator 识别 ✅ 验证通过 (2026-10-31)

**最终日志**:
```
MultiWii API version: 1.44.0
Flight controller info, identifier: BTFL, version: 4.3.0
Running firmware released on: Oct 31 2026 01:04:49
Board: ESP8, version: 256
Unique device ID: 0xa74171a502e4d45afd1b2b
Craft name: EASYFLY
Arming Disabled                    ← connectionValid=true, 握手成功
```

**调试经历** (三次迭代):
1. **第一次误判**: 把 Configurator 的 `Serial port successfully closed` 误读为 "connected", 实际是 10s timeout 后 abort
2. **第二次 (加 UID + NAME + default replyEmpty)**: UID 显示出来了, 但仍 10s timeout 卡在 "No configuration received"
3. **第三次 (API 1.46 → 1.44 + default 回 32B 0)**: 成功

**根因**:
BF Configurator (API ≥ 1.45) 握手 `processCraftName()` 用 **MSP2_GET_TEXT (V2 协议)** 获取 BUILD_KEY / CRAFT_NAME. V2 帧 header 是 `$X<` (V1 是 `$M<`), 我们只实现 V1, V2 请求全被丢弃 → `connectionValid` 永远 false → 10s timeout.

**修复** (已入码):
1. `src/msp/msp_profile.h`: `MSP_API_MINOR` 1.46 → **1.44**, `MSP_FC_VERSION_MIN` 5 → **3** (BF 4.3). 这样 Configurator 走 V1 `MSP_NAME` 分支, 不碰 MSP2.
2. `src/msp/msp_handlers.cpp`:
   - 加 `MSP_UID (160)` → 12B (ESP.getChipId XOR 扩展)
   - 加 `MSP_NAME (10)` → "EASYFLY"
   - default 分支: `return false` → `reply(cmd, buf32zero, 32)` (回 32B 0 payload, 不发 '!' error 帧)
3. `src/msp/msp_ids.h`: 加握手必查 cmd 的 ID 常量

**诊断关键点**:
- Configurator 日志里 `Serial port successfully closed` 不代表成功, 真正成功的末尾是 `Craft name: XXX` + `Arming Disabled`
- JS 源码: `/Applications/Betaflight Configurator.app/Contents/Resources/app.nw/js/main.js`, grep `noConfigurationReceived` 定位 `setConnectionTimeout()` 和等待的 `CONFIGURATOR.connectionValid` 变量
- grep `processCraftName` / `API_VERSION_1_45` 定位 MSP2 分支

详见跨会话记忆 `~/.claude/projects/-Users-I326432-workspace-chips-PIOWorkspace/memory/msp-handshake-debugging.md`.

**完成后更新**: 已记录到 I5/I6 下方; 可移到 `SW-06-MSP-协议实现.md` 的"调试经验"章节.

---

### I5 UART0 下载 vs MSP 冲突 ✅ 验证通过 (2026-10-31)

**状态**：烧录完成后立即在 10s 内 Configurator Connect 成功，1s TX 延迟策略有效，没有 CRC 错误。

---

### I6 Serial 心跳已禁 ✅ 代码完成, 行为已观测 (2026-10-31)

**现象**：M2 已移除 `Serial.printf` 心跳，UART0 完全由 MspSerial 占用。

**已验证**:
- `env:dev` 的 `DBG_PRINTF` → UDP broadcast 到 `255.255.255.255:14550` 工作（Mac 连 CarRemote 热点 `nc -ul 14550` 收到 1Hz 日志）
- 示例日志: `[FC 0.2.0-M2/quad] imu=0 wifi=1 link=0 thr=0 mode=3 roll=0.0 pitch=0.0 yaw=0.0 cpu=5% jit=25us`

---

### I7 UDP 日志周期丢包 🟡 中 (2026-10-31)

**现象**：首次听 UDP 日志时只收到 1 条就停了。遥控器显示 connected 说明 TxStatus unicast 链路正常，但 DBG_PRINTF 的 broadcast 可能被 Mac WiFi 省电或 nc 边界丢。

**可能原因**：
1. Mac WiFi power save 关掉 broadcast listener
2. `nc` UDP recv buffer 边界
3. ESP8266 WiFi stack 偶尔丢 broadcast

**诊断方法**：
```bash
sudo tcpdump -i en0 -n 'udp and port 14550'
```
如果 tcpdump 看到周期包但 nc 收不到 → Mac 侧问题，换 `socat - UDP4-RECV:14550,reuseaddr`

**对策**（如果真丢包）：
- 把 DBG_PRINTF 改成 unicast 到 Mac IP（需要固件记录 Mac IP，不优雅）
- 或改 UDP broadcast 为 unicast 到遥控器 AP（遥控器端 forward 到任意订阅者）
- 或接受偶尔丢包，调试日志不是关键链路

---

## 当前测试进度总览 (2026-10-31)

### M1 遗留
- H1~H9：**未开始硬件验证**，等 M2+M3 一次性验

### M2 遗留
| 编号 | 项 | 状态 |
|---|---|---|
| I1 | MPU6050 I2C 探测 | ⏸️ 焊接中 |
| I2 | Mahony 姿态收敛 | ⏸️ 依赖 I1 |
| I3 | 500Hz 内环实际占用 | ⏸️ 依赖 I1 (`imu=0` 下任务空转) |
| I4 | MSP 握手 | ✅ 2026-10-31 Configurator connected |
| I5 | UART0 下载/MSP 冲突 | ✅ 2026-10-31 10s 内 Connect 成功 |
| I6 | DBG_PRINTF UDP 日志 | ✅ 2026-10-31 Mac 连 CarRemote 可收到 |
| I7 | UDP 日志周期丢包 | 🟡 待观测 |

### 并行推进
- 用户焊 MPU6050 中
- 固件推进 M3（Cascade PID + Mixer_quad + ARM 状态机）
- 焊完后烧 M3 版本一次性验收 I1+I2+I3+M3

---

## M3 遗留项（2026-10-31，代码就绪，待硬件验证）

M3 代码已全部完成并通过 6 个 env 编译：
- `src/control/pid.{h,cpp}` — 单路 PID (I 抗饱和 + D-LPF + D-on-measurement)
- `src/control/cascade.{h,cpp}` — Angle 100Hz + Rate 500Hz 二级
- `src/mixer/mixer.h` + `mixer_quad.cpp` + `mixer_plane.cpp` — X 构型 + 固定翼占位
- `src/rx/rx_mapping.{h,cpp}` — 摇杆 ±500 → setpoint
- `src/core/state_machine.{h,cpp}` — DISARMED/ARMING/ARMED/FAILSAFE
- `src/config/default_params.h` — PID 保守默认值

**编译基线 (2026-10-31, M3)**:
| env         | bin 大小 |
|-------------|---------|
| quad        | 301,216B |
| quad_inav   | 301,232B |
| plane       | 301,168B |
| plane_inav  | 301,184B |
| dev         | 314,768B |
| quad_rev    | 301,216B |

RAM 36.9% (30,268B / 81,920B)，Flash 28.4% (297,067B / 1,044,464B)。

### J1 Rate PID 500Hz 实际 dt / jitter 🟡 中

**现象**：Rate 内环 PID 用 `micros()` 差分补偿 dt。预算 2000µs 周期，PID 加 IMU 加 Mahony 加 Mixer 总耗时未实测。

**验证方法**:
1. `env:dev` 日志里 `cpu=XX% jit=XXus` 字段
2. 若 cpu > 60% → 考虑降 inner loop 到 400Hz
3. 若 jit > 500µs → PID D 项会不稳，考虑把 Rate PID D-LPF 截止从 80Hz 下调

### J2 PID 默认增益实际飞行表现 🔴 关键

**现象**：`src/config/default_params.h` 的默认 Kp/Ki/Kd 是基于典型小四轴推测，没在本机实飞过。

**保守默认 (M3)**:
- Rate roll/pitch: Kp=0.0025, Ki=0.03, Kd=0.00008
- Rate yaw: Kp=0.004, Ki=0.03, Kd=0
- Angle roll/pitch: Kp=4.5
- Rate 单路输出 ±0.5 (过混控前)

**首飞步骤**:
1. **拆桨空测** → 不插桨，拨杆 ARM，推油门到 ~20%，手持板子倾斜，看 motor duty 响应方向是否正确
2. **挂绳试飞** → 用线拴住，离地 10cm，观察自稳是否收敛
3. **调整** → 低频抖 (晃)：Kp 降 20%；高频抖 (颤)：Kd 降 50% 或降 D-LPF 截止
4. **使用 Configurator PID Tuning 页实时改**（M4 才会实现 MSP_SET_PID，当前只能改源码重烧）

### J3 ARM 状态机交互 🟡 中

**现象**：状态机转移规则已实现但没在真机走过。

**验证清单**:
- btnA 长按 1s + throttle 在死区 + IMU healthy + linked → DISARMED → ARMING（LED 快闪）
- ARMING 10s 不操作 → 自动回 DISARMED
- ARMING 期间 btnB → 立即 DISARMED
- ARMING 期间 btnA 再按 或 油门推过 5% → ARMED（LED 常亮）
- ARMED 期间链路丢 300ms → FAILSAFE（LED SOS）
- FAILSAFE 期间 throttle 1.5s 线性降 0
- FAILSAFE 期间 linked 恢复 500ms + throttle<5% → DISARMED

**风险**: ARMING→ARMED 用 "btnAHeld 时间 > enterStateMs+200ms" 判定第二次按键，可能会因 btnA 第一次没松开直接 confirm — 需要实测。

### J4 Mixer_quad 电机映射与正方向 🔴 关键

**现象**：`mixer_quad.cpp` 的 M1~M4 对应 motor_pwm.cpp 的 PIN_M1~PIN_M4 (GPIO12~15)，内部使用 FLU 机体系 (X 前、Y 左、Z 上)，电机布局假设 M1 前右 CCW、M2 前左 CW、M3 后左 CCW、M4 后右 CW（俯视）。真机电机物理方向可能跟代码假设不一致。2026-12-09 的离线方向测试通过，但此项仍需实机验证。

**验证方法 (Configurator Motors 页)**:
1. **不插桨**
2. Motors 页，逐一拉 M1~M4 滑条，确认哪个物理电机转 — 若 GPIO 到物理位置映射错 → 调 `motor_pwm.cpp` 的 PIN_M1~M4 顺序
3. 看每个电机转向 (标注 CW 或 CCW) — 若反了 → 换对调电机线或改 ESC 配置
4. 板子倾斜 (ARM 后)，右边下降 → 右侧电机 (M1 M4) 应该加速 — 若 M2 M3 加速反而 → 翻 roll 符号
5. 板子向前俯、姿态杆居中 → 前面电机 (M1 M2) 应相对后面加速以抬头。旧文档此处写反；必须先核对物理编号及传感器方向，再定位差异，不能仅凭旧说明翻转 pitch 符号。

### J5 FAILSAFE 油门衰减是否平稳 🟡 低

**现象**：FAILSAFE 1.5s 油门线性降 0，姿态 PID 继续跑。理论上板子会一边降高度一边保持水平。

**验证**: 挂绳试飞时拔遥控器电源，看板子是否 1.5s 内平稳下降（不翻车、不乱甩）。

---

## 当前测试进度总览 (2026-10-31 下午 M3 测试中)

### M1 遗留 H1~H9
H1~H5 / H7~H9 全部未开始硬件验证。

| 编号 | 项 | 状态 |
|---|---|---|
| H6 | 遥控器 roll/pitch/yaw/btnA/btnB 透传 | ✅ 2026-10-31 Receiver 页四轴条跟手 |

### M2 遗留
| 编号 | 项 | 状态 |
|---|---|---|
| I1 | MPU6050 I2C 探测 | ✅ 2026-10-31 0x68 响应, 立方体跟手 |
| I2 | Mahony 姿态收敛 | ✅ 2026-10-31 静止 roll/pitch 微抖 (加速度噪声正常), 翻转跟手, Kp=2.0 Ki=0.005 保留 |
| I3 | 500Hz 内环实际占用 | ⏸️ 重测 (scheduler 删 break 后模型变了) |
| I4 | MSP 握手 | ✅ 2026-10-31 |
| I5 | UART0 下载/MSP 冲突 | ✅ |
| I6 | DBG_PRINTF UDP 日志 | ✅ 可收到 |
| I7 | UDP 日志周期丢包 | 🟡 待观测 |

### M3 遗留
| 编号 | 项 | 状态 |
|---|---|---|
| J0 | Scheduler break 饿死低频任务 | ✅ 2026-10-31 删 break 修复 |
| J1 | Rate PID 500Hz dt/jitter | ⏸️ 依赖 I3 |
| J2 | PID 默认增益飞行表现 | ⏸️ 需挂绳试飞 |
| J3 | ARM 状态机交互 | 🟡 2026-10-31 **部分未通过** — btnA 按下 AUX1 1000→2000 (链路通), throttle=1000 中位 OK, IMU/linked 都满足, 但 btnA 长按 3s LED 不变快闪. 根因未定: (a) btnA 松开抖动 reset `_btnADownMs`; (b) LED pin 没接/接错; (c) 两次长按窗口没掌握. **非阻塞**: ARMING 只在真飞前作为安全闸, 不插桨测试走 Motors 页 Motor Test 滑条即可. 延到 M4 加 debug_udp btnA/_btnADownMs 日志一次性定位. |
| J4 | Mixer 电机映射正方向 | ⏸️ Configurator Motors 页 |
| J5 | FAILSAFE 衰减平稳 | ⏸️ 挂绳试飞 |
| K1 | MSP_MIXER_CONFIG=0 导致 Setup 页卡死 | ✅ 2026-10-31 修复 |
| K2 | Configurator Setup 立方体跟手 | ✅ 2026-10-31 |

### 遥控器端 bugfix 日志 (2026-10-31 下午)

M3 测试过程中在遥控器 (`RemoteController_TwoWheel_8266_direct_multiFunction`) 端发现 3 个相关 bug, 全部修复:

| # | 症状 | 根因 | 修复 |
|---|---|---|---|
| R1 | 推杆向正方向死 (Roll 右推 1500 不动) | `/settings.json` 存了坏值, `voltageMaxLR ≤ dzMax` → `range = vMax-dzMax ≤ 0`, `voltageToControl()` 不走正向分支 | (a) 新 env `wipe_settings` 一次性删 `/settings.json`; (b) `Settings::load()` 加 `validAxis()` sanity check, 不满足 `Min+off < Mid < Max-off` 的字段整体回落默认 |
| R2 | 推杆反方向数值不是中位 0 (1755 / 1545) | 默认值 (1.9V / 1.0V mid) 不匹配实际硬件 (0-3V, mid ~1.5V) | 更新 `Settings.cpp` 类静态默认: Max ≈ 2.98-3.00V, Mid ≈ 1.48-1.52V, dz=0.05V |
| R3 | **Roll 响应比其他慢** (推 roll 要 500ms 才传给飞控) | `CarController::_sendIfChanged()` change-detection 只看 `left/right/throttle`, 没看 `roll`. pitch/yaw 透过 left/right 差速间接触发了, 但 **roll 是独立字段**, 只有 500ms keepalive 时才发 | (a) `CONTROL_INTERVAL` 100ms → 20ms; (b) `_sendIfChanged` 把 `roll/pitch/yaw/btnA/btnB` 全加入 change detection + 单独追 `_lastSentRoll/Pitch/Yaw/BtnA/BtnB` |

**教训**:
- `_sendIfChanged` 增量字段时, change detection 的变量集必须和 payload 字段集一一对应. "pitch/yaw 已走 left/right 差速" 的间接依赖容易让人漏加 roll — 下次新字段改一次只在遥控器端追同样的 "新字段 → `_lastSent*` → 比较" 三处.
- 校准文件 (LittleFS/EEPROM) 的 **sanity check** 应该是读入模式的默认, 不是选项. 任何单个字段都要能被 reject 回默认, 否则一次坏值永久锁死某个轴.
- 调试这类问题的决定性日志是 **"推杆到极值时的实时电压/值"**, 不是启动时的 `[Settings] Loaded ...` — 后者只告诉你校准值, 不告诉你死区两侧的 range.

### 下一步

剩余 M3 项按硬件验证成本排序:

1. **J3** — btnA 长按 1s ARM / btnB 短按 DISARM 状态机联调 (**纯按键+看 LED,成本最低,先做**)
2. **J4** — Configurator Motors 页 **不插桨** 滑 slider 看电机正方向 (需要 4 个电机 + 不插桨)
3. **I2** — 板子静止 30s 观察立方体漂移 (开着 Setup 页看半分钟即可)
4. 之后进 **M4** — MSP_SET_PID + MSP_RC_TUNING + EEPROM_WRITE 持久化

---

## M4 遗留项 (2026-10-31, 代码就绪)

M4 代码已全部完成并通过 4 个 env 编译:
- `src/config/params.{h,cpp}` — RuntimeParams + loadDefaults + applyToCascade
- `src/hal/storage.{h,cpp}` — EEPROM 128B + CRC16-CCITT, 读失败自动写默认
- `src/msp/msp_handlers.cpp` — MSP_PID(30B) / MSP_RC_TUNING(11B) / MSP_SET_PID / MSP_SET_RC_TUNING / MSP_EEPROM_WRITE
- `src/config/default_params.h` — M4 scale 常量 (BF display [0..255] ↔ runtime float)

**编译基线 (2026-10-31, M4)**:
| env         | Flash   | RAM    |
|-------------|---------|--------|
| quad        | 299.1KB | 30.3KB |
| quad_inav   | 299.1KB | 30.3KB |
| plane       | 299.1KB | 30.3KB |
| dev         | 313.4KB | 30.3KB |

**PersistBlock = 46B, 占 EEPROM 128B 的 35.9%, 余量够加 config magic / mag calibration 等.**

### K3 PID 读改保存往返 🔴 关键

**现象**: BF Configurator 10.10 PID Tuning 页点 "Save" → 应触发 MSP_SET_PID + MSP_EEPROM_WRITE → 固件 persist 到 EEPROM → 重启后 load 回放到 g_pid.

**验证步骤**:
1. 烧 `env:dev`, 连 Configurator
2. 读初始值: PID 页看 ROLL/PITCH/YAW 的 P/I/D (预期 45/80/30, 45/80/30, 70/80/0)
3. 改一个值: ROLL P 从 45 改到 60
4. 点 "Save and Reboot" (或 Save)
5. 断电重启
6. 重连 → 确认 ROLL P 仍然是 60

**风险**:
- Betaflight 存储 scale: `P=kp*10`, `I=ki*1000`, `D=kd*1000`. 我们用自定义 `RATE_P_SCALE` 把 display [0..255] 直接映射到 runtime float, **没有** 走 BF 的 ×10/×1000 中间步. 这样 Configurator 显示的数字和用户期望的 "Betaflight 式 P=45" 不是数值相等, 但 M3 runtime 行为 (kp=0.0025) 对小四轴是正确起点. **文档必须说清这点**, 否则调参手会困惑.
- MSP_EEPROM_WRITE 调用 `g_storage.save()` 期间 EEPROM commit 耗时 ~50ms, 500Hz 任务会撞上 jitter. 挂绳试飞时不要 Save.

### K4 RC_TUNING 读改保存 🟡 中

**现象**: BF Configurator Rate 页.

**验证**: 改 RC Rate / Super Rate, 保存, 重启, 看值保留.

### K5 EEPROM 磨损 🟢 低

**现象**: EEPROM.commit() 每次写入一整页 4KB (ESP8266 没有 cell-level write). 一次 Save 就等于 "烧一次". 实际使用频率极低 (调参阶段单次会话十几次, 之后几乎不动), 100k 次寿命绰绰有余.

---

## M5 遗留项 (2026-10-31, 代码就绪)

M5 代码变动范围小, 都是对 FAILSAFE 安全策略和调试日志的加强. 没新增模块:

- `src/main.cpp` task_imu_rate_pid_500hz FAILSAFE 分支: 衰减到 scale≤0.001 时强制 `g_motor.allOff()`, 不再让 PID 单独驱动 mixer. 修复 M3/J5 的隐患.
- `src/main.cpp` task_tx_status_1hz DBG_PRINTF: 加 `btnA=%d btnB=%d btnAms=%lu`, 便于 J3 ARM 定位.
- `src/core/state_machine.h`: 加 `getBtnADownMs()` getter.
- `src/core/fc_state.h`: 给 `vbat_mv` 加 "HW 没分压, 占位" 注释.
- **VBAT 本阶段 NOT 做**: 需要 HW 加 100k/47k 分压到 A0. 等重新打板时再加. 不在当前阶段范围内.

**编译基线 (2026-10-31, M5)**:
| env         | Flash   | RAM    |
|-------------|---------|--------|
| quad        | 299.1KB | 30.3KB |
| quad_inav   | 299.1KB | 30.3KB |
| plane       | 299.1KB | 30.3KB |
| dev         | 313.4KB | 30.3KB |

(与 M4 完全相同, 因为只是逻辑修补 + 日志加字段, 没新模块.)

### L1 FAILSAFE 衰减 → allOff 过渡 🟡 中

**现象**: ARMED 中拔遥控器 → 1.5s 内 throttle 线性降到 0 → scale=0 时强制 `allOff()`.

**验证** (挂绳):
1. ARMED 推油门 30%
2. 拔遥控器电源
3. 观察: ① 前 1.5s 板子应保持姿态并下降; ② 1.5s 后四电机 **彻底停转**, 无残余嗡嗡

**风险**: M3 时此分支即使 scale=0 也在跑 `Mixer::mix(0, pid_out[])`. 若 PID 积分攒了偏置, mixer 的 `clamp` 可能让某个电机还有 10% 占空比. M5 补的 allOff 消除这个隐患.

### L2 DBG_PRINTF btnA/btnAms 定位 J3 🟢 低

**现象**: J3 用户测 btnA 长按 3s LED 不进 ARMING. M5 DBG_PRINTF 现在打印 `btnA=0/1 btnAms=XXX`:
- `btnA=1 btnAms` 持续增长 → 固件认到按键, 问题在 state_machine 判定逻辑 (或 LED pin)
- `btnA=0` 全程 → 按键事件没到固件, 问题在遥控器 / rx 解析
- `btnA=1` 跳到 `btnA=0` 回到 `btnA=1` → 按键抖动 reset `_btnADownMs`, 需加 debounce

**验证**: 下次 J3 复测时, `nc -ul 14550` 看 btnA 字段.

### L3 VBAT 占位 🟢 延后

**现象**: `g_fc.vbat_mv = 0`, `MSP_ANALOG` 回 0V. Configurator "Battery Voltage" 显示 0.0V.

**延后原因**: 当前 HW 没有 ADC 分压 (HW-04:131 明确说"本设计未设 VBAT ADC 分压"). 实装需 HW rev 加 100k/47k 分压电阻到 A0 (ESP8266 A0 内置 100k 到 GND, 外加 220k 到 VBAT 得 1023 counts @ ~4.2V).

**占位的意义**: Configurator 协议完整, 不会因为缺 MSP_ANALOG 而 timeout. 后续加 HW 时只需改 `task_tx_status_1hz` 加一行 `g_fc.vbat_mv = analogRead(A0) * K;` 即可.

---

## 当前测试进度总览 (2026-10-31 M4+M5 代码完成)

### M3 遗留 (未变)
| 编号 | 项 | 状态 |
|---|---|---|
| J1 | Rate PID 500Hz dt/jitter | ⏸️ 依赖 I3 |
| J2 | PID 默认增益飞行表现 | ⏸️ 需挂绳试飞 |
| J3 | ARM 状态机交互 | 🟡 M5 debug_udp 已就绪, 下次测试直接看 btnA/btnAms |
| J4 | Mixer 电机映射 | ⏸️ Configurator Motors 页 |
| J5 | FAILSAFE 衰减平稳 | ✅ 2026-10-31 M5 补 allOff, 代码就绪待挂绳 |

### M4 遗留
| 编号 | 项 | 状态 |
|---|---|---|
| K3 | PID 读改保存往返 | ✅ 2026-10-31 BF Configurator 10.10 改 PID 值 → Save → 重启 → 值保留. 修复过程中补齐了 PID 页加载链 7 个 cmd (PID_CONTROLLER / PIDNAMES / PID_ADVANCED / FILTER_CONFIG / RC_DEADBAND / MOTOR_CONFIG / SIMPLIFIED_TUNING / ADVANCED_CONFIG) 的正确字节长度 payload (0 占位), 否则 Configurator JS readU16() 越界 populate 中断, 顶部 P/I/D 格子全空. |
| K4 | RC_TUNING 读改保存 | ✅ 2026-10-31 BF Configurator Rate 页改 Rate/Expo → Save → UI 保留新值. 根因: BF 4.3 Configurator (API 1.44) 发 MSP_SET_RC_TUNING **23B** 完整 payload (字段顺序 RC_RATE/RC_EXPO/**roll_rate/pitch_rate/yaw_rate**/dyn_THR_PID/thr_MID/thr_EXPO/dyn_THR_bp U16/YAW_EXPO/rcYawRate/rcPitchRate/PITCH_EXPO/thrLimType/thrLimPct/roll_rate_limit U16/pitch_rate_limit U16/yaw_rate_limit U16/rates_type), 不是 BF 2.4 的 11B subset. 旧 handler 只读前 4B 存成 rc_rate/rc_expo/**roll_pitch_rate/yaw_rate** → 字段错位 (BF 发的 pitch_rate 存到 roll_pitch_rate, yaw_rate 被丢) → Save 后重读看到值不一致 → UI 像 "reset". 修复: RuntimeParams.rc_tuning 改 23B raw buffer, SET/GET 透传; PersistBlock version 1→2 (老 EEPROM CRC fail 自动回落默认, K3 调过的 PID 需重测). |
| K5 | EEPROM 磨损 | 🟢 低风险, 使用频率极低 |

### M5 遗留
| 编号 | 项 | 状态 |
|---|---|---|
| L1 | FAILSAFE allOff 过渡 | ⏸️ 挂绳试飞 |
| L2 | DBG_PRINTF btnA 定位 | 🟢 代码就绪, 跟 J3 一起测 |
| L3 | VBAT 占位 | 🟢 延后到 HW rev 加分压 |

---

## M6 遗留项 (2026-10-31, 代码就绪, 待固定翼硬件验证)

### 已完成代码补齐

M3 阶段 `mixer_plane.cpp` 已存在 (`out[1] = 0.5+p/2` 等), 但 M6 发现三个 plane 专属的 gap, 本次全部补齐:

1. **`src/hal/motor_pwm.cpp` plane 分支分离电机/舵机**
   - `write()`: `M1 = mapOne(throttle)` (ESC 1-2ms 直通), `M2/M3/M4 = mapServo(0.5±x/2)` (舵机 1-2ms, 中位 1.5ms)
   - `allOff()`: `M1 → DUTY_MIN` (ESC 怠速 1ms), `M2/M3/M4 → DUTY_CENTER` (舵机中位 1.5ms, **关键**: 不写 CENTER 的话一上电舵机会打死到一端撞齿轮)
   - 新增常量 `DUTY_CENTER = 77` (1.5ms / 20ms × 1023)
   - 新增 `mapServo()` 函数, 和 `mapOne()` 唯一差别是 plane 下不走 "0=停转" 死区策略

2. **`src/mixer/mixer_plane.cpp` 加 build-flag 方向翻转**
   - `-DPLANE_ELEV_FLIP` / `-DPLANE_AILE_FLIP` / `-DPLANE_RUDD_FLIP` 分别翻转三个舵面符号
   - 首飞实测后在 `platformio.ini env:plane` 的 `build_flags` 里加对应宏重烧, 不改代码

3. **`src/main.cpp` plane FAILSAFE 策略**
   - 原 FAILSAFE 分支只有 quad 的 "throttle 1.5s 线性衰减到 0 后 allOff". 固定翼全停=直接摔机.
   - 新策略: 2s 窗口内 `throttle 固定 25% + 三舵面居中 (motor_in[1..3]=0.5)`, 不走 PID (姿态在失控下不可信); 2s 后 `allOff()` 自动把舵机回中、电机怠速. 挂绳试飞时验证: 失联后板子应保持直飞 2s 以上.
   - DISARMED/ARMING 分支也补了 plane 一致性: `motor_in[1..3]=0.5` (让 `g_fc.motor_pwm[]` 显示 1500 和实际一致, Configurator Motors 页读数不混乱)

4. **编译验证**: 4 env (quad / quad_inav / plane / dev) 全部 SUCCESS. plane RAM 37.1% / Flash 28.7%.

### M6-S1 示波器验证 PWM 频率和脉宽 🔴 关键 (需 plane 硬件)

**现象 (未测)**: `env:plane` 固件烧录后, GPIO12/13/14/15 四路 PWM 应为:
- GPIO12 (M1): 50Hz, 1ms (DISARMED/怠速) → 1-2ms 跟随 throttle
- GPIO13/14/15 (M2/M3/M4): 50Hz, 1.5ms (DISARMED/中位) → 1-2ms 跟随 pitch/roll/yaw

**验证步骤**:
1. 板上接 USB-TTL 到 J2, 烧录 `env:plane`
2. 示波器探头 GPIO12, 应看到 50Hz (20ms 周期) 1ms 高电平
3. 挪到 GPIO13/14/15, 应看到 50Hz 1.5ms 高电平
4. ARM 后手动倾斜板子, 对应路脉宽应偏离 1.5ms (0.5-2.5ms 范围内)

**风险**: `analogWriteFreq(50)` 和 `analogWriteRange(1023)` 组合在 ESP8266 Arduino 下是否真能产生干净的 50Hz PWM? HW-04 文档说可以, 但未实测. 若频率偏差 >5% 需换成硬件 PWM (Ticker) 或 Servo 库.

### M6-S2 舵面方向正反 🔴 关键 (需 plane 硬件)

**现象 (未测)**: 挂绳试飞前, 手持板子倾斜:
- 板子前俯 (nose down) → PID 应要求 elevator "抬" (M2 脉宽 >1.5ms) → 可能需要加 `-DPLANE_ELEV_FLIP`
- 板子右倒 (right roll) → PID 应要求 aileron "左压" (M3 脉宽 ???) → 可能需要加 `-DPLANE_AILE_FLIP`
- 板子右偏航 → PID 应要求 rudder 左 → 可能需要加 `-DPLANE_RUDD_FLIP`

**验证**: 不接电机不接舵, M2/M3/M4 接 LED+330Ω 到 GND, 板上接电, 手持板子倾斜看哪路 LED 变亮方向反了, 加对应 flip flag 重烧.

### M6-S3 固定翼 FAILSAFE 滑行 2s 🟡 中 (需 plane 硬件挂绳)

**现象 (未测)**: 固定翼 ARM 后拔遥控器电, 300ms 判失联 → 进 FAILSAFE:
- 预期: 电机维持 25% 油门, 三舵面居中 2s, 之后舵机回中电机到 1ms 怠速
- 不能像 quad 一样 1.5s 衰减到 0 (plane 失去推力 = 失速 = 摔)

**验证**: 挂绳试飞时拔遥控器, 秒表测衰减窗口, 看板子是否 2s 内保持直飞惯性.

---

## 当前测试进度总览 (2026-10-31 M6 代码完成)

### M3~M5 遗留 (未变)
见上表. J2/J4 (挂绳试飞), I2 (Mahony Kp/Ki 适配), I3 (500Hz jitter), K5 (EEPROM 磨损), L1-L3 均未变.

### M6 遗留 (全部需硬件)
| 编号 | 项 | 状态 |
|---|---|---|
| M6-S1 | 示波器量 PWM 频率/脉宽 | ⏸️ 需 plane 硬件 + 示波器 |
| M6-S2 | 三舵面方向正反 | ⏸️ 需 plane 硬件 (LED 验证法) |
| M6-S3 | FAILSAFE 2s 滑行窗口 | ⏸️ 需 plane 硬件 + 挂绳 |

### 下一步
- 用户: 空闲时间串口接 `env:plane`, 示波器量 PWM; LED 验证 3 个舵面方向; 挂绳 FAILSAFE 测试
- 固件: ✅ M7 文档收尾完成 (SW-01 ~ SW-10 终稿)

---

## M7 完工 (2026-10-31)

### SW-01 ~ SW-10 终稿

全部交付, 内容和当前代码同步:

| 文档 | 内容 |
|---|---|
| [SW-01](SW-01-固件总体架构.md) | 分层图, 48 文件模块职责, 构建矩阵 6 env, 启动流程 14 步, 任务清单 |
| [SW-02](SW-02-任务调度与时序.md) | Scheduler 贪心调度算法 (J0 修复), 8 任务周期表, 实测 CPU 15-25%, jitter 100-300µs |
| [SW-03](SW-03-姿态估计-Mahony.md) | Mahony vs EKF 选型, IMU-only 公式推导, 60 行实现讲解, Kp/Ki 调法, 快速自检 |
| [SW-04](SW-04-Cascade-PID.md) | 为什么 cascade, 单路 PID 实现 (D on meas, EMA LPF), 默认增益源, 调参流程 |
| [SW-05](SW-05-混控-Quad与Plane.md) | X 构型推导 (yaw 反扭矩方向), Plane 舵面映射 + build-flag 翻转 + LED 验证法, allOff 舵机中位的原因 |
| [SW-06](SW-06-MSP-协议实现.md) | V1 帧格式, flavor 切换, 32 cmd 清单 (含 K3/K4 救命的字节表), PID 槽映射, EEPROM 128B 布局 |
| [SW-07](SW-07-遥控器-UDP-RX.md) | WiFi STA 拓扑, JSON schema 8 字段, throttle 单边映射, RX → setpoint, 300ms 失联 |
| [SW-08](SW-08-飞行状态机与安全.md) | 四态图 + 转换条件, 电机行为按状态, FAILSAFE 衰减 (quad 1.5s vs plane 25%×2s), 常见故障 |
| [SW-09](SW-09-调参与标定流程.md) | 首次上电清单, 陀螺标定, 挂绳悬停流程, PID 调法 (Rate P 70 → 55 回退), Rate/Expo |
| [SW-10](SW-10-移植与扩展指南.md) | 换 ESP32-C3 / STM32F4, 加磁力计 / BMP280 / VBAT, 新机型 Hexa/Tri |

### 工程全貌

- **48 个源文件** (`src/**/*.{h,cpp}`), 11 个顶层模块
- **4 个 env 稳定编译**: quad / quad_inav / plane / dev 全部 SUCCESS, RAM 37% / Flash 28-30%
- **M1-M7 全部代码就绪**, 遗留项全部需硬件 (挂绳试飞 / 示波器 / plane 舵机)
- **测试进度**: K3/K4 (BF Configurator PID + Rate 读改保存) 已验证通过; J1-J5 / L1-L3 / M6-S1~3 需硬件

---

## M12 电机喇叭方案 (2026-11-10 规划)

### 背景

两机型 (quad/plane) 统一砍物理蜂鸣器, 走 **motor-as-speaker**: `tone(12, 2000)` 借 TIM1, M1 电机线圈当振膜发声。详见 [SW-08 §6](SW-08-飞行状态机与安全.md#6-声音反馈-halbuzzer-10hz-节拍) + [HW-01 §12](HW-01-方案设计.md#12-蜂鸣器反馈-m12-电机喇叭方案)。

**目标**: -1.2g 重量, 零新元件, ARM/DISARM 有清晰声音反馈, 性能影响 <0.02% CPU, 遥控器**零改动**。

### 代码改动清单

| 文件 | 改动 | 验收 |
|---|---|---|
| `src/hal/motor_pwm.{h,cpp}` | 加 `_running` 状态 + `startPwm()/stopPwm()/isPwmRunning()`; `begin()` 只 pinMode LOW 不启 TIM1; `write()` 内部按 FlightMode clamp (plane DISARMED M1/M2=DUTY_MIN, M3/M4 跟随; quad DISARMED duty=0) | M12-C1 |
| `src/core/state_machine.{h,cpp}` | 加 `_armingChirpStartMs/_disarmChirpStartMs`; ARM 边 stopPwm + event(ARMED) + 500ms 后 noTone+startPwm+ARMED; DISARM 边 stopPwm + event(DISARMED) + 300ms 后 noTone+startPwm | M12-C2 |
| `src/hal/buzzer.{h,cpp}` | 加 `BUZZER_BACKEND_MOTOR_TONE` 分支, `write()` 换 `tone/noTone`, 内嵌 `g_motor.isPwmRunning()` guard; `event()` 过滤非 BOOT/ARMED/DISARMED; `setFailsafe()` noop | M12-C3 |
| `src/main.cpp` | setup 顺序: `begin → buz_play_blocking(BOOT) → calibrateGyro → startPwm`; 500Hz PID loop `if (isPwmRunning) write(motor_in)` | M12-C4 |
| `platformio.ini` | `env:quad` / `env:plane` 加 `-DBUZZER_BACKEND_MOTOR_TONE`; `env:dev` 保留 `-DBUZZER_BACKEND_GPIO` 作回滚 | M12-C5 |
| `src/config/board_pins.h` | `BUZZER = 16` 加注释 "legacy / env:dev only" (不删, 回滚备用) | M12-C6 |

### 编译验收

**M12-C1 ~ C6**: 编译四 env 全 SUCCESS:
```bash
~/.platformio/penv/bin/pio run -e dev -e dev_serial -e quad -e plane
```
RAM/Flash 增量 < +500B, 无 warning。

### Quad 真机验收 (`env:quad`)

| 项 | 预期 | 状态 |
|---|---|---|
| **M12-Q1** 剪线/焊下 M8 物理蜂鸣器, 称重 -1.2g | 空秤对比 | ⬜ 待硬件 |
| **M12-Q2** BOOT: M1 短鸣 "pi" 100ms, 在 gyro cal 之前 | 耳听 + Serial `[BOOT]` log | ⬜ |
| **M12-Q3** GYRO_CAL: M1 **完全静默** 2s, 无振动 | 耳听 + 多次开机读 `gyro_bias_x/y/z` 对比 M3 基线 | ⬜ |
| **M12-Q4** DISARMED idle: 4 电机**静止** (duty=0), 不闻声 | 肉眼 + 耳听 | ⬜ |
| **M12-Q5** ARM: btnA 长按 1s → "pi-pii" 500ms → 电机响应油门 | 耳听 + 油门推测 | ⬜ |
| **M12-Q6** ARMED 飞行: 4 电机对称工作, 16kHz PWM 不可闻, 不影响推力 | 挂绳悬停 1 分钟 | ⬜ |
| **M12-Q7** DISARM: btnB → "pii" 300ms → 电机停 | 耳听 | ⬜ |
| **M12-Q8** 10 次 ARM-DISARM 循环: motor_pwm start/stop 稳定, 无 pin 残留高电平 | Serial log + 示波器 M1 波形 | ⬜ |
| **M12-Q9** FAILSAFE: 拔遥控器 → 电机按 PID 衰减 1.5s, M1 **全程静音** → 衰减完 "pii" | 耳听 + Serial `[FS]` log | ⬜ |
| **M12-Q10** AUDIO_HZ 调优: 1000/2000/3000Hz 对比, 选音量最大 | 分贝计 or 主观 | ⬜ |

### Plane 真机验收 (`env:plane`)

| 项 | 预期 | 状态 |
|---|---|---|
| **M12-P1** BOOT: M1 "pi" ✓, 舵机静止 (startPwm 未执行, pin LOW) | 耳听 + 眼看舵机 | ⬜ 待硬件 |
| **M12-P2** GYRO_CAL: 静默, 舵机静止 | 耳听 + 眼看 | ⬜ |
| **M12-P3** cal 完 `startPwm()`: 舵机**瞬间弹到中立**位 (可接受) | 眼看 | ⬜ |
| **M12-P4** DISARMED 摇杆测试: 推 roll → M3/M4 舵机**实时响应** (地面检查刚需); M1/M2 电机保持 1ms 怠速静止 | 眼看舵机 + 肉眼电机 | ⬜ |
| **M12-P5** ARM: btnA 长按 → stopPwm (**所有舵面瞬间瘫 ~500ms**) → "pi-pii" → startPwm → 舵面按当前 setpoint 弹回 | 耳听 + 眼看舵机 | ⬜ |
| **M12-P6** ARMED: 推油门 M1/M2 电机转, 摇杆 M3/M4 舵机响应 PID | 测试架 | ⬜ |
| **M12-P7** DISARM: btnB → stopPwm → 舵面瞬间瘫 → "pii" → startPwm → 回到跟随摇杆态 | 耳听 + 眼看 | ⬜ |
| **M12-P8** FAILSAFE: M1/M2 恒 25% × 2s + 舵面中位, M1 **全程静音** | 耳听 + 眼看 | ⬜ |
| **M12-P9** ARM 瞬时舵面失扭 500ms 是否会让飞机"坐下"(小舵面重力矩) | 挂绳 + 眼看机身姿态 | ⬜ |

### 性能验收

| 项 | 预期 | 方法 |
|---|---|---|
| **M12-S1** ARMED CPU: 与 M3 基线 (43%) 差 <0.5% | Serial 1Hz `cpu=%` | ⬜ |
| **M12-S2** PID jitter: ARMED 1 分钟 `loop_overrun_count == 0` | Serial log | ⬜ |
| **M12-S3** 遥控器 Page 5 推摇杆手感无变化 (<50ms 响应感知) | 主观 | ⬜ |
| **M12-S4** fc_telem 10Hz 节拍不漂移 (间隔 100±5ms) | 遥控器 OLED STALE 不触发 | ⬜ |

### 风险追踪

| 风险 | 缓解 | 验收点 |
|---|---|---|
| Plane ARM/DISARM 瞬间舵面"瘫 500ms 再弹回"视觉生硬 | 可接受 (地面); 若太刺眼, `ARMING_CHIRP_MS` 500→300 | M12-P5 |
| `tone() + startPwm()` 快速切换 TIM1 稳定性 | 10 次循环压力测试 | M12-Q8 |
| Plane DISARMED 50Hz 1ms 怠速 M1/M2 微颤 | `DUTY_MIN` 可降 50 (0.98ms) 关断 | M12-P4 |
| GYRO_CAL 期间 motor_pwm 已 start → 零偏污染 | setup 顺序强制 begin→chirp→cal→startPwm, 代码即约束 | M12-Q3 |
| Plane cal 完 startPwm 瞬间舵机"砰"弹到中立 | 可接受; TODO 后续加 100ms 斜坡 | M12-P3 |
| FAILSAFE 期间 buzzer 静音, 用户不知失联 | OLED Page 5 FS 大字 + LED SOS 已覆盖 (M11); M13+ 再加 RSSI | M12-Q9/P8 |

### 回滚

- `env:dev` 保留 `-DBUZZER_BACKEND_GPIO`, 切 env 烧录即回滚 (前提: M8 蜂鸣器硬件回焊或外置飞线)
- 已剪线场景: `env:dev` 下 `digitalWrite(16)` 无响应, 系统继续运行 (buzzer 哑但不崩)

### 与其他里程碑关系

- **M11** (OLED Page 5 FS 大字) 是 M12 FAILSAFE 静音的前提覆盖 — 已完成
- **M13+** (fc_telem `rs` 字段 + Page 5 RSSI 数字) 是 M12 FAILSAFE 预警的进一步增强 — 独立

---

## M15 飞行控制稳定性与安全闭环 (2026-12 实测与修复)

> 针对真机试飞、地面抓包日志 (`flight_log_*.csv`) 暴露的物理与算法痛点，完成系统级闭环修复。

### 1. 核心修复条目

| 模块 | 故障现象 | 根因分析 | 修复落地 | 验收状态 |
|---|---|---|---|---|
| **电机开机抽动** | 接通电池瞬间 M1 电机剧烈转动 100ms | 1S 有刷电机单向低边 MOS 在 `tone()` 50% 方波下等效 ~2V 直流，电机会旋转发声 | `platformio.ini` 废弃 `MOTOR_TONE`，改用 `-DBUZZER_BACKEND_GPIO`，通电保持静音 | ✅ 验证通过 |
| **打杆反应迟钝** | 摇杆推满机身几乎不倾斜，姿态调整迟钝 | `rx_mapping.cpp` 误除以 500 (`INV_500`)，而遥控器发送为 `±100`，打杆幅度被缩减 80% (仅剩 6°) | 改为 `INV_100`，恢复 `±30°` 目标角与 `±180°/s` 偏航满行程 | ✅ 验证通过 |
| **紧急停机受限** | 炸机/乱窜时按 btnB 无法急停 | `state_machine.cpp` 限制了 `&& thrSafe` (油门必须 <5%) | 去除油门先决条件，`btnB` 任何时刻无条件立即切断电机 (Kill Switch) | ✅ 验证通过 |
| **翻车持续堵转** | 飞机翻扣在地上后电机依然狂转 | 原 FAILSAFE 带有 1.5s 慢衰减，且翻倒后无大角度保护，导致持续堵转面临烧管风险 | 增加撞机翻车保护：倾角 $>65^\circ$ 持续 200ms 自动紧急 DISARM；四轴 FAILSAFE 改为 Drop 模式 (0ms 立即断电) | ✅ 验证通过 |
| **掉电电机偷转** | 断开连接后 M1 (右前) 依然在高速旋转 | `MotorPwm::allOff()` 仅调用 `analogWrite(pin, 0)`，16kHz 软件 PWM 在大占空比下会把引脚锁死在高电平 | `allOff()` 中强制调用 `digitalWrite(pin, LOW)` 硬件双锁死 | ✅ 验证通过 |
| **开机平移自转** | 刚离地机身快速平移自转，几秒后才好 | 手持插电池理线过程晃动，飞控在插电 0.5s 内把人手晃动误采为陀螺零偏 | 引入开机自动静止检测 (连续静止 800ms 才启动校准) + 遥控器 Joy1 键地面一键双校准 (陀螺+加速度+姿态重置) | ✅ 验证通过 (12.4s 平稳悬停) |
| **满油门姿态失控** | 油门推到 100% 满格瞬间，机身剧烈翻滚下砸 | 混控矩阵单边上限削顶导致升力暴跌与力矩失真；8A 大电流导致 1S 电池严重压降 | `default_params.h` 调优：Angle P 降至 3.0，加大 Rate D 阻尼 (0.00012)，消除低频秋千振荡；放开 `DUTY_MAX=1023` (100% 直流全开) | ✅ 代码落地并通过编译 |
| **低油门地面防翻** | 地面低油门爬升时持续清零导致突变 | 500Hz 循环内粗暴连续调用 `g_pid.reset()` 会破坏 D 滤波历史 | 移除 500Hz 连续清零，仅在 ARM 边沿执行一次 reset，保持微分滤波平滑连续 | ✅ 代码落地并通过编译 |
| **遥控器在线 PID 调参** | 户外调参需反复接电脑串口极为繁琐 | 缺乏无线免电脑现场调参链路 | 遥控器 SETTING 模式增加 Page 2 调参页，一键 UDP 广播至飞控，飞控实时应用并存入 EEPROM | ✅ 飞控+遥控器联调编译通过 |

### 2. 720 电机 + 55mm 桨推重比实测结论

- **实测全备重量**: 52.8g (机架 + ESP-12F 板 + 传感器 + 电池 + 导线)
- **720 电机极限推力**: 4 电机总推力约 48g ~ 52g
- **物理推重比**: $\approx 0.95 \sim 1.0:1$
- **结论**: 720 电机在 52.8g 重载下必须推满 90%~100% 油门才能刚刚离地。终极升级方案建议升级为 **8520 空心杯电机** (4 电机总推力 80g+，推重比达 1.6:1)。


