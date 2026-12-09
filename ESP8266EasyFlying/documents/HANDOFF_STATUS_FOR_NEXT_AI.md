# ESP8266 微型四轴飞控与多功能遥控器工作交接文档 (Handoff Document)

> **创建日期**：2026-12-09  
> **文档用途**：全面记录当前工程的硬件参数、架构设计、已解决的技术突破、最新代码修改点以及下一步调优方向，供后续 AI 助手或开发者无缝衔接继续工作。

## 最新更正：2026-12-09 IMU / 俯仰混控方向修复

### 最新待部署版本：0.3.2-diag

用户要求扩大诊断数据，并明确要求控制飞控 CPU 开销。已实现：5Hz 固定 252B RAM 记录、64 帧约 12.8 秒环形缓冲；仅 DISARMED 时向 UDP 8268 回传，飞行期间无诊断网络发送/JSON 格式化。新脚本在 Ctrl+C 时将延迟诊断合并进 CSV，并保留原始 JSONL。测试和 quad/plane 编译通过；此诊断版本尚未烧录。结束测试必须先解除武装，等待约 5 秒回传再停止记录。

使用与字段说明：[FLIGHT_DIAGNOSTICS.md](FLIGHT_DIAGNOSTICS.md)。新增实机开销指标包含采集耗时、基础遥测耗时、控制周期峰值/超时次数。

### 后续实机记录（20:53:18）

用户已确认烧录修复版、只推油门，肉眼现象为“晃来晃去”。相同 40%～55% 油门区间内，pitch 为 +2.1°～+9.0°，但 yaw 从约 56° 增至 130°；随后 60%～100% 油门下 roll/pitch 明显变大。需要继续区分实际偏航、电机转向/编号、磁场干扰及地面积分；不能把离线方向测试通过视为实飞稳定。

最新分析：[FLIGHT_LOG_ANALYSIS_20261209_205318.md](FLIGHT_LOG_ANALYSIS_20261209_205318.md)。下方“尚未烧录”是修复完成时的历史状态，已由这次用户反馈更新。

**以下更新优先于本文后面的历史状态描述。** 用户已确认 MPU6050 **X 正向前、Y 正向左**，对应右手系 Z 正向上（FLU）。

- 修复了只翻 `accel_x` 而不变换 gyro 的坐标不一致；现在加速度和陀螺同轴直通。
- 修复了 Quad pitch 混控方向：正 pitch 表示下俯力矩，后电机加、前电机减；机头下俯时 PID 负输出使前电机相对加速，形成负反馈。
- UDP yaw 输入的“右转为正”在 RX 边界转为内部 FLU 负值。遥测 pitch 正值现表示下俯，遥控器 pitch 尺同步调整为正值向下。
- 固件版本 `0.3.1-FLU`，EEPROM **V7**：V6 迁移保留用户 PID/RC 参数、roll 零偏，pitch 零偏自动反号一次。V3～V5 延续默认 PID 升级策略，并转换 pitch 零偏。
- 回归测试（实际驱动→姿态→PID→混控、三轴角速度阻尼、RX、存储迁移）通过；飞控 quad/plane、遥控器 esp12e 编译通过。**尚未烧录或实机验证。**
- 早先“已解决所有翻车”“底挂电池必然导致 1.5Hz 钟摆”“低油门积分已完全解决”的表述不可当作实机结论。非零低油门积分、磁干扰仍需按日志分析继续验证。

修复细节和拆桨检查方法：[IMU_BODY_AXES_FIX_20261209.md](IMU_BODY_AXES_FIX_20261209.md)。
原始日志分析：[FLIGHT_LOG_ANALYSIS_20261209_202513.md](FLIGHT_LOG_ANALYSIS_20261209_202513.md)。

---

## 一、项目环境与工程路径

* **飞控工程路径**：`/Users/I326432/Documents/PlatformIO/Projects/ESP8266EasyFlying`
  * 核心芯片：ESP8266 (ESP-12F, 160MHz)
  * 姿态传感器：MPU6050 (I2C 0x68)，Mahony 姿态解算
  * 辅助传感器：BMP180 (气压高度/升降率), QMC5883L (磁力计)
  * 执行机构：4 路 AO3400 N-MOS 低边驱动 720 空心杯有刷电机，55mm 正反桨 (X 构型)
  * 电源系统：1S 锂电池 (3.7V 标称, 4.2V 满电)，底挂式 (Bottom-Mount)
  * 全备重量：52.8g (推重比约 1.0:1 临界悬停)
* **遥控器工程路径**：`/Users/I326432/Documents/PlatformIO/Projects/RemoteController_TwoWheel_8266_direct_multiFunction`
  * 核心芯片：ESP8266 (ESP-12E, 80MHz)
  * 交互界面：0.96 寸 OLED (SSD1306, 128x64, I2C 0x3C)
  * 模拟采集：ADS1115 16位 ADC (采集 Joy1 UD/LR, Joy2 FB/Turn)
  * 物理开关与按键：GPIO16 (模式切换 USE/SET)，GPIO12 (Btn B), GPIO13 (Btn A), GPIO14 (Joy1 Btn / BtnC)
* **烧录波特率**：两端工程均已优化为 `upload_speed = 921600`（烧录仅需 3~4 秒）。

---

## 二、当前最新工作状态与技术突破 (Milestones)

1. **“飞机已经能够成功飞离地面”**：
   - 此前低空溜冰、电机迟滞及翻车问题已解决，推油门后机身已可顺利脱离地面进入空中。
2. **免接电脑在线调 PID 体系全部跑通**：
   - 遥控器端提供 Page 2 调参、Page 3 实时读取飞控板载参数，实现 `Read (确认) -> Edit (微调) -> Write (下发)` 完整闭环。
   - 调参步长已调整为精确的 **Step = 1**（右手摇杆 Joy2 上下推拉或左右拨动均为 $\pm 1$）。
3. **闭环通信安全防线完成**：
   - 遥控器与飞控之间建立了双向确认机制（`set_pid` $\to$ `pid_ack`，`get_pid` $\to$ `pid_data`）；
   - 严格安全防御：飞控在非 `DISARMED` 状态直接拒绝修改 PID，遥控器在 FC ARMED 时锁定调参；
   - 发送等待 ACK 期间，遥控器调参和按键重发彻底闭锁。
4. **防起飞暴翻机制（Anti-Windup）生效**：
   - 在 `main.cpp` 中，油门归零待机（`s_throttle_norm <= 0.02f`）时每帧强制执行 `g_pid.reset()`，清空积分与历史误差，杜绝待机期间微小倾角误差累积引发离地瞬间暴翻。
5. **混控动态平移（AirMode Dynamic Shift）已修正**：
   - 仅在满油门超出 1.0 时等比下拉基础油门（保全姿态控制差动优先）；
   - **彻底删除了之前在 `min_motor < 0` 时强拔整体油门的严重 Bug**（此 Bug 曾导致低油门下电机异常狂转、自发暴冲猛飞）。

---

## 三、最新基准参数配置 (EEPROM V6)

针对这台 **52.8g 底挂电池（重心偏下，自带物理钟摆效应）** 的微型机，最新柔化基准如下：

| 参数名称 | 遥控器显示值 (Disp 0..255) | 实际运行时物理值 | 调节目的与物理特性 |
|:---|:---:|:---:|:---|
| **Angle P** | **18** (旧值 25) | **1.62** $\text{s}^{-1}$ | 大幅软化外环，消除底挂电池 1.5Hz 钟摆大超调与前倾暴冲 |
| **Rate P**  | **38** (旧值 45) | **0.0021** | 内环温和收敛，消除电机低空无端尖叫与机械震颤 |
| **Rate I**  | **60** (旧值 80) | **0.0225** | 收紧积分累积速率，防止气流扰动下 I 项过度累加导致单向漂飞 |
| **Rate D**  | **48** (旧值 38) | **0.000128** | 加重空气制动阻尼，按住机身回平动作，死死抑制超调摇摆 |

*存储版本*：飞控 `storage.cpp` 已升级至 `VERSION = 6`。初次启动会自动将上述新基准写入 EEPROM，同时 **100% 自动继承用户此前标定好的水平安装零偏（`attitude_offset`）**。

---

## 四、遥控器全页面按键交互速查 (Button Summary)

### 1. 运行模式 (RUN MODE，开关置于 USE 端)

| 页面名称 | 页面内容 | **长按 B 键 ($\ge 500\text{ms}$)** | **短按 B 键 ($< 500\text{ms}$)** | **Button A 键** | **Joy1 摇杆下按 (BtnC)** |
|---|---|---|---|---|---|
| **Page 1: Run - 2WD** | 差速小车状态与轮速 | 翻到第 2 页 | 触发急停脉冲 (`btnB=true`) | 辅助控制 | 预留 |
| **Page 2: Run - Conn** | WiFi 连接状态与受控 IP | 翻到第 3 页 | 触发急停脉冲 (`btnB=true`) | 辅助控制 | 预留 |
| **Page 3: Run - Devs** | 设备注册中心列表 | 翻到第 4 页 | 触发急停脉冲 (`btnB=true`) | 切换设备 | 预留 |
| **Page 4: Run - Debug** | 硬件电压与按键测试 | 翻到第 5 页 | 触发急停；底行测试字样 `B:` 实时显示 `ON/--` | 底行显示 `A: ON/--` | 底行显示 `J1: ON/--` |
| **Page 5: Run - Fly** | 飞控姿态人工地平仪+遥测 | **循环翻回第 1 页**；<br>★ 空中翻页 100% 安全，绝不误停机！ | 🔴 **触发紧急停机 (Kill Switch)！**<br>瞬间向飞机发送急停指令断电，**屏幕绝不误跳页** | **长按 1 秒解锁 (ARM)**<br>飞机切入 ARMING/ARMED | 未解锁时**长按 3 秒**：<br>触发飞控地面一键双校准 (陀螺+加速度+姿态重置) |

### 2. 设置模式 (SETTING MODE，开关置于 SET 端，电机 100% 安全锁死)

> ★ **全遥控系统统一交互准则**：无论 RUN 还是 SETTING 模式，**长按 B 键 ($\ge 500\text{ms}$) 均为全局统一翻页**！

| 状态 / 页面 | 页面内容 | **长按 B 键 ($\ge 500\text{ms}$)** | **短按 B 键 (点按)** | **Button A 键** | **摇杆控制** |
|---|---|---|---|---|---|
| **Page 1: SETTING 1/3 RC** | 遥控器各摇杆电压与中位展示 | **翻到 Page 2 (调参页)** | **进入编辑菜单 (MENU)** | 无操作 (已在最外层) | 无操作 |
| **Page 2: SETTING 2/3 EDIT**| 飞控在线 PID 调参下发页 | **翻到 Page 3 (确认页)** | 当光标在 `[ SEND TO FC ]` 时：<br>👉 **触发无线下发** (限 DISARMED 态)：<br>1. 发送 `set_pid`，屏幕反白提示 `[ SENT! WAIT FC ACK ]`；<br>2. 等待 ACK 期间摇杆与按键彻底闭锁；<br>3. 收到飞控 `pid_ack` 确认存盘后显示 `[ FC CONFIRMED OK! ]` 并存入 LittleFS；<br>4. 若 2 秒未收到回复显示 `[ FC NO ACK / RETRY ]` | **撤销未发送修改 (Revert)**：<br>一键放弃本次摇杆微调，立即还原为上次保存的有效数值，屏幕提示 `[ REVERTED OK! (A) ]` | **Joy1 上下**：选择参数行<br>**Joy2 摇杆**：统一按 $\pm 1$ 步长精准增减数值<br>*(等待飞控确认或 FC ARMED 时摇杆自动闭锁)* |
| **Page 3: FC PID CONFIRM 3/3**| 飞控板载真实 PID 确认页<br>（直接读取飞控 EEPROM） | **翻回 Page 1 (RC设置)** | **复制到本地调参器 (Copy->Edit)**：<br>一键将飞控板载真实参数拉取复制到 Page 2 调参器作为新基准，屏幕提示 `[ COPIED TO EDIT! ]` | **重新主动查询 (Query)**：<br>向飞控发送 `get_pid` 实时刷新参数与武装状态，屏幕提示 `[ QUERYING FC... ]` | 无操作 |
| **MENU 菜单状态** | 16 项遥控器校准项选择 | 无操作 | **确认选中当前项，进入编辑 (EDITING)** | **返回只读显示页 (SHOW)** | **Joy1 上下**：滚动选择 16 项参数 |
| **EDITING 编辑状态** | 选中参数数值调整/采样 | 无操作 | **确认保存数值**，存入 LittleFS 并返回 MENU | **取消编辑**，放弃修改并返回 MENU | 死区项通过摇杆调节数值 / 电压项自动捕获当前电压 |

---

## 五、通信报文协议体系 (UDP 端口规范)

* **遥控器监听端口**：`8266`（接收飞控的 `status`、`fc_telem`、`pid_ack`、`pid_data`）
* **飞控监听端口**：`8267`（接收遥控器的 `control`、`set_pid`、`get_pid`）

### 报文格式：
1. **遥控器查询飞控参数**（遥控器 $\to$ 飞控:8267 广播）：
   ```json
   {"type":"get_pid"}
   ```
2. **飞控参数与状态回复**（飞控 $\to$ 遥控器:8266 广播/单播）：
   ```json
   {"type":"pid_data","data":{"ok":1,"ap":18,"rp":38,"ri":60,"rd":48,"arm":0}}
   ```
   *`arm`: 0 表示 DISARMED 停机状态，1 表示武装中。*
3. **遥控器在线修改参数**（遥控器 $\to$ 飞控:8267 广播）：
   ```json
   {"type":"set_pid","data":{"ap":18,"rp":38,"ri":60,"rd":48}}
   ```
4. **飞控修改确认回复**（飞控 $\to$ 遥控器:8266）：
   ```json
   {"type":"pid_ack","data":{"ok":1,"ap":18,"rp":38,"ri":60,"rd":48,"arm":0}}
   ```
   *若非 DISARMED 状态下发，飞控拒绝并返回 `{"ok":0,"err":"armed",...}`。*

---

## 六、关键文件改动清单 (Change Records)

1. **飞控端 (`ESP8266EasyFlying`)**：
   - `src/main.cpp`:
     - 在油门 $\le 2\%$ 处增加了待机每帧 `g_pid.reset()`；
     - 限制大角度撞机急停保护（倾角 $>65^\circ$ 断电）；
   - `src/mixer/mixer_quad.cpp`:
     - 移除了 `min_motor < 0` 强拔整体油门的致命代码；
     - 保留 `max_motor > 1.0` 的向下等比平移以防满油门削顶；
   - `src/config/default_params.h`:
     - 优化了 PID 默认值（AngleP=18, RateP=38, RateI=60, RateD=48）；
   - `src/hal/storage.cpp`:
     - 升级至 `VERSION = 6`，兼容迁移 3~5 版本，保留水平零偏；
   - `src/rx/rx_udp.cpp`:
     - 实现了 `get_pid` 与 `set_pid`（非 DISARMED 态强拦截拒绝），引入独立回复套接字 `s_replyUdp`；
   - `src/wifi/tx_status.cpp`:
     - 在 DISARMED 状态下每 2 秒主动向 8266 广播一次 `pid_data`，实现免查询自动同步。

2. **遥控器端 (`RemoteController_TwoWheel_8266_direct_multiFunction`)**：
   - `src/main.cpp`:
     - 将 `udpManager.update()` 提到主循环外部，确保在 `SETTING` 模式下持续收包；
   - `src/UDPManager.h` & `src/UDPManager.cpp`:
     - 增加了 `queryPidConfig()` 发送 `get_pid`；
     - 增加了 `pid_ack` 和 `pid_data` 解析分支；
     - 移除了 `isFcPidSynced()` 内部 5000ms 的过期 Bug；
   - `src/DisplayManager.h` & `src/DisplayManager.cpp`:
     - 扩充为 3 个设置页（`1/3 RC`, `2/3 EDIT`, `3/3 FC CONFIRM`）；
     - Page 2 调参步长统一为精确的 $\pm 1$；
     - Page 3 实现了飞控实际参数实时显示、按 A 键重查、按 B 键复制到编辑器；
     - 增加了 `WAITING_ACK` 期间摇杆与按键的闭锁保护；
   - `src/Settings.cpp`:
     - 同步更新了默认 PID 字段基准为 18/38/60/48。

---

## 七、编译与烧录指令

```bash
# 1. 编译验证
~/.platformio/penv/bin/pio run -d /Users/I326432/Documents/PlatformIO/Projects/RemoteController_TwoWheel_8266_direct_multiFunction -e esp12e
~/.platformio/penv/bin/pio run -d /Users/I326432/Documents/PlatformIO/Projects/ESP8266EasyFlying -e quad

# 2. 串口快速烧录 (921600 波特率)
~/.platformio/penv/bin/pio run -d /Users/I326432/Documents/PlatformIO/Projects/RemoteController_TwoWheel_8266_direct_multiFunction -e esp12e -t upload
~/.platformio/penv/bin/pio run -d /Users/I326432/Documents/PlatformIO/Projects/ESP8266EasyFlying -e quad -t upload
```

---

## 八、下一步工作建议 (Next Steps)

1. **实机起飞验证最新修复**：
   - 在平整硬地面（绝不在软地毯或手持）推油门至 45%~50% 果断离地；
   - 验证移除了低油门上拔代码后，电机是否已恢复温和、不再无端自发猛冲；
   - 验证 V6 柔顺 PID 下机身是否已消除 1.5Hz 钟摆摇摆。
2. **微调与姿态微偏校准**：
   - 若起飞后仍有特定方向的轻微滑移，在硬桌面上平放飞机，未解锁时**长按左摇杆（Joy1）3秒**重新采样水平零偏；
   - 若飞行仍感觉回平稍硬或稍软，使用遥控器 Page 2 以 $\pm 1$ 步长微调 `Angle P`（推荐在 15~20 范围探索）或 `Rate D`（45~55 范围探索）。
