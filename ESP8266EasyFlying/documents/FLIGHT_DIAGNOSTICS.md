# 飞行诊断采集：0.3.2-diag

## 设计：控制环优先

针对“不要因为收集数据影响飞行”的要求，本版采用 **RAM 缓冲、停机后回传**：

- 原有基础遥测维持 10Hz、UDP 8266，包长小于 240B，兼容遥控器 256B 接收缓冲。
- 诊断采样为名义 **5Hz**，每帧固定 **252 字节**，直接复制数值。飞行期间没有诊断 JSON 格式化、动态内存申请、闪存写入或诊断 UDP 发送。
- 固定环形缓冲 64 帧，占 **16128 字节**，保留最近约 **12.8 秒**。满了覆盖最旧帧，不阻塞控制；累计覆盖数量记录在 `diag_overwritten`。
- `ARMED / ARMING / FAILSAFE` 状态下，诊断发送函数立即返回。仅在 **DISARMED** 时以最多 20Hz 向 UDP 8268 回传，每次最多一帧。
- PID 分项仅在 5Hz 快照时读取；500Hz 控制环只增加少量最后值/时序记录，保留原控制公式。
- 编译结果：quad 静态 RAM **47684 / 81920 字节（58.2%）**，Flash **316531 字节**。静态 RAM 数字不代表运行时堆余量。

采集仍有少量执行开销，不能用编译结果保证“绝对零影响”。用下列新增字段检查实机：

| 字段 | 含义 |
|---|---|
| `diag_capture_us` | 当前诊断分项读取、生成与入队耗时（不包含此前基础快照复制） |
| `previous_telem_tx_us` | 上一次基础遥测任务耗时，包含当次快照采集（若有） |
| `previous_diag_tx_us` | 上一次 DISARMED 诊断回传耗时 |
| `loop_interval_us` | 最新 IMU 控制周期真实间隔，未经异常 dt 兜底截断 |
| `loop_peak_us` | 最近诊断采样窗口（约 200ms）的最大周期间隔 |
| `loop_late_count` | 开机以来真实周期 >4ms 的累计次数，名义周期为 2ms |

应按记录的 `mode_name` 区分飞行、校准、停机回传阶段再比较这些数值。

## 使用方法

1. 烧录飞控 `0.3.2-diag`（`quad` 环境）。本次诊断端口与遥控器分开，遥控器可继续使用上一轮版本。EEPROM 仍为 V7。
2. 电脑连接遥控器 WiFi，在飞控项目目录运行：

   ```sh
   python3 tools/flight_telemetry_logger.py
   ```

3. 开始记录后再做测试。先拆桨静止/倾斜检查，也可以采集诊断；短次运行尽量控制在 10 秒左右，便于保留完整过程。
4. **结束测试先短按 B 解除武装，等待约 5 秒，再 Ctrl+C。** 只把油门归零仍可能保持 ARMED，诊断不会在这个状态回传。
5. 脚本停止时自动把延迟回传的诊断合并到原来的采样行，输出：
   - `flight_log_日期_时间.csv`：基础数据和新增诊断列。
   - `flight_log_日期_时间_raw.jsonl`：接收到的原始数据内容，包含重复、延迟包。

请将 **CSV 和同名 `_raw.jsonl` 一起保留**。终端最终显示“诊断 X/Y 帧”；Y 是计划采集的诊断帧数。若 X 少于 Y，可检查覆盖计数、等待时间与 UDP 8268 接收情况。

缓冲在 RAM 中，断电后未回传的数据会丢失。当前采集任务沿用 WiFi 已连接才运行的入口条件，因此 WiFi 完全断开期间不产生新诊断记录；已缓冲的数据可在重新连接并解除武装后回传。

## 新增诊断内容

| 类别 | CSV 列 |
|---|---|
| 来源/配对 | `source_ip`, `fc_time_ms`, `sequence`, `diag_scheduled`, `diag_present`, `firmware`, `frame` |
| 实际遥控输入 | `rx_roll/pitch/yaw`, `rx_age_ms` |
| IMU | `gyro_x/y/z_dps`, `accel_x/y/z_g` |
| 磁场 | `mag_x/y/z_raw`, `mag_enabled` |
| 目标 | `setpoint_roll/pitch_deg`, `setpoint_roll/pitch/yaw_dps` |
| PID | `pid_p_*`, `pid_i_*`, `pid_d_*`, `pid_out_*` |
| 电机 | `motor_1..4_mix`（0..1）, `motor_1..4_duty_1023`（0..1023）, `pwm_running` |
| 配置 | `pid_angle_p_disp`, 三轴 `pid_*_p/i/d_disp`, `offset_roll/pitch_deg`, `rate_i_limit`, `rate_out_limit` |
| 时序 | `imu_sample_us`, `attitude_sample_us`, `mag_sample_us`，以及上表中的耗时/周期统计 |

重要解释：

- `time_s` 仍为电脑接收时间；分析飞行过程优先使用 **fc_time_ms**，并按其排序。只有诊断包而基础包丢失的样本，可能在停机回传时才首次收到，因此 CSV 的到达顺序不能视为飞行先后。
- 两种包按 `(source_ip, sequence, fc_time_ms)` 配对。Ctrl+C 时从原始文件重建 CSV，迟到几秒的诊断也能补回原采样行；原始文件不会被重建覆盖。
- 基础遥测 10Hz、诊断 5Hz，约一半行诊断为空是正常的。`diag_scheduled=0` 表示该基础帧本来就不采集诊断；`diag_scheduled=1` 但 `diag_present=0` 才是未取得对应诊断。缺失项留空，不伪装成零。
- `motor_*_mix=0` 是混控下限；飞行状态下仍可能映射到约 20% 怠速。`motor_*_duty_1023` 是最近提交给 PWM 的指令，**不是测得的转速或推力**。PWM 停止期间的蜂鸣器复用波形不属于这些 duty 值。
- PID 计算不一定正在驱动电机，应结合模式、油门、`pwm_running` 和 duty 判断；PID reset 后记录的分项及输出为零。
- `mag_enabled` 表示初始化成功后启用磁融合的标志，不是逐帧磁场质量检测。磁读取失败时可能得到零向量。
- 各任务的采样频率不同，提供 IMU/姿态/磁读取时间用于识别数据年龄。微秒计数约 71.6 分钟回绕，应使用无符号差值。
- 5Hz 是诊断快照，不是完整 500Hz 黑匣子；可以观察慢漂、错误纠偏、积分积满与输出限制，不能据此精确还原高频机械振动。

## 验证

```sh
sh test/host/run.sh
~/.platformio/penv/bin/pio run -e quad -e plane
```

已通过：原有轴向/控制回归；PID 分项与 PWM 指令；固定记录布局/包长/缓冲边界；飞行状态禁止诊断发包；覆盖计数与失败发送重试；双端口 UDP；迟到合并/去重/丢包留空；非法浮点值与旧固件兼容。主机测试使用与固件一致的 `-ffast-math` 检查数据编码边界。

当前完成修改和编译，尚未烧录此诊断版本，也尚未获得 ESP8266 实机采集耗时。
