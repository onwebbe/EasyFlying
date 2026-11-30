# SW-06 MSP 协议实现

> UART0 115200 独占 MSP V1 二进制. `src/msp/` 下 4 文件: `msp_serial`, `msp_handlers`, `msp_ids.h`, `msp_profile.h`. flavor (BTFL/INAV) 编译期切换.

## 1. MSP V1 帧格式

```
┌───┬───┬──────────┬────────┬─────┬──────────────┬───────────┐
│ $ │ M │ < 或 >   │ size   │ cmd │ payload...   │ checksum  │
└───┴───┴──────────┴────────┴─────┴──────────────┴───────────┘
 1B  1B    1B        1B      1B    size B         1B
```

- `<` = PC → FC (request), `>` = FC → PC (reply)
- `size` 是 payload 字节数 (0..255)
- `cmd` 是命令 ID
- `checksum` = XOR(size ⊕ cmd ⊕ payload[0..size-1])

## 2. flavor 切换 (`msp_profile.h`)

| 宏 | BTFL | INAV |
|---|---|---|
| `MSP_FC_VARIANT_STR` | `"BTFL"` | `"INAV"` |
| `MSP_FC_VERSION` | 4.3.0 | 7.0.0 |
| `MSP_API_MAJOR / MINOR` | 1 / 44 | 2 / 5 |
| `MSP_BOXNAMES_STR` | `"ARM;ANGLE;HORIZON;FAILSAFE;"` | 多一个 `NAV ALTHOLD;` |
| `MSP_BOXIDS_BYTES` | `\x00\x01\x02\x1B` | `\x00\x01\x02\x03\x1B` |

**90% handler 共用**, 只有 `MSP_API_VERSION / FC_VARIANT / FC_VERSION / BOXNAMES / BOXIDS` 从宏读. 单一 flavor 编译只链入对应字符串, Flash +500B.

**选 BF 4.3 API 1.44 的原因**: Configurator 10.10 (2024) 原生支持, 字节表稳定. 新 API 1.45+ 的 crunch 很多新字段还没定稿, 兼容麻烦.

## 3. 实现的 cmd 清单 (`msp_handlers.cpp`)

### 握手/身份 (必实现)
| ID | 名称 | 作用 |
|---|---|---|
| 1 | MSP_API_VERSION | 握手首发 (3B: proto, major, minor) |
| 2 | MSP_FC_VARIANT | "BTFL" / "INAV" (4B) |
| 3 | MSP_FC_VERSION | FC version (3B major/minor/patch) |
| 4 | MSP_BOARD_INFO | stub ("EEFL" + 2B hw rev + ...) |
| 5 | MSP_BUILD_INFO | stub (date + time + hash, 空也可) |
| 10 | MSP_NAME | FC 名字 ("ESP8266FC"), 必实现否则 Configurator UI 卡死 |
| 160 | MSP_UID | 12B 固定, 不能短 (Configurator 读 u32 × 3 越界会 crash) |

### 状态轮询 (Configurator 周期调)
| ID | 名称 | 作用 |
|---|---|---|
| 100 | MSP_IDENT | legacy, Configurator 偶尔还查 |
| 101 | MSP_STATUS | cycleTime / i2c err / sensor flag / mode flag |
| 150 | MSP_STATUS_EX | 101 的扩展, 带 CPU load / arming flags |
| 152 | MSP_SENSOR_STATUS | 每传感器 OK/err |
| 42 | MSP_MIXER_CONFIG | 1B 混控类型 (3 = QUAD X), **必实现否则 UI 卡死** |

### 传感器/状态
| ID | 名称 | 作用 |
|---|---|---|
| 102 | MSP_RAW_IMU | 9×int16: ax ay az gx gy gz mx my mz |
| 108 | MSP_ATTITUDE | 3×int16: roll pitch yaw × 10 (deg × 10) |
| 110 | MSP_ANALOG | VBAT (U8) + mAh (U16) + RSSI (U16) + amperage (I16) |

### Receiver / Motor
| ID | 名称 | 作用 |
|---|---|---|
| 105 | MSP_RC | 8×U16 通道 (RPY_T + aux1-4), 范围 1000-2000 |
| 104 | MSP_MOTOR | 8×U16 motor PWM (1000-2000), 后面 4 路填 0 |
| 112 | MSP_SERVO | 8×U16 (plane 用), stub 0 |

### Mode
| ID | 名称 | 作用 |
|---|---|---|
| 116 | MSP_BOXNAMES | `";"` 分隔的 BOX 名字 |
| 119 | MSP_BOXIDS | 和 BOXNAMES 同序的 ID 字节 |

### PID 读写 (M4 核心)
| ID | 名称 | 作用 |
|---|---|---|
| 112 | MSP_PID | 30B = 10 组 × 3B (P/I/D), 槽映射见下节 |
| 202 | MSP_SET_PID | 30B 写 |
| 59 | MSP_PID_CONTROLLER | 1B PID 控制器选择 (0 = BF default) |
| 117 | MSP_PIDNAMES | BF 10 组标准名字 (ROLL;PITCH;YAW;...) |
| 94 | MSP_PID_ADVANCED | 57B 高级 PID (D Max / FF, Configurator 顶部 "D Max/FF" 从这读) |

### Rate / Filter / Deadband
| ID | 名称 | 作用 |
|---|---|---|
| 111 | MSP_RC_TUNING | 23B rate/expo (**BF 4.3 字节表, 不是旧的 11B subset**, 见 K4) |
| 204 | MSP_SET_RC_TUNING | 23B 写, 本工程 raw buffer 透传 |
| 92 | MSP_FILTER_CONFIG | 46B (gyro notch / dterm notch / etc.) |
| 125 | MSP_RC_DEADBAND | 5B (3×U8 + U16) |

### Motor / Advanced
| ID | 名称 | 作用 |
|---|---|---|
| 131 | MSP_MOTOR_CONFIG | 10B (3×U16 + 4×U8, API 1.42+) |
| 140 | MSP_SIMPLIFIED_TUNING | 53B (17 + 18 + 18) |
| 90 | MSP_ADVANCED_CONFIG | 20B (9 base + 11 since 1.42) |

### 持久化
| ID | 名称 | 作用 |
|---|---|---|
| 250 | MSP_EEPROM_WRITE | 触发 Storage.save() |

> **K3/K4 失败教训**: Configurator JS 的 `readU16 / readU32` 不检查越界. 任何缺长度 / 短 payload 的 cmd 都会让 **顶部 P/I/D 格子全空** (populate 中断). 哪怕 handler 根本不用的 cmd (如 FILTER_CONFIG), 也必须回正确字节长度的 payload (0 占位即可). 参考 memory `msp-cmd-roundtrip.md`.

## 4. PID 槽映射 (10 组 × 3B)

| 槽 | 用途 | 本工程 Rate / Angle PID |
|---|---|---|
| 0 ROLL | Rate ROLL (P, I, D) | ✅ 读写 _rate[0] |
| 1 PITCH | Rate PITCH | ✅ 读写 _rate[1] |
| 2 YAW | Rate YAW | ✅ 读写 _rate[2] |
| 3 ALT | Altitude Hold | ❌ 0 填充 |
| 4 POS | Position (GPS) | ❌ 0 |
| 5 POSR | PositionRate | ❌ 0 |
| 6 NAVR | Nav Rate | ❌ 0 |
| **7 LEVEL** | Angle 外环 (self-level) | ✅ P 写 _angle[0] 和 _angle[1] 共用 Kp |
| 8 MAG | Magnetometer | ❌ 0 |
| 9 VEL | Velocity | ❌ 0 |

### 显示值 ↔ 运行时值转换 (`default_params.h`)

```cpp
RATE_P_SCALE  = 0.0025  / 45          // BF 显示 P=45 ↔ 内部 Kp=0.0025
RATE_I_SCALE  = 0.03    / 80
RATE_D_SCALE  = 0.00008 / 30
ANGLE_P_SCALE = 4.5     / 50
```

读 (`MSP_PID`): internal Kp → `/scale → clamp 0-255 → u8`.
写 (`MSP_SET_PID`): `u8 × scale → internal Kp`.

## 5. EEPROM 布局 (`hal/storage.h`)

```cpp
struct PersistBlock {
    uint16_t magic;              // 0x8266
    uint8_t  version;            // 2 (M5+)
    uint8_t  frame;              // 0=quad, 1=plane (运行时不用, 调试用)
    uint8_t  pid[10][3];         // Betaflight 显示值 (U8)
    uint8_t  rc_tuning[23];      // BF 4.3 MSP_SET_RC_TUNING raw buffer
    int16_t  gyro_bias[3];       // mag 校准占位 (未用)
    uint16_t crc;                // CRC-16 over bytes [0..sizeof-2]
};
```

启动流程:
1. `EEPROM.begin(128)` + `get(0, block)`
2. 若 magic ≠ 0x8266 或 CRC 失败 → `loadDefaults()`
3. 若 version < 当前 → **直接 fallback 默认** (测试阶段不写向后兼容桥接, M5 之前 K3 调过的 PID 会丢)
4. `Params.applyToCascade(g_pid)` 把 PID 推进去

**版本升级规则**: 每次 `PersistBlock` 字节表变化 → `VERSION++`. CRC 自动 fail, 老 EEPROM 回落默认, 用户需 Configurator 重调 PID. 这个代价换 "不需要写版本桥接代码", 测试阶段值.

## 6. 相关
- 源码: `src/msp/msp_handlers.cpp`
- flavor: `src/msp/msp_profile.h`
- memory: `/Users/I326432/.claude/projects/-Users-I326432-workspace-chips-PIOWorkspace/memory/msp-cmd-roundtrip.md`
- 调试经验 → [SW-TODO K3/K4](SW-TODO-待测试清单.md)
