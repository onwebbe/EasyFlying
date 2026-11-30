#include "state_machine.h"
#include "../config/default_params.h"

void StateMachine::begin() {
    _mode = FlightMode::DISARMED;
    _enterStateMs = millis();
}

void StateMachine::_enter(FlightMode m) {
    _mode = m;
    _enterStateMs = millis();
    if (m == FlightMode::FAILSAFE) {
        _failsafeStartMs = millis();
        _reLinkStartMs   = 0;    // 清掉上次残留, 重新计一次链路恢复窗口
    }
}

FlightMode StateMachine::tick(const RxState& rx, bool imu_healthy) {
    using namespace DefaultParams;
    const uint32_t now = millis();

    // 边沿: btnA
    const bool btnARising  = (rx.btnA && !_prevBtnA);
    (void)btnARising;
    const bool btnBRising  = (rx.btnB && !_prevBtnB);
    if (rx.btnA && !_prevBtnA) _btnADownMs = now;
    if (!rx.btnA) _btnADownMs = 0;
    const bool btnAHeld = (_btnADownMs != 0 && (now - _btnADownMs) >= ARM_BTNA_HOLD_MS);

    _prevBtnA = rx.btnA;
    _prevBtnB = rx.btnB;

    if (rx.linked) _lastLinkedMs = now;

    const bool thrSafe = (rx.throttle_pct < ARM_SAFE_THR_PCT);
    const bool thrActive = (rx.throttle_pct >= ARM_SAFE_THR_PCT);

    // M14+: btnC 长按 3s 触发 level cal. 严格 DISARMED-only guard —
    //   ARMING/ARMED/FAILSAFE 下任何 btnC 被强制清零, 不会残留计时.
    if (_mode == FlightMode::DISARMED && rx.btnC) {
        if (_btnCDownMs == 0) {
            _btnCDownMs = now;         // 首次按下, 开始计时
        } else if ((now - _btnCDownMs) >= LEVEL_CAL_HOLD_MS) {
            _wantLevelCal = true;      // 满 3s, 置 flag (main.cpp 看到后执行标定)
            _btnCDownMs = 0;           // 吃掉这次按住, 松开再按才能再触发
        }
    } else {
        _btnCDownMs = 0;               // btnC 松开或非 DISARMED → 清计时
    }

    switch (_mode) {
        case FlightMode::DISARMED:
            // M5+: 记录四个前置条件状态位 (0=缺, 1=满足), 便于 J3 快速定位
            _lastArmBlock = (uint8_t)(
                (btnAHeld     ? 0x01 : 0) |
                (thrSafe      ? 0x02 : 0) |
                (imu_healthy  ? 0x04 : 0) |
                (rx.linked    ? 0x08 : 0));
            if (btnAHeld && thrSafe && imu_healthy && rx.linked) {
                _enter(FlightMode::ARMING);
                _btnADownMs = 0;   // 吃掉本次按键, 需松开再按才算 confirm
            }
            break;

        case FlightMode::ARMING:
            if (btnBRising) {
                _enter(FlightMode::DISARMED);
                break;
            }
            if ((now - _enterStateMs) > ARMING_TIMEOUT_MS) {
                _enter(FlightMode::DISARMED);
                break;
            }
            // 失联退出容忍 FAILSAFE_RECOVER_MS (500ms), 避免 WiFi 抖动造成 ARMING 瞬间进退.
            // 实测: ESP8266 500Hz PID + WiFi 并存 UDP 丢包率上升, rx.linked 单次判定会 1/0 抖动.
            if (!rx.linked && (now - _lastLinkedMs) > FAILSAFE_RECOVER_MS) {
                _enter(FlightMode::DISARMED);
                break;
            }
            // 二次确认: btnA 再按一次 或 油门首次 >5%
            if ((btnAHeld && (now - _enterStateMs) > 200)   // 松开再按
                || thrActive) {
                _enter(FlightMode::ARMED);
            }
            break;

        case FlightMode::ARMED:
            // M3+ (2026-10-31): 失联判定用累计失联时长, 不用瞬时 !rx.linked.
            // 和 ARMING 分支同样原因: ESP8266 500Hz PID + WiFi 并存 UDP 丢包抖动,
            // 瞬时 linked=0 会把 ARMED 立刻踢到 FAILSAFE. 容忍 ARMED_LINK_LOSS_MS (200ms).
            if (!rx.linked && (now - _lastLinkedMs) > ARMED_LINK_LOSS_MS) {
                _enter(FlightMode::FAILSAFE);
                break;
            }
            // btnB 随时可紧急停机 (Kill Switch)
            if (btnBRising) {
                _enter(FlightMode::DISARMED);
            }
            break;

        case FlightMode::FAILSAFE:
            // M3+ (2026-10-31): 恢复条件 — link 持续稳定 FAILSAFE_LINK_STABLE_MS (300ms)
            // + FAILSAFE 已过 FAILSAFE_RECOVER_MS (500ms) + 油门拉下来.
            // 旧版本用 (now - _lastLinkedMs) < 50 要求本周期刚更新 linked, WiFi 抖动下
            // 这个 50ms 窗口几乎永远碰不到, 导致进 FAILSAFE 回不去 DISARMED.
            if (rx.linked) {
                if (_reLinkStartMs == 0) _reLinkStartMs = now;    // 首次 relink, 开始计时
            } else {
                _reLinkStartMs = 0;                                // 又丢了, 重新来
            }
            if (_reLinkStartMs != 0
                && (now - _reLinkStartMs) >= FAILSAFE_LINK_STABLE_MS
                && (now - _failsafeStartMs) > FAILSAFE_RECOVER_MS
                && thrSafe) {
                _enter(FlightMode::DISARMED);
            }
            break;
    }

    return _mode;
}

float StateMachine::failsafeThrottleScale() const {
    using namespace DefaultParams;
    if (_mode != FlightMode::FAILSAFE) return 1.0f;
    const uint32_t t = millis() - _failsafeStartMs;
    if (t >= FAILSAFE_DECAY_MS) return 0.0f;
    return 1.0f - (float)t / (float)FAILSAFE_DECAY_MS;
}
