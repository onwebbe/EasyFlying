#ifndef STATE_MACHINE_H
#define STATE_MACHINE_H

#include "fc_state.h"

/**
 * ARM 状态机 (100Hz 调度)
 *
 *   DISARMED ─btnA 长按 1s + thr<5% + imu healthy + linked─► ARMING
 *   ARMING   ─btnB 短按 || 10s 超时─► DISARMED
 *   ARMING   ─btnA 再按 (confirm) || thr 首次 >5%─► ARMED
 *   ARMED    ─btnB 短按 && thr<5%─► DISARMED
 *   ARMED    ─!linked─► FAILSAFE
 *   FAILSAFE ─linked 恢复 >500ms && thr<5%─► DISARMED
 *
 * FAILSAFE 期间: throttle 1.5s 线性下降到 0, roll/pitch/yaw setpoint 冻结
 */
class StateMachine {
public:
    void begin();

    /**
     * tick(): 根据 RxState / imu_healthy 做一次状态转移.
     *   imu_healthy: 当前 MPU6050 是否有应答.
     * 返回当前模式供 LED / 上层使用.
     */
    FlightMode tick(const RxState& rx, bool imu_healthy);

    /**
     * 读 FAILSAFE 油门衰减系数 (0..1).
     *   仅在 mode == FAILSAFE 时有意义; 其他状态返回 1.
     */
    float failsafeThrottleScale() const;

    bool pidShouldRun() const { return _mode == FlightMode::ARMED; }
    void forceDisarm() { _enter(FlightMode::DISARMED); }

    // M5: 暴露给 debug_udp, 便于 J3 定位 btnA 长按不切 ARMING 问题
    uint32_t getBtnADownMs() const { return _btnADownMs; }

    /**
     * M5+: 上次 DISARMED → ARMING 判定的前置条件掩码. 四 bit, 0 表示条件缺失:
     *   bit0 = btnAHeld (btnA 长按 >=1s)
     *   bit1 = thrSafe  (throttle<5%)
     *   bit2 = imu_healthy
     *   bit3 = rx.linked
     * 全 1 (0x0F) = 条件齐备可进 ARMING. 只有 DISARMED 态时才更新, 其他态保持上次值.
     */
    uint8_t getLastArmBlock() const { return _lastArmBlock; }

    // M14+: Level calibration 请求. Joy1 btn (btnC) 在 DISARMED 下按住 3s 触发.
    //   main.cpp 的 cal task 周期性读这个, true 表示 "执行一次标定然后清零".
    //   安全约束: 只在 DISARMED 下检测, ARMING/ARMED/FAILSAFE 期间 btnC 被忽略.
    bool consumeLevelCalRequest() {
        bool r = _wantLevelCal;
        _wantLevelCal = false;
        return r;
    }

private:
    FlightMode _mode = FlightMode::DISARMED;

    // 边沿检测
    bool     _prevBtnA = false;
    bool     _prevBtnB = false;
    uint32_t _btnADownMs = 0;        // btnA 按下时间, 0 = 没按
    uint32_t _enterStateMs = 0;      // 进入当前状态的时间

    uint32_t _lastLinkedMs = 0;      // 最近一次 linked=true 的时间
    uint32_t _failsafeStartMs = 0;   // 进 FAILSAFE 的时间
    uint32_t _reLinkStartMs  = 0;    // FAILSAFE 态下 linked 首次恢复 true 的时间, 丢链时清零
    uint8_t  _lastArmBlock   = 0;    // 上次 DISARMED tick 的 ARM 前置条件掩码

    // M14+: Joy1 btn 长按检测 (level calibration 触发). 只在 DISARMED 下计时.
    uint32_t _btnCDownMs    = 0;     // btnC 持续按下起始时间, 0 = 没按
    bool     _wantLevelCal  = false; // 长按满 3s 置 true, consumeLevelCalRequest() 清

    void _enter(FlightMode m);
};

#endif // STATE_MACHINE_H
