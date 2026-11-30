#ifndef RX_MAPPING_H
#define RX_MAPPING_H

#include <Arduino.h>
#include "../core/fc_state.h"

/**
 * 遥控器摇杆值 → 控制器 setpoint
 *
 * 输入 (RxState):
 *   roll/pitch/yaw ∈ ±500 (遥控器端 -100..100 × 5 已约定)
 *   throttle_pct ∈ 0..1000
 *
 * 输出:
 *   setpoint_angle[0..1] 单位 ° (roll, pitch), 过 angle 外环
 *   setpoint_rate_yaw   单位 °/s, 直接作 yaw rate setpoint
 *   throttle_norm       0..1 归一化, 过 mixer
 */
namespace RxMapping {
    void map(const RxState& rx,
             float sp_angle_rp[2],
             float& sp_rate_yaw,
             float& throttle_norm);
}

#endif // RX_MAPPING_H
