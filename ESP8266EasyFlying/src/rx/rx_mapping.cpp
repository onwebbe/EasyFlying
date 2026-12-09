#include "rx_mapping.h"
#include "../config/default_params.h"

void RxMapping::map(const RxState& rx,
                    float sp_angle_rp[2],
                    float& sp_rate_yaw,
                    float& throttle_norm) {
    using namespace DefaultParams;

    // 遥控器 UDP 传输范围为 ±100 → 对应 ±RX_MAX_DEG / ±RX_MAX_DPS
    constexpr float INV_100 = 1.0f / 100.0f;

    sp_angle_rp[0] = (float)rx.roll  * INV_100 * RX_ROLL_MAX_DEG;
    sp_angle_rp[1] = (float)rx.pitch * INV_100 * RX_PITCH_MAX_DEG;
    // UDP yaw+ = 向右 (俯视顺时针), FLU gyro_z+ = 向左, 在输入边界转换.
    sp_rate_yaw    = -(float)rx.yaw  * INV_100 * RX_YAW_MAX_DPS;

    throttle_norm = (float)rx.throttle_pct * (1.0f / 1000.0f);
    if (throttle_norm < 0.0f) throttle_norm = 0.0f;
    if (throttle_norm > THROTTLE_MAX_NORM) throttle_norm = THROTTLE_MAX_NORM;
}
