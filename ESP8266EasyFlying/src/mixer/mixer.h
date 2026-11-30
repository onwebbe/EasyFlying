#ifndef MIXER_H
#define MIXER_H

#include <Arduino.h>

/**
 * 公共混控接口:
 *   mix(throttle 0..1, roll ±1, pitch ±1, yaw ±1, out[4] -> 0..1)
 *
 * 编译期二选一: FRAME_QUAD 或 FRAME_PLANE 对应 mixer_quad.cpp / mixer_plane.cpp
 */
namespace Mixer {
    void mix(float throttle, float roll, float pitch, float yaw, float out[4]);
}

#endif // MIXER_H
