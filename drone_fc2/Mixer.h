#ifndef DRONE_MIXER_H
#define DRONE_MIXER_H

#include "MathUtil.h"
#include "config.h"

namespace mixer
{
struct AxisCommand
{
    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;
};

MotorOutputs mixQuadX(float throttle, const AxisCommand& axis);
}

namespace mixer
{
inline MotorOutputs mixQuadX(const float throttle, const AxisCommand& axis)
{
    const float r = axis.roll;
    const float p = axis.pitch;
    const float y = axis.yaw * cfg::MIX_YAW_SIGN;

    MotorOutputs out{};
    out[0] = throttle - r - p - y;
    out[1] = throttle - r + p + y;
    out[2] = throttle + r + p - y;
    out[3] = throttle + r - p + y;

    float highest = out[0];
    for (size_t i = 1U; i < cfg::MOTOR_COUNT; ++i)
    {
        highest = mathutil::maxf(highest, out[i]);
    }
    if (highest > 1.0f)
    {
        const float excess = highest - 1.0f;
        for (size_t i = 0U; i < cfg::MOTOR_COUNT; ++i)
        {
            out[i] -= excess;
        }
    }

    for (size_t i = 0U; i < cfg::MOTOR_COUNT; ++i)
    {
        out[i] = mathutil::clamp(out[i], 0.0f, 1.0f);
    }
    return out;
}
}

#endif
