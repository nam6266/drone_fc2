#ifndef DRONE_MATH_UTIL_H
#define DRONE_MATH_UTIL_H

namespace mathutil
{
constexpr float PI_F = 3.14159265f;
constexpr float RAD_TO_DEG_F = 57.2957795f;

inline float clamp(const float value, const float lo, const float hi)
{
    float result = value;
    if (result < lo)
    {
        result = lo;
    }
    else if (result > hi)
    {
        result = hi;
    }
    else
    {
    }
    return result;
}

inline float absf(const float value)
{
    return (value < 0.0f) ? -value : value;
}

inline float minf(const float a, const float b)
{
    return (a < b) ? a : b;
}

inline float maxf(const float a, const float b)
{
    return (a > b) ? a : b;
}
}

#endif
