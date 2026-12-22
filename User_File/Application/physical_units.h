#ifndef APPLICATION_PHYSICAL_UNITS_H
#define APPLICATION_PHYSICAL_UNITS_H

#include <numbers>

inline constexpr float kPiRad = std::numbers::pi_v<float>;

// 仅用于机械标定参数和外部角度制接口的入口转换。
constexpr float DegToRad(float degree)
{
    return degree * (kPiRad / 180.0f);
}

#endif
