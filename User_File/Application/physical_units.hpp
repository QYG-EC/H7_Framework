#ifndef APPLICATION_PHYSICAL_UNITS_H
#define APPLICATION_PHYSICAL_UNITS_H

#include <numbers>

inline constexpr float kPiRad = std::numbers::pi_v<float>;

// 仅用于机械标定参数和外部角度制接口的入口转换。
constexpr float DegToRad(float degree)
{
    return degree * (kPiRad / 180.0f);
}

// 在编译期完成标定换算，最后一次性舍入为控制环的 float。
constexpr float ConfigDegToRad(double degree)
{
    return static_cast<float>(degree * (std::numbers::pi / 180.0));
}

#endif
