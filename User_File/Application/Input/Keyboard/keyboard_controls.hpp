#ifndef RM_KEYBOARD_CONTROLS_H
#define RM_KEYBOARD_CONTROLS_H

#include "Input_Config.hpp"
#include "input_state.hpp"

namespace KeyboardControl
{
enum Key : uint16_t
{
    W = 1U << 0,
    S = 1U << 1,
    A = 1U << 2,
    D = 1U << 3,
    Shift = 1U << 4,
    Ctrl = 1U << 5,
    Q = 1U << 6,
    E = 1U << 7,
};

constexpr uint16_t MotionKeys = W | A | S | D | Q | E;

inline bool Paused(uint16_t keys)
{
    return (keys & (Ctrl | Shift)) == (Ctrl | Shift);
}

inline void UpdateKeys(uint16_t keys, uint16_t& previous, int& spin)
{
    const uint16_t pressed = keys & ~previous;
    previous = keys;
    if (Paused(keys) || (keys & (Q | E)) == (Q | E))
        spin = 0;
    else if (pressed & (Q | E))
    {
        const int direction = (pressed & Q) ? 1 : -1;
        spin = spin == direction ? 0 : direction;
    }
}

inline ChassisCmd ChassisTarget(uint16_t keys, int spin)
{
    ChassisCmd command{};
    if (Paused(keys))
        return command;

    const float x = ((keys & W) ? 1.0f : 0.0f) - ((keys & S) ? 1.0f : 0.0f);
    const float y = ((keys & A) ? 1.0f : 0.0f) - ((keys & D) ? 1.0f : 0.0f);
    float scale = KeyboardConfig::NormalScale;
    if (keys & Ctrl)
        scale = KeyboardConfig::SlowScale;
    else if (keys & Shift)
        scale = 1.0f;
    // WASD 每轴只有 -1、0、1，斜向合速度和单轴相同。
    const float speed = INPUT_MAX_TRANSLATION_M_S * scale * (x != 0.0f && y != 0.0f ? 0.70710678f : 1.0f);
    command.velocity_x_m_s = x * speed;
    command.velocity_y_m_s = y * speed;
    command.angular_velocity_rad_s = spin * INPUT_MAX_ROTATION_RAD_S;
    command.mode = spin ? ChassisMode::ROTATE : ChassisMode::NO_FOLLOW;
    return command;
}
} // namespace KeyboardControl

#endif
