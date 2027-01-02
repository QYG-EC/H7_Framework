#include "input_policy.hpp"

namespace
{
#if H7_REMOTE_WFLY
float Deadzone(float value)
{
    return value > -0.04f && value < 0.04f ? 0.0f : value;
}
#else
/* S.BUS 通道使用零基索引。 */
constexpr unsigned TRANSLATE_X = 1U; // CH2
constexpr unsigned TRANSLATE_Y = 0U; // CH1
constexpr unsigned SPEED_GEAR = 6U;  // CH7
constexpr unsigned ROTATION = 9U;    // CH10，负半轴为手动旋转
constexpr float CHANNEL_RANGE = 784.0f;

float Clamp(float value, float minimum, float maximum)
{
    return value < minimum ? minimum : (value > maximum ? maximum : value);
}

float Axis(int16_t channel)
{
    // 原始通道先限幅到 [-1, 1]，再设置中心死区；物理速度量程由调用处换算。
    const float normalized = Clamp(static_cast<float>(channel) / CHANNEL_RANGE,
                                   -1.0f, 1.0f);
    return normalized > -0.04f && normalized < 0.04f ? 0.0f : normalized;
}
#endif
} // namespace

InputMapping InputPolicy_Map(const RemoteControls& controls)
{
    InputMapping mapping{};
#if H7_INPUT_KEYBOARD
    // CH5 低档由框架强制停机。
    mapping.source = controls.channels[4] > INPUT_SOURCE_THRESHOLD ? InputSource::Keyboard : InputSource::Remote;
#endif
    ChassisCmd chassis{};
#if H7_REMOTE_WFLY
    // 上左旋钮只缩放平移；下左旋钮独立控制双向旋转，坐标系固定为底盘。
    const float gear = controls.knob_up_left * 0.5f;
    chassis.velocity_x_m_s = Deadzone(controls.left_y) * gear * INPUT_MAX_TRANSLATION_M_S;
    chassis.velocity_y_m_s = -Deadzone(controls.left_x) * gear * INPUT_MAX_TRANSLATION_M_S;
    chassis.angular_velocity_rad_s = Deadzone(controls.knob_down_left) * INPUT_MAX_ROTATION_RAD_S;
#else
    // 速度档映射到 [0, 1]，只缩放 SI 速度目标；此处尚未接入云台和发射通道。
    const float gear = Clamp((static_cast<float>(controls.channels[SPEED_GEAR]) +
                              CHANNEL_RANGE) / (2.0f * CHANNEL_RANGE), 0.0f, 1.0f);
    chassis.velocity_x_m_s = Axis(controls.channels[TRANSLATE_X]) * gear * INPUT_MAX_TRANSLATION_M_S;
    chassis.velocity_y_m_s = -Axis(controls.channels[TRANSLATE_Y]) * gear * INPUT_MAX_TRANSLATION_M_S;
    if (controls.channels[ROTATION] < 0)
    {
        chassis.angular_velocity_rad_s = Axis(controls.channels[ROTATION]) * gear *
                                         INPUT_MAX_ROTATION_RAD_S;
    }
#endif
    if (chassis.velocity_x_m_s != 0.0f || chassis.velocity_y_m_s != 0.0f ||
        chassis.angular_velocity_rad_s != 0.0f)
    {
        chassis.mode = ChassisMode::NO_FOLLOW;
    }
    mapping.chassis = chassis;
    return mapping;
}
