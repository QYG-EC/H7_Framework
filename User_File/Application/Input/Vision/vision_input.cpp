#include "vision_input.hpp"

#include "input_state.hpp"

#include <cmath>

namespace
{
constexpr float kTwoPi = 6.283185307179586f;
} // namespace

void VisionInput_Init(void)
{
    InputState_SubmitVision({});
}

void VisionInput_Submit(const VisionInputSnapshot &snapshot)
{
    VisionAimInput aim{};
    if (snapshot.valid &&
        std::isfinite(snapshot.yaw_angle_rad) &&
        std::isfinite(snapshot.pitch_angle_rad))
    {
        aim.yaw_angle_rad = std::remainder(snapshot.yaw_angle_rad, kTwoPi);
        aim.pitch_angle_rad = snapshot.pitch_angle_rad;
        aim.received_ms = snapshot.received_ms;
        aim.valid = true;
    }
    InputState_SubmitVision(aim);
}

void VisionInput_Update(void)
{
    // 默认不绑定具体串口/USB 协议；下游工程在此轮询 Device/Peripheral/Vision/ 快照，
    // 完成坐标转换与可选平滑滤波后调用 VisionInput_Submit()。
    VisionInput_Submit({});
}
