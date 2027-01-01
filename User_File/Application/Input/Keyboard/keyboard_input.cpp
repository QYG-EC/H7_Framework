#include "keyboard_input.hpp"

#include "Interfaces/GimbalStatus.hpp"
#include "RobotCmd.hpp"
#include "keyboard_controls.hpp"
#include "message_center.h"
#include "vtm_26.h"
#if H7_A2_TX_KEYBOARD
#include "sentinel_link.hpp"
#endif

#include <algorithm>
#include <cmath>
#include <numbers>

namespace
{
struct KeyboardState
{
    bool active = false;
    uint32_t received_ms = 0;
    uint16_t keys = 0;
    int spin = 0;
    bool wait_release = false;
    bool tracking = false;
    float yaw = 0.0f;
    float pitch = 0.0f;
    float pending_yaw = 0.0f;
    float yaw_speed = 0.0f;
};

KeyboardState keyboard;
bool selected;
uint32_t overflows;

ChassisCmd ChassisTarget(const Struct_VTM_Keyboard_Batch& batch)
{
    ChassisFeedback feedback{};
    const bool ready = RobotCmd_GetChassisFeedback(feedback) && feedback.online && feedback.enabled;
    if (!ready || keyboard.wait_release)
    {
        // 先提交零速 NO_FOLLOW 请求使能；未就绪时的自转按键不在恢复后补发。
        keyboard.spin = 0;
        keyboard.keys = batch.latest.keyboard;
        keyboard.wait_release = !ready || !batch.count || (keyboard.keys & KeyboardControl::MotionKeys) != 0;
        ChassisCmd command{};
        if (!KeyboardControl::Paused(keyboard.keys))
            command.mode = ChassisMode::NO_FOLLOW;
        return command;
    }
    for (uint8_t i = 0; i < batch.count; ++i)
        KeyboardControl::UpdateKeys(batch.frames[i].keyboard, keyboard.keys, keyboard.spin);
    return KeyboardControl::ChassisTarget(keyboard.keys, keyboard.spin);
}

GimbalCmd MouseTarget(const Struct_VTM_Keyboard_Batch& batch)
{
    GimbalCmd command{};
    INS_State pose{};
    if (!MessageCenter::INS_State_Topic.ReadFresh(pose, 10000U) ||
        !std::isfinite(pose.yaw_rad) || !std::isfinite(pose.pitch_rad))
    {
        keyboard.tracking = false;
        return command;
    }

    // 先用 LOCK 请求使能。首次就绪和故障恢复只捕获姿态，不追赶等待期间的鼠标位移。
    const bool ready = Gimbal_GetStatus() == Gimbal_Status_READY;
    if (!ready || !keyboard.tracking)
    {
        keyboard.tracking = ready;
        keyboard.yaw = pose.yaw_rad;
        keyboard.pitch = pose.pitch_rad;
        keyboard.pending_yaw = keyboard.yaw_speed = 0.0f;
        command.mode = GimbalMode::LOCK;
        return command;
    }

    constexpr float dt = 0.001f; // ControlTask 周期，秒
    constexpr float turn = 2.0f * std::numbers::pi_v<float>;
    constexpr float max_dv = 55.0f * dt;
    for (uint8_t i = 0; i < batch.count; ++i)
    {
        const auto& frame = batch.frames[i];
        keyboard.pending_yaw += std::clamp<int>(frame.mouse_x, -1000, 1000) * KeyboardConfig::YawRadPerCount;
        keyboard.pitch += std::clamp<int>(frame.mouse_y, -500, 500) * KeyboardConfig::PitchRadPerCount;
    }
    // 限制积压量，按 35 ms 时间常数消化水平位移。机械限位仍在 Gimbal 电机坐标下执行。
    keyboard.pending_yaw = std::clamp(keyboard.pending_yaw, -0.3f, 0.3f);
    const float desired = keyboard.pending_yaw / 0.035f;
    keyboard.yaw_speed += std::clamp(desired - keyboard.yaw_speed, -max_dv, max_dv);
    const float step = keyboard.yaw_speed * dt;
    keyboard.pending_yaw -= step;
    const float error = std::remainder(keyboard.yaw + step - pose.yaw_rad, turn);
    keyboard.yaw = std::remainder(pose.yaw_rad + std::clamp(error, -0.3f, 0.3f), turn);
    keyboard.pitch = std::clamp(keyboard.pitch, pose.pitch_rad - 0.15f, pose.pitch_rad + 0.15f);
    command.mode = GimbalMode::IMU;
    command.yaw_angle_rad = keyboard.yaw;
    command.pitch_angle_rad = keyboard.pitch;
    command.yaw_speed_rad_s = keyboard.yaw_speed;
    return command;
}
} // namespace

static void ReadKeyboard()
{
    Struct_VTM_Keyboard_Batch batch{};
    VTMTakeKeyboardBatch(&batch);
    const uint32_t now = HAL_GetTick();
    InputState_SetTime(now);
    const auto state = InputState_Read();
    const bool permitted = state.selected == InputSource::Keyboard && state.remote.valid &&
                           now - state.remote.received_ms <= INPUT_REMOTE_MAX_AGE_MS;
    const bool entering = permitted && !selected;
    selected = permitted;
    const bool overflow = batch.overflow_count != overflows;
    overflows = batch.overflow_count;
    const uint32_t oldest_ms = batch.count ? batch.frames[0].received_ms : batch.latest.received_ms;
    const bool stale = !batch.received || now - oldest_ms > INPUT_OTHER_MAX_AGE_MS;
    const bool gap = keyboard.active && batch.latest.received_ms - keyboard.received_ms > INPUT_OTHER_MAX_AGE_MS;

    // 切源时排空旧批次，即使同一毫秒收到也不重放。超时/溢出后必须收到新的松键帧。
    if (!permitted || entering || overflow || stale || gap)
    {
        keyboard = {};
        InputState_SubmitKeyboard({});
        return;
    }
    if (!keyboard.active)
    {
        if (batch.count == 0 || (batch.latest.keyboard & KeyboardControl::MotionKeys) != 0)
        {
            InputState_SubmitKeyboard({});
            return;
        }
        keyboard.active = true;
        keyboard.keys = batch.latest.keyboard;
        batch.count = 0; // 整个恢复批次只用于同步松键状态。
    }
    keyboard.received_ms = batch.latest.received_ms;
    ControlInput input{};
    input.valid = true;
    input.received_ms = keyboard.received_ms;
    input.chassis = ChassisTarget(batch);
    input.gimbal = MouseTarget(batch);
    InputState_SubmitKeyboard(input);
}

void KeyboardInput_Update()
{
    ReadKeyboard();
#if H7_A2_TX_KEYBOARD
    static uint32_t last_send_ms;
    static Sentinel::KeyboardPayload previous{};
    const auto state = InputState_Read();
    const auto age = state.now_ms - state.keyboard.received_ms;
    Sentinel::KeyboardPayload p{};
    if (state.keyboard.valid && age <= INPUT_OTHER_MAX_AGE_MS)
    {
        p.flags = 1U;
        p.keys = keyboard.keys;
        p.spin = keyboard.spin > 0 ? 1U : (keyboard.spin < 0 ? 2U : 0U);
        p.revision = (previous.revision + (p.spin != previous.spin)) & 31U;
    }
    if (p.keys != previous.keys || p.flags != previous.flags || p.spin != previous.spin ||
        state.now_ms - last_send_ms >= 10U)
    {
        if (Sentinel::SendKeyboard(p, p.flags ? static_cast<uint16_t>(age) : 0U))
        {
            last_send_ms = state.now_ms;
            previous = p;
        }
    }
#endif
}
