#include "sentinel_keyboard.hpp"
#include "keyboard_controls.hpp"
#include "message_center.h"
#include "sentinel_link.hpp"

void SentinelKeyboard_Update()
{
    static bool released;
    static uint8_t revision;
    static int spin;
    const auto state = InputState_Read();
    Sentinel::KeyboardPayload p{};
    ControlInput input{};
    if (state.selected != InputSource::Keyboard || !state.remote.valid ||
        state.now_ms - state.remote.received_ms > INPUT_REMOTE_MAX_AGE_MS ||
        !Sentinel::ReadKeyboard(p, input.received_ms) || !(p.flags & 1U) ||
        state.now_ms - input.received_ms > INPUT_OTHER_MAX_AGE_MS ||
        input.received_ms - state.selected_at_ms >= 0x80000000U || KeyboardControl::Paused(p.keys))
    {
        released = false;
        spin = 0;
        InputState_SubmitKeyboard({});
        return;
    }

    ChassisFeedback fb{};
    const bool ready = MessageCenter::Chassis_Feedback_Topic.ReadFresh(fb, 30000U) &&
                       fb.online && fb.enabled;
    input.valid = true;
    if (!ready || !released)
    {
        // 先用零速度请求使能，恢复后必须先松键，不重放掉线期间的自转动作。
        input.chassis.mode = ChassisMode::NO_FOLLOW;
        released = ready && !(p.keys & KeyboardControl::MotionKeys) && !p.spin;
        revision = p.revision;
        spin = 0;
    }
    else
    {
        if (!p.spin || p.revision != revision)
        {
            revision = p.revision;
            spin = p.spin == 1U ? 1 : (p.spin == 2U ? -1 : 0);
        }
        input.chassis = KeyboardControl::ChassisTarget(p.keys, spin);
    }
    InputState_SubmitKeyboard(input);
}
