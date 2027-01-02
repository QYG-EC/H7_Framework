#include "BlackBox_Internal.hpp"
#include "message_center.h"

namespace BlackBox
{
namespace
{
// 仅 Control_Task 写入。停止入队后由 Storage_Task 排空并发布 Frozen。
Frame frame{};
Trigger reason = Trigger::None;
uint32_t trigger_us;
uint8_t divider;
bool sampling;
bool draining;
}

State GetState()
{
    return state.load();
}

bool Resume()
{
    if (access.test_and_set()) return false;
    const bool frozen = GetState() == State::Frozen;
    if (frozen)
    {
        draining = false;
        reason = Trigger::None;
        state = State::Recording;
    }
    access.clear();
    return frozen;
}

void Mark(Trigger cause)
{
    if (GetState() == State::Recording && !draining && reason == Trigger::None && cause != Trigger::None)
    {
        trigger_us = SYS_Timestamp_Get_Microsecond();
        reason = cause;
        sampling = true;
        divider = 0;
    }
}

Frame *CurrentFrame()
{
    return sampling ? &frame : nullptr;
}

void Update()
{
    if (GetState() != State::Recording)
    {
        sampling = false;
        return;
    }
    if (draining) return;

    if (sampling)
    {
        frame.time_us = SYS_Timestamp_Get_Microsecond();
        frame.trigger = reason;
        if (reason != Trigger::None && frame.time_us - trigger_us >= 5000000U) frame.flags |= Last;
        if (!(frame.flags & MotionPresent))
        {
            ChassisCmd cmd{};
            if (MessageCenter::Chassis_Command_Topic.ReadFresh(cmd, 100000U))
            {
                frame.flags |= CommandFresh;
                frame.mode = static_cast<uint8_t>(cmd.mode);
                frame.command[0] = cmd.velocity_x_m_s;
                frame.command[1] = cmd.velocity_y_m_s;
                frame.command[2] = cmd.angular_velocity_rad_s;
            }
        }
#if H7_MOD_IMU
        INS_State ins{};
        if (MessageCenter::INS_State_Topic.ReadFresh(ins, 10000U))
        {
            frame.flags |= InsFresh;
            frame.attitude_rad[0] = ins.yaw_rad;
            frame.attitude_rad[1] = ins.pitch_rad;
            frame.attitude_rad[2] = ins.roll_rad;
            frame.gyro_rad_s[0] = ins.gyro_x_rad_s;
            frame.gyro_rad_s[1] = ins.gyro_y_rad_s;
            frame.gyro_rad_s[2] = ins.gyro_z_rad_s;
        }
#endif
        // 满队时 EventQueue 累计丢帧。结束标记必须成功入队才停止采样。
        draining = queue.Push(frame) && (frame.flags & Last);
        frame = {};
        divider = 0;
    }
    sampling = !draining && ++divider >= 10;
}
} // namespace BlackBox
