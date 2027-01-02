#include "remote_input.hpp"
#if H7_BLACK_BOX
#include "BlackBox/BlackBox.hpp"
#endif

#include "board_config.h"
#include "input_policy.hpp"
#include "sbus.h"
#include "usart.h"
#if H7_A2_TX_REMOTECHANNELS || H7_A2_RX_REMOTECHANNELS
#include "sentinel_link.hpp"
#endif
#if H7_REMOTE_WFLY
#include "wfly.h"
#endif

namespace
{
constexpr int16_t NEUTRAL_THRESHOLD = 50;
constexpr uint32_t FRAME_LOST_HOLD_MS = 200U;
constexpr uint32_t RECOVERY_MS = 200U;

bool receiver_ready;
bool link_usable;
bool armed;
ControlInput last_healthy_remote;
uint32_t last_unhealthy_ms;

bool Neutral(const Struct_SBUS_Frame &frame)
{
#if H7_REMOTE_WFLY
    // WFLY 的 CH15 是双向旋转目标，必须和四个摇杆轴一起回中。
    constexpr unsigned axes[] = {0U, 1U, 2U, 3U, 14U};
#else
    /* 解锁必须先松开平移和云台两轴；CH10 在旧遥控上是偏置开关。 */
    constexpr unsigned axes[] = {0U, 1U, 2U, 3U};
#endif
    for (unsigned index : axes)
    {
        if (frame.channels[index] < -NEUTRAL_THRESHOLD ||
            frame.channels[index] > NEUTRAL_THRESHOLD)
        {
            return false;
        }
    }
    return true;
}
}

bool RemoteInput_IsLinkUsable(void)
{
    return link_usable;
}

bool RemoteInput_Init(void)
{
    link_usable = false;
    armed = false;
    last_unhealthy_ms = HAL_GetTick();
    InputState_Reset();
    InputState_SetTime(last_unhealthy_ms);
#if H7_A2_RX_REMOTECHANNELS
    receiver_ready = true; // 链路已由 ControlTask 初始化，等待首个有效快照。
#else
    // S.BUS Device 负责协议解析，并通过 BSP UART 接收；应用只读取完整帧快照。
    UART_HandleTypeDef *remote_uart = BoardConfig_Get().remote_uart;
    receiver_ready = remote_uart != nullptr && SBUS_Init(remote_uart);
#endif
    return receiver_ready;
}

void RemoteInput_Update(void)
{
#if H7_REMOTE_WFLY
    Struct_WFLY_State wfly{};
#if H7_A2_RX_REMOTECHANNELS
    Sentinel::RemoteChannelsPayload p{};
    const bool available = receiver_ready && Sentinel::ReadRemote(p, wfly.sbus.timestamp_ms);
    if (available)
    {
        for (unsigned i = 0; i < 16; ++i) wfly.sbus.channels[i] = p.channels[i];
        wfly.sbus.frame_lost = (p.flags & 2U) != 0U;
        wfly.sbus.failsafe = (p.flags & 4U) || !p.flags;
        WFLY_Decode(&wfly);
    }
#else
    const bool available = receiver_ready && WFLY_ReadLatest(&wfly);
#endif
    const Struct_SBUS_Frame &frame = wfly.sbus;
#else
    Struct_SBUS_Frame frame{};
    const bool available = receiver_ready && SBUS_ReadLatest(&frame);
#endif
    const uint32_t now = HAL_GetTick();
    InputState_SetTime(now);
    const bool fresh = available && now - frame.timestamp_ms <= INPUT_REMOTE_MAX_AGE_MS;
    link_usable = fresh && !frame.failsafe && !frame.frame_lost;
#if H7_BLACK_BOX
    if (armed && (!fresh || frame.failsafe ||
                  (frame.frame_lost && now - last_healthy_remote.received_ms > FRAME_LOST_HOLD_MS)))
        BlackBox::Mark(BlackBox::Trigger::RemoteLost);
    if (auto *sample = BlackBox::CurrentFrame(); sample && fresh)
    {
        sample->flags |= BlackBox::RemotePresent;
        if (link_usable) sample->flags |= BlackBox::RemoteUsable;
        for (unsigned i = 0; i < 5; ++i) sample->channels[i] = frame.channels[i];
        sample->channels[5] = frame.channels[14];
    }
#endif
#if H7_A2_TX_REMOTECHANNELS
    static uint32_t sent_sequence;
    static bool sent;
    if (fresh && (!sent || sent_sequence != frame.sequence))
    {
        Sentinel::RemoteChannelsPayload p{};
        for (unsigned i = 0; i < 16; ++i) p.channels[i] = frame.channels[i];
        p.flags = (frame.frame_lost ? 2U : 0U) | (frame.failsafe ? 4U : 0U);
        if (!p.flags) p.flags = 1U;
        if (Sentinel::SendRemote(p, static_cast<uint16_t>(now - frame.timestamp_ms)))
        {
            sent_sequence = frame.sequence;
            sent = true;
        }
    }
#endif
#if H7_INPUT_KEYBOARD
    const bool stopped = frame.channels[4] < -INPUT_SOURCE_THRESHOLD;
#else
    constexpr bool stopped = false;
#endif
    const bool usable = fresh && !frame.failsafe && !stopped;
    if (armed && usable && frame.frame_lost &&
        now - last_healthy_remote.received_ms <= FRAME_LOST_HOLD_MS)
    {
        // 仲裁检查当前帧时效，丢帧不能延长健康命令的保留时间。
        ControlInput held = last_healthy_remote;
        held.received_ms = frame.timestamp_ms;
        InputState_SubmitRemote(held);
        return;
    }
    if (!usable || frame.frame_lost)
    {
        last_unhealthy_ms = now;
        armed = false;
        InputState_SubmitRemote({});
        return;
    }

    if (!armed)
    {
        // 健康帧且摇杆连续回中 200 ms 才解锁；失联或未回中都会重新计时。
        if (!Neutral(frame))
        {
            last_unhealthy_ms = now;
            InputState_SubmitRemote({});
            return;
        }
        if (now - last_unhealthy_ms < RECOVERY_MS)
        {
            InputState_SubmitRemote({});
            return;
        }
        armed = true;
    }

#if H7_REMOTE_WFLY
    const RemoteControls controls{frame.channels, wfly.left_remote_x, wfly.left_remote_y,
                                  wfly.knob_up_left, wfly.knob_down_left};
#else
    const RemoteControls controls{frame.channels};
#endif
    const InputMapping mapping = InputPolicy_Map(controls);
    if (mapping.stop || (mapping.source && *mapping.source != InputSource::Remote &&
                         *mapping.source != InputSource::Keyboard && *mapping.source != InputSource::Vtm))
    {
        armed = false;
        last_unhealthy_ms = now;
        InputState_SubmitRemote({});
        return;
    }
    if (mapping.source)
    {
        // 切回遥控对齐实际帧时戳，其他来源必须等到选源后的新帧。
        InputState_Select(*mapping.source, mapping.vision_enabled,
                          *mapping.source == InputSource::Remote ? frame.timestamp_ms : now);
    }
    InputState_SetPermissions(mapping.permissions);
    ControlInput remote{};
    remote.chassis = mapping.chassis;
    remote.gimbal = mapping.gimbal;
    remote.shoot = mapping.shoot;
    remote.received_ms = frame.timestamp_ms;
    remote.valid = true;
    last_healthy_remote = remote;
    InputState_SubmitRemote(remote);
}
