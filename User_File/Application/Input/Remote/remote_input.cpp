#include "remote_input.hpp"

#include "board_config.h"
#include "input_state.hpp"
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
#if !H7_REMOTE_WFLY
/* S.BUS 通道使用零基索引。 */
constexpr unsigned TRANSLATE_X = 1U; // CH2
constexpr unsigned TRANSLATE_Y = 0U; // CH1
constexpr unsigned SPEED_GEAR = 6U;  // CH7
constexpr unsigned ROTATION = 9U;    // CH10，负半轴为手动旋转
constexpr float CHANNEL_RANGE = 784.0f;
#endif
constexpr int16_t NEUTRAL_THRESHOLD = 50;
#if H7_INPUT_KEYBOARD
constexpr int16_t SOURCE_THRESHOLD = 100; // CH5 低档停机、中档遥控、高档键鼠。
#endif
constexpr uint32_t FRAME_LOST_HOLD_MS = 200U;
constexpr uint32_t RECOVERY_MS = 200U;

bool receiver_ready;
bool link_usable;
bool armed;
ControlInput last_healthy_remote;
uint32_t last_unhealthy_ms;

#if H7_REMOTE_WFLY
float Deadzone(float value)
{
    return value > -0.04f && value < 0.04f ? 0.0f : value;
}
#else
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
    const bool stopped = frame.channels[4] < -SOURCE_THRESHOLD;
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

#if H7_INPUT_KEYBOARD
    const auto source = frame.channels[4] > SOURCE_THRESHOLD ? InputSource::Keyboard : InputSource::Remote;
    // 切回遥控时边界对齐当前遥控帧时戳，避免帧早到 ≥1 ms 被 AtOrAfter 误拒；切入键鼠保持 now 拦截旧图传帧。
    InputState_Select(source, false, source == InputSource::Remote ? frame.timestamp_ms : now);
#endif
    ChassisCmd chassis{};
#if H7_REMOTE_WFLY
    // 上左旋钮只缩放平移；下左旋钮独立控制双向旋转，坐标系固定为底盘。
    const float gear = wfly.knob_up_left * 0.5f;
    chassis.velocity_x_m_s = Deadzone(wfly.left_remote_y) * gear * INPUT_MAX_TRANSLATION_M_S;
    chassis.velocity_y_m_s = -Deadzone(wfly.left_remote_x) * gear * INPUT_MAX_TRANSLATION_M_S;
    chassis.angular_velocity_rad_s = Deadzone(wfly.knob_down_left) * INPUT_MAX_ROTATION_RAD_S;
#else
    // 速度档映射到 [0, 1]，只缩放 SI 速度目标；此处尚未接入云台和发射通道。
    const float gear = Clamp((static_cast<float>(frame.channels[SPEED_GEAR]) +
                              CHANNEL_RANGE) / (2.0f * CHANNEL_RANGE), 0.0f, 1.0f);
    chassis.velocity_x_m_s = Axis(frame.channels[TRANSLATE_X]) * gear * INPUT_MAX_TRANSLATION_M_S;
    chassis.velocity_y_m_s = -Axis(frame.channels[TRANSLATE_Y]) * gear * INPUT_MAX_TRANSLATION_M_S;
    if (frame.channels[ROTATION] < 0)
    {
        chassis.angular_velocity_rad_s = Axis(frame.channels[ROTATION]) * gear *
                                         INPUT_MAX_ROTATION_RAD_S;
    }
#endif
    if (chassis.velocity_x_m_s != 0.0f || chassis.velocity_y_m_s != 0.0f ||
        chassis.angular_velocity_rad_s != 0.0f)
    {
        chassis.mode = ChassisMode::NO_FOLLOW;
    }
    ControlInput remote{};
    remote.chassis = chassis;
    remote.received_ms = frame.timestamp_ms;
    remote.valid = true;
    last_healthy_remote = remote;
    InputState_SubmitRemote(remote);
}
